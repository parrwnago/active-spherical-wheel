"""Experimental transfer of grouped/sampled gap control to known smooth terrain.

The frozen flat controller remains in gap_control.py. This adapter keeps its
gain matrices, feedback/policy parameters, candidate set and replanning rules.
It changes the contact geometry and the private prediction environment. It
does NOT add slope balancing, a sensor observer, unknown-terrain estimation,
or a real-time guarantee. Flat-ground validation does not validate this port.

Import after scripts.fire_test has prepared the pinned MuJoCo runtime.
"""
import copy

import mujoco
import numpy as np
from spherical_wheel.offroad import pose_ground_plane

from .fire_test_controller import DHReferenceV4, ReferenceBlend, quat_to_matrix
from .gap_control import (FlatPredictionPlant, GapPolicy, GeometryGapDH,
                          GroupedShellGains, SamplingGapDH, SamplingParameters,
                          rim_support_offsets)


def terrain_normal(plant):
    """Normal from the declared terrain map and pose, never solver reactions.

    Map-free mode: a plant carrying a ``ground_estimate`` (see
    ground_estimate.py) returns the estimated normal and reads no map.
    """
    estimate = getattr(plant, 'ground_estimate', None)
    if estimate is not None:
        return np.array(estimate.normal, float)
    return plant.terrain.closest_point(plant.data.qpos[:3])[1]


def rim_gaps(plant, points, normal):
    """Clearance of each rim support point (offsets from the centre) from the ground.

    Map mode: from the centre's signed distance to the terrain map. Map-free
    mode: the ground plane passes through the lowest point, i.e. contact is
    assumed; whether the wheel is loaded at all is the estimator's business.
    """
    if getattr(plant, 'ground_estimate', None) is not None:
        heights = points@normal
        return heights-float(np.min(heights))
    distance = plant.terrain.closest_point(plant.data.qpos[:3])[2]
    return distance+points@normal


def terrain_rolling_reference(plant, velocity, normal=None):
    """Allocate horizontal motion at a conditional geometric support point.

    The unknown vertical centre speed is solved together with drive speeds;
    at a rim it need not be zero. This is a one-support reference allocator,
    not an assertion that the physical plant has only one contact.
    """
    data, model = plant.data, plant.model
    normal = terrain_normal(plant) if normal is None else np.asarray(normal)
    joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'shell_A_joint')
    axis = data.xaxis[joint]
    radius = float(plant.config['geometry']['sphere_radius_m'])
    gap = float(plant.config['geometry']['equatorial_gap_half_m'])
    offset = -radius*float(axis@normal)
    side = 0 if offset >= 0 else 1
    cap = np.cos(np.radians(plant.config['geometry']['polar_cap_angle_deg']))
    belt = abs(float(axis@normal)) >= cap
    body_name = 'carrier' if belt else 'shell_'+('A' if side == 0 else 'B')
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    point = data.qpos[:3]-radius*normal
    if not belt and abs(offset) < gap:
        point = data.qpos[:3]+rim_support_offsets(axis, normal, radius, gap)[side]
    jac = np.zeros((3, model.nv))
    mujoco.mj_jac(model, data, jac, None, point, body)
    # Unknowns: centre vertical speed, three joint rates, two belt speeds.
    rows = np.zeros((3, 6))
    rows[:, 0] = jac[:, 2]
    rows[:, 1:4] = jac[:, 6:9]
    if belt:
        geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM,
                                'belt_'+('A' if side == 0 else 'B'))
        rows[:, 4+side] = data.geom_xmat[geom].reshape(3, 3)[:, 1]
    scales = np.array([.3, 5., 5., 5., .3, .3])
    result = scales*np.linalg.lstsq(rows*scales, -jac[:, :2]@np.asarray(velocity), rcond=1e-7)[0]
    qvel = np.r_[velocity, result[0], np.zeros(3), result[1:4]]
    return qvel, np.r_[np.zeros(3), result[4:]]


class GroundReferencedBlend(ReferenceBlend):
    """Original blend with cap/side membership measured against ground normal."""
    def command(self):
        x, phase, axis, match = self.measure()
        axial = float(axis@self.normal)
        weight = self.design.belt_weight(np.arccos(min(1., abs(axial))))
        index = 0 if axial < 0 else 1
        torque = np.zeros(3)
        if weight < 1:
            torque += (1-weight)*(-self.design.shell_gain(phase)@x)
        if weight > 0:
            gain = self.design.belt_gains[1 if index == 0 else 0]
            out = -gain@np.r_[x, self.belt[index]-self.reference_belt[index]]
            torque += weight*out[:3]
            self.belt_request = self.belt[index]+self.plant.dt*out[3]
            stepped = np.clip(self.belt_request, -.3, .3)
            self.belt[index] = (1-weight)*match+weight*stepped
        else:
            self.belt[index] = match
            self.belt_request = match
        self.belt[1-index] = (1-weight)*match
        self.mode_log.append(0 if weight < .5 else 1+index)
        self._last = (x, weight, axis)
        return np.r_[torque[0], torque[1], -torque[2],
                     self.belt if self.belt_enabled else np.zeros(2)]


class TerrainGeometryGapDH(GeometryGapDH, GroundReferencedBlend):
    """Grouped controller port; known-map geometry, unchanged flat feedback gains.

    The MRO retains the original yaw supervisor over GroundReferencedBlend.
    No terrain-dependent equilibrium tilt or support torque is introduced.
    """
    def __init__(self, plant, design, belt_enabled=True, policy=None):
        DHReferenceV4.__init__(self, plant, GroupedShellGains(design), belt_enabled)
        self.policy = policy or GapPolicy()
        # GeometryGapDH.command must not invoke its flat reference allocator.
        self.reference_path = None
        self.task_path = None
        self.normal = terrain_normal(plant)
        self._normal_centre = plant.data.qpos[:3].copy()
        self.half_gap = float(plant.config['geometry']['equatorial_gap_half_m'])
        self.shell_bodies = [mujoco.mj_name2id(plant.model, mujoco.mjtObj.mjOBJ_BODY, 'shell_'+s)
                             for s in ('A', 'B')]

    def measure(self):
        state, _, axis, _ = super().measure()
        rotation = quat_to_matrix(self.plant.data.qpos[3:7])
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        heading = np.array([[c, s, 0.], [-s, c, 0.], [0., 0., 1.]])
        a, n = heading@axis, heading@self.normal
        phase = np.arctan2(a[0]*n[2]-a[2]*n[0], a[0]*n[0]+a[2]*n[2])
        point = self.plant.data.qpos[:3]-self.R*self.normal
        carrier = mujoco.mj_name2id(self.plant.model, mujoco.mjtObj.mjOBJ_BODY, 'carrier')
        jac = np.zeros((3, self.plant.model.nv))
        mujoco.mj_jac(self.plant.model, self.plant.data, jac, None, point, carrier)
        projection = np.eye(3)-np.outer(self.normal, self.normal)
        direction = projection@(rotation@np.array([0., 1., 0.]))
        match = -float(direction@(projection@(jac@self.plant.data.qvel)))/max(float(direction@direction), 1e-9)
        return state, phase, axis, match

    def command(self):
        self.update_normal()
        if self.task_path is not None:
            xy, velocity, acceleration = self.task_path(float(self.plant.data.time))
            qvel, rolling = terrain_rolling_reference(self.plant, velocity, self.normal)
            self.set_reference(xy, qvel, rolling[3:], acceleration)
        return super().command()

    def update_normal(self):
        if getattr(self.plant, 'ground_estimate', None) is not None:
            # The estimate changes with time, not only with the centre position.
            self.normal = terrain_normal(self.plant)
            return
        centre = self.plant.data.qpos[:3]
        if not np.array_equal(centre, self._normal_centre):
            self.normal = terrain_normal(self.plant)
            self._normal_centre = centre.copy()

    def axial_offset(self):
        self.update_normal()
        return super().axial_offset()


class TerrainPredictionPlant(FlatPredictionPlant):
    """Private physics clone with its own moving tangent plane and friction.

    All integration and ground-map queries use predicted positions, including
    intermediate physics substeps. Future external pushes remain unavailable.
    """
    def __init__(self, live):
        super().__init__(live)
        self.terrain = copy.deepcopy(live.terrain)
        self.floor_id = live.floor_id
        self._mocap = int(self.model.body_mocapid[self.model.geom_bodyid[self.floor_id]])
        self.nominal_friction = live.nominal_friction
        self.radius = float(self.config['geometry']['sphere_radius_m'])
        self._guess = None
        self.ground = None

    def sync_ground(self):
        point, normal, distance, friction = pose_ground_plane(
            self.model, self.data, self.terrain, self.floor_id, self._mocap,
            self.data.qpos[:3], self._guess, self.nominal_friction)
        self._guess = point[:2].copy()
        self.ground = dict(point=point, normal=normal, friction=friction, gap=distance-self.radius)

    def _forward(self):
        self.sync_ground()
        mujoco.mj_forward(self.model, self.data)

    def reset_from(self, live, phase_shift=0.):
        super().reset_from(live, phase_shift)
        self._guess = None
        self._forward()

    def step(self, u):
        u = np.clip(u, -self.bounds, self.bounds)
        self.data.ctrl[:] = u[:3]
        self.model.geom_surfacevel[self.all_belt_ids] = 0.
        self.model.geom_surfacevel[self.belt_ids, 1] = u[3:]
        for side, geom in enumerate(self.smooth_belt_ids):
            if geom >= 0:
                self.model.geom_surfacevel[geom, 1] = u[3+side]
        self.model.flg_surfacevel = 1
        self.last_input[:] = u
        for _ in range(self.substeps):
            self.sync_ground()
            mujoco.mj_step(self.model, self.data)
        self._forward()


class MapFreePredictionPlant(FlatPredictionPlant):
    """Private state clone for map-free mode: no terrain map and no ground pose.

    Built from the controller's ``StateMirror`` (contacts disabled). With
    sampling disabled only the controller's own action at the CURRENT state is
    evaluated on it, so it needs no ground and is never integrated. It shares
    the live ground estimate, so its controller reads the same normal.
    """
    def __init__(self, live):
        super().__init__(live)
        self.ground_estimate = live.ground_estimate
        self.terrain = None
        self.ground = None

    def step(self, u):
        raise RuntimeError('The map-free clone has no ground model; physical roll-outs need a terrain')

    def bad_contact(self):
        raise RuntimeError('The map-free clone has no ground model')


def lowest_support_offset(plant, normal):
    """Offset from the wheel centre of the lowest geometric support point for ``normal``.

    The same regions as ``geometric_support``: belt cap and sphere touch at
    -R*n; in the equatorial gap the lower of the two rim points.
    """
    data, model = plant.data, plant.model
    radius = float(plant.config['geometry']['sphere_radius_m'])
    gap = float(plant.config['geometry']['equatorial_gap_half_m'])
    joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'shell_A_joint')
    axis = data.xaxis[joint]
    axial = float(axis@normal)
    cap = np.cos(np.radians(plant.config['geometry']['polar_cap_angle_deg']))
    if abs(axial) >= cap or abs(radius*axial) >= gap:
        return -radius*np.asarray(normal, float)
    points = rim_support_offsets(axis, normal, radius, gap)
    return points[int(np.argmin(points@normal))]


class EstimatedPlanePredictionPlant(FlatPredictionPlant):
    """Private physics clone for map-free SAMPLING: the ground is the estimated plane, held.

    At every reset (each plan and branch), the floor is posed once from the
    live ground estimate: the plane through the lowest geometric support point
    of the live robot, with the estimated normal, and the estimator's
    friction. Roll-outs keep that plane and friction, because future terrain
    and friction are unknown. Contacts are re-enabled in this private model
    (the state mirror disables them); it never reads a terrain map.
    """
    def __init__(self, live):
        super().__init__(live)
        self.model.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
        self.ground_estimate = live.ground_estimate
        self.floor_id = live.floor_id
        self._mocap = int(self.model.body_mocapid[self.model.geom_bodyid[self.floor_id]])
        self.terrain = None
        self.ground = None

    def reset_from(self, live, phase_shift=0.):
        normal = np.asarray(self.ground_estimate.normal, float)
        normal = normal/np.linalg.norm(normal)
        # The ground is a property of the world, not of the phase hypothesis:
        # pose it from the live (unshifted) robot.
        point = live.data.qpos[:3]+lowest_support_offset(live, normal)
        friction = float(self.ground_estimate.estimate['friction'])
        mujoco.mj_copyData(self.data, self.model, live.data)
        quat = np.array([1.+normal[2], -normal[1], normal[0], 0.])
        self.data.mocap_pos[self._mocap] = point
        self.data.mocap_quat[self._mocap] = quat/np.linalg.norm(quat)
        self.model.geom_friction[self.floor_id, 0] = friction
        self.ground = dict(point=point, normal=normal, friction=friction, gap=0.)
        self.data.qpos[7] += phase_shift
        # As FlatPredictionPlant.reset_from: no pushes, no solver warm start.
        self.data.xfrc_applied[:] = 0.
        self.data.qfrc_applied[:] = 0.
        self.data.qacc_warmstart[:] = 0.
        self.model.geom_surfacevel[:] = live.model.geom_surfacevel
        mujoco.mj_forward(self.model, self.data)


def prediction_plant(live):
    """The private clone: map-backed, map-free (no roll-outs) or estimated plane (roll-outs)."""
    estimate = getattr(live, 'ground_estimate', None)
    if estimate is None:
        return TerrainPredictionPlant(live)
    return EstimatedPlanePredictionPlant(live) if getattr(estimate, 'rollouts', False) else MapFreePredictionPlant(live)


def tangent_contact_cost_metrics(model, data):
    """Load-weighted slip in the local plane, rather than world XY."""
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
    normal = data.geom_xmat[floor].reshape(3, 3)[:, 2]
    wrench, jac = np.zeros(6), np.zeros((3, model.nv))
    total = slip2 = 0.
    for index, contact in enumerate(data.contact):
        if contact.efc_address < 0 or floor not in contact.geom:
            continue
        other = int(contact.geom[1] if int(contact.geom[0]) == floor else contact.geom[0])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, other) or ''
        if not name.startswith(('shell_', 'belt_')):
            continue
        mujoco.mj_contactForce(model, data, index, wrench)
        load = max(0., float(wrench[0]))
        if load < .001:
            continue
        mujoco.mj_jac(model, data, jac, None, contact.pos, int(model.geom_bodyid[other]))
        velocity = jac@data.qvel
        if name.startswith('belt_'):
            velocity += data.geom_xmat[other].reshape(3, 3)@model.geom_surfacevel[other, :3]
        tangent = velocity-normal*float(normal@velocity)
        slip2 += load*float(tangent@tangent)
        total += load
    return total, slip2/max(total, 1e-9)


class TerrainSamplingGapDH(SamplingGapDH):
    """Same finite candidate search, with a known-terrain prediction clone."""
    def __init__(self, plant, design, path, params=None, belt_enabled=True):
        self.plant, self.design, self.path = plant, design, path
        self.params = params or SamplingParameters()
        self.base = TerrainGeometryGapDH(plant, design, belt_enabled)
        self.prediction = TerrainPredictionPlant(plant)
        self.roll = TerrainGeometryGapDH(self.prediction, design, belt_enabled)
        self.base.task_path = self.roll.task_path = path
        prep = self.params.preparation
        self.candidates = [GapPolicy(), GapPolicy(0., 0., prep), GapPolicy(-.002, 0., prep),
                           GapPolicy(.002, 0., prep), GapPolicy(-.005, 0., prep), GapPolicy(.005, 0., prep),
                           GapPolicy(0., .002, prep), GapPolicy(0., 0., prep, -.12),
                           GapPolicy(0., 0., prep, .12), GapPolicy(0., 0., prep, -.25),
                           GapPolicy(0., 0., prep, .25)]
        self.standard_candidates = self.candidates.copy()
        self._horizon = self.params.horizon_steps
        self.remaining, self.previous = 0, 0
        self.held = np.zeros(5)
        self.previous_policy = GapPolicy()
        self.recovery_active = False
        self.diagnostics = []
        self.vref, self.beltref, self.acceleration = np.zeros(9), np.zeros(2), np.zeros(2)

    def cost(self, u, step):
        data = self.prediction.data
        xy, velocity, acceleration = self.path(float(data.time))
        rotation = data.xmat[self.prediction.fork_id].reshape(3, 3)
        # Retain the original acceleration/upright target, without silently
        # adding terrain_aware's slope-balancing controller to our controller.
        up = np.r_[np.asarray(acceleration)/9.81, 1.]
        up /= np.linalg.norm(up)
        angle = np.arccos(np.clip(rotation[:, 2]@up, -1., 1.))
        if not np.isfinite(data.qpos).all() or self.prediction.bad_contact() or angle > np.radians(40):
            return 1e6+1e4*(self._horizon-step), True
        position = np.sum((data.qpos[:2]-xy)**2)/.05**2
        speed = np.sum((data.qvel[:2]-velocity)**2)/.15**2
        tilt = (angle/np.radians(4.))**2
        spin = np.sum((data.qvel[7:9]/30.)**2)
        load, slip2 = tangent_contact_cost_metrics(self.prediction.model, data)
        contact = .5 if load < .05*1.86*9.81 else .05*slip2/.1**2
        impact = .1*max(0., load/(1.86*9.81)-2.)**2
        cost = 2*position+.3*speed+2*tilt+.03*spin+.002*np.sum((u/self.plant.bounds)**2)+contact+impact
        if step == self._horizon-1:
            cost += 20*position+8*tilt+speed
        return float(cost), False
