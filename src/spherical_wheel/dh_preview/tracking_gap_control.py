"""Correct the moving-reference equilibrium of the experimental terrain port.

The original DH LQR gains and finite candidate policies remain unchanged.
This adds a terrain balance reference and quasi-static gravity compensation
from known geometry/masses. It uses no live contact forces or mode labels.
Unknown terrain, sensor estimation and global switching stability are outside
this correction. offroad_gap_control.py remains the reproducible raw port.
"""
from dataclasses import dataclass

import mujoco
import numpy as np

from .offroad_gap_control import (TerrainGeometryGapDH, TerrainSamplingGapDH, rim_gaps,
                                  tangent_contact_cost_metrics)
from .gap_control import rim_support_offsets
from .fire_test_controller import quat_to_matrix


@dataclass(frozen=True)
class TrackingOptions:
    terrain_balance: bool = True
    gravity_feedforward: bool = True


def balanced_up(plant, normal, acceleration):
    """Quasi-static sphere/platform balance; the acceleration term is retained.

    With symmetric wheel masses about O, m_fork*l*up_xy = -M*R*n_xy.
    This is an equilibrium approximation for the spherical patches; the
    actual rim/flight/multiple-contact transition is still solved in physics.
    """
    model = plant.model
    mass = float(model.body_subtreemass[plant.fork_id])
    moment = float(model.body_mass[plant.fork_id]*model.body_ipos[plant.fork_id, 2])
    if moment <= 0 or np.linalg.norm(model.body_ipos[plant.fork_id, :2]) > 1e-8:
        raise ValueError('Balance reference requires the declared centred upper-body COM above O')
    radius = float(plant.config['geometry']['sphere_radius_m'])
    gravity = abs(float(plant.config['simulation']['gravity_m_s2'][2]))
    horizontal = np.asarray(acceleration, float)/gravity-mass*radius/moment*np.asarray(normal)[:2]
    size = float(np.linalg.norm(horizontal))
    limit = np.sin(np.radians(28.))
    if size > limit:
        horizontal = horizontal*limit/size
    return np.r_[horizontal, np.sqrt(max(0., 1.-horizontal@horizontal))]


def geometric_gravity_torque(plant, normal, contact_tolerance_m=.0005):
    """Quasi-static joint torques from COM gravity and geometric contact arms.

    0 = f_gravity + S*tau + sum(J_C.T * F_C), with sum F_C = -M*g.
    A rim pair uses geometric gap admissibility and a clipped barycentric
    estimate of its resultant point; this is not a measured load split.
    Force admissibility beyond this nominal static construction is not proved.
    """
    model, data = plant.model, plant.data
    radius = float(plant.config['geometry']['sphere_radius_m'])
    gap = float(plant.config['geometry']['equatorial_gap_half_m'])
    estimate = getattr(plant, 'ground_estimate', None)
    # Map mode: the centre's distance to the terrain map. Map-free mode (a
    # ground estimate is attached): contact is assumed at the lowest support
    # point, and "airborne" is the estimator's own load decision.
    distance = None if estimate is not None else plant.terrain.closest_point(data.qpos[:3])[2]
    joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'shell_A_joint')
    axis = data.xaxis[joint]
    offset = -radius*float(axis@normal)
    side = 0 if offset >= 0 else 1
    cap = np.cos(np.radians(plant.config['geometry']['polar_cap_angle_deg']))
    belt = abs(float(axis@normal)) >= cap
    names, offsets, weights = [], [], []
    if belt or abs(offset) >= gap:
        names = ['carrier' if belt else 'shell_'+('A' if side == 0 else 'B')]
        offsets = [-radius*normal]
        weights = [1.]
    else:
        points = rim_support_offsets(axis, normal, radius, gap)
        gaps = rim_gaps(plant, points, normal) if distance is None else distance+points@normal
        available = np.flatnonzero(gaps <= contact_tolerance_m)
        if not len(available):
            return np.zeros(5)
        if len(available) == 1:
            index = int(available[0])
            names, offsets, weights = ['shell_'+('A' if index == 0 else 'B')], [points[index]], [1.]
        else:
            projection = np.eye(3)-np.outer(normal, normal)
            difference = projection@(points[0]-points[1])
            weight = float(np.clip((projection@(-radius*normal-points[1]))@difference/
                                   max(float(difference@difference), 1e-12), 0., 1.))
            names, offsets, weights = ['shell_A', 'shell_B'], list(points), [weight, 1.-weight]
    if distance is None:
        if estimate.estimate is not None and not estimate.estimate['loaded']:
            return np.zeros(5)
    elif distance+min(float(point@normal) for point in offsets) > contact_tolerance_m:
        return np.zeros(5)
    gravity = np.asarray(plant.config['simulation']['gravity_m_s2'], float)
    force = -float(model.body_subtreemass[plant.fork_id])*gravity
    jac = np.zeros((3, model.nv))
    generalized_gravity = np.zeros(3)
    for body in range(1, model.nbody):
        if model.body_mass[body] <= 0:
            continue
        mujoco.mj_jacBodyCom(model, data, jac, None, body)
        generalized_gravity += jac[:, 6:9].T@(float(model.body_mass[body])*gravity)
    contact_moment = np.zeros(3)
    for name, point, weight in zip(names, offsets, weights):
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        mujoco.mj_jac(model, data, jac, None, data.qpos[:3]+point, body)
        contact_moment += jac[:, 6:9].T@(weight*force)
    return np.r_[-generalized_gravity-contact_moment, 0., 0.]


class TrackingGeometryGapDH(TerrainGeometryGapDH):
    """Grouped DH feedback about the terrain balance reference, with static FF."""
    def __init__(self, plant, design, belt_enabled=True, policy=None, options=None):
        super().__init__(plant, design, belt_enabled, policy)
        self.tracking_options = options or TrackingOptions()
        self.reference_up = np.array([0., 0., 1.])
        self.last_torque_parts = {}

    def measure(self):
        state, phase, axis, match = super().measure()
        if self.tracking_options.terrain_balance:
            self.reference_up = balanced_up(self.plant, self.normal, self.reference_acceleration)
            rotation = quat_to_matrix(self.plant.data.qpos[3:7])
            yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
            c, s = np.cos(yaw), np.sin(yaw)
            heading = np.array([[c, s], [-s, c]])
            gravity = abs(float(self.plant.config['simulation']['gravity_m_s2'][2]))
            ax, ay = self.reference_acceleration
            # Replace the flat acceleration-only reference already subtracted
            # by ReferenceBlend. Keep the candidate's additional lean pulse.
            state[2:4] += heading@np.array([-np.arctan2(ay, gravity), np.arctan2(ax, gravity)])
            horizontal = heading@self.reference_up[:2]
            size = float(np.linalg.norm(horizontal))
            tilt = np.zeros(2) if size < 1e-12 else np.arcsin(size)*np.array([-horizontal[1], horizontal[0]])/size
            state[2:4] -= tilt
        return state, phase, axis, match

    def command(self):
        feedback = super().command()
        gravity = (geometric_gravity_torque(self.plant, self.normal)
                   if self.tracking_options.gravity_feedforward else np.zeros(5))
        self.last_torque_parts = dict(feedback=feedback[:3].copy(), gravity=gravity[:3].copy(),
                                      requested=(feedback+gravity)[:3].copy())
        return feedback+gravity


class TrackingSamplingGapDH(TerrainSamplingGapDH):
    """The same policy search, using the corrected equilibrium in every rollout."""
    def __init__(self, plant, design, path, params=None, belt_enabled=True, options=None):
        super().__init__(plant, design, path, params, belt_enabled)
        self.tracking_options = options or TrackingOptions()
        self.base = TrackingGeometryGapDH(plant, design, belt_enabled, options=self.tracking_options)
        self.roll = TrackingGeometryGapDH(self.prediction, design, belt_enabled, options=self.tracking_options)
        self.base.task_path = self.roll.task_path = path

    def cost(self, u, step):
        data = self.prediction.data
        xy, velocity, acceleration = self.path(float(data.time))
        rotation = data.xmat[self.prediction.fork_id].reshape(3, 3)
        if self.tracking_options.terrain_balance:
            up = balanced_up(self.prediction, self.prediction.ground['normal'], acceleration)
        else:
            up = np.r_[np.asarray(acceleration)/9.81, 1.]
            up /= np.linalg.norm(up)
        angle = np.arccos(np.clip(rotation[:, 2]@up, -1., 1.))
        absolute = np.arccos(np.clip(rotation[2, 2], -1., 1.))
        if (not np.isfinite(data.qpos).all() or self.prediction.bad_contact()
                or angle > np.radians(40) or absolute > np.radians(40)):
            return 1e6+1e4*(self._horizon-step), True
        position = np.sum((data.qpos[:2]-xy)**2)/.05**2
        speed = np.sum((data.qvel[:2]-velocity)**2)/.15**2
        tilt = (angle/np.radians(4.))**2
        spin = np.sum((data.qvel[7:9]/30.)**2)
        load, slip2 = tangent_contact_cost_metrics(self.prediction.model, data)
        contact = .5 if load < .05*1.86*9.81 else .05*slip2/.1**2
        impact = .1*max(0., load/(1.86*9.81)-2.)**2
        value = 2*position+.3*speed+2*tilt+.03*spin+.002*np.sum((u/self.plant.bounds)**2)+contact+impact
        if step == self._horizon-1:
            value += 20*position+8*tilt+speed
        return float(value), False
