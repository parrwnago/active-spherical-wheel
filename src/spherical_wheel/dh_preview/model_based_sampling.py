"""Computed support/lean/capture policies for OUR sampled DH controller.

Separate experimental variant: original gains, plant and old controllers stay
unchanged. Live control uses full state and a known terrain map, never live
contact loads. Private MuJoCo rollouts resolve actual contact transitions.
The computed COM reference is quasi-static, not an exact inverse dynamics or
a proof of switch feasibility. No encoder/IMU observer is used here.
"""
from dataclasses import dataclass
import copy
import time

import mujoco
import numpy as np

from .gap_control import GapPolicy, SamplingParameters, contact_label, rim_support_offsets
from .offroad_gap_control import (TerrainPredictionPlant, tangent_contact_cost_metrics,
                                  terrain_rolling_reference)
from .tracking_gap_control import TrackingGeometryGapDH, balanced_up


@dataclass(frozen=True)
class CaptureModel:
    frequency_rad_s: float = 2.
    damping_ratio: float = 1.
    max_acceleration_m_s2: float = .6
    max_correction_speed_m_s: float = .06
    max_lean_deg: float = 20.
    lean_time_constant_s: float = .06
    edge_clearance_m: float = .0005
    release_gap_m: float = .0005
    direct_position_feedback: bool = True

    def __post_init__(self):
        numbers = [value for key, value in vars(self).items() if key != 'direct_position_feedback']
        if not np.isfinite(numbers).all() or min(numbers) <= 0 or self.max_lean_deg >= 40:
            raise ValueError('Capture model scales must be positive; lean must be below the failure limit')


def limit_norm(vector, limit):
    value = np.asarray(vector, float).copy()
    return value*min(1., float(limit)/max(float(np.linalg.norm(value)), 1e-12))


def task_recovery(position, velocity, reference, model):
    """Critically/over/under damped task acceleration, with explicit velocity feedback."""
    xy, vref, aref = (np.asarray(value, float) for value in reference)
    error = xy-np.asarray(position)
    acceleration = limit_norm(aref+model.frequency_rad_s**2*error+
        2*model.damping_ratio*model.frequency_rad_s*(vref-np.asarray(velocity)), model.max_acceleration_m_s2)
    correction = limit_norm(model.frequency_rad_s*error, model.max_correction_speed_m_s)
    return acceleration, vref+correction


def geometric_support(plant, normal):
    """Both ideal rim hypotheses are kept; geometry does not assert a load split."""
    model, data = plant.model, plant.data
    radius = float(plant.config['geometry']['sphere_radius_m'])
    gap = float(plant.config['geometry']['equatorial_gap_half_m'])
    joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'shell_A_joint')
    axis = data.xaxis[joint].copy()
    axial = float(axis@normal)
    offset = -radius*axial
    cap = np.cos(np.radians(plant.config['geometry']['polar_cap_angle_deg']))
    if abs(axial) >= cap:
        return dict(region='belt', offset=offset, points=np.array([-radius*normal]),
                    gaps=np.zeros(1), axis=axis, half_gap=gap)
    if abs(offset) >= gap:
        return dict(region='sphere', offset=offset, points=np.array([-radius*normal]),
                    gaps=np.zeros(1), axis=axis, half_gap=gap)
    points = rim_support_offsets(axis, normal, radius, gap)
    distance = float(plant.terrain.closest_point(data.qpos[:3])[2])
    return dict(region='rim', offset=offset, points=points, gaps=distance+points@normal,
                axis=axis, half_gap=gap)


def computed_reference(plant, normal, acceleration, support, side, model):
    """Body-up reference from task acceleration and a chosen support hypothesis.

    side +1/-1 means A/B rim; 0 retains a neutral virtual resultant. In a
    double-rim region, asking to unload moves the target COM projection to the
    chosen edge plus a declared clearance. The inclination itself is computed,
    not sampled in degrees. All quantities here are in world coordinates.
    """
    normal = np.asarray(normal, float)
    mass = float(plant.model.body_subtreemass[plant.fork_id])
    moment = float(plant.model.body_mass[plant.fork_id]*plant.model.body_ipos[plant.fork_id, 2])
    if moment <= 0:
        raise ValueError('Requires declared positive upper-body first moment')
    gravity = abs(float(plant.config['simulation']['gravity_m_s2'][2]))
    phase = 'capture'
    point = -float(plant.config['geometry']['sphere_radius_m'])*normal
    moving_reference_allowed = True
    if support['region'] == 'rim':
        points = support['points']
        if side:
            index = 0 if side > 0 else 1
            point = points[index].copy()
            other = 1-index
            released = bool(support['gaps'][other] > model.release_gap_m)
            phase = 'edge_advance' if released else 'unload'
            moving_reference_allowed = released
            if not released:
                tangent = support['axis']-normal*float(support['axis']@normal)
                tangent /= max(np.linalg.norm(tangent), 1e-12)
                point += side*model.edge_clearance_m*tangent
        else:
            # Neutral policy uses the spherical virtual support for lean,
            # while withholding an impossible double-stick rolling reference.
            moving_reference_allowed = bool(abs(support['gaps'][0]-support['gaps'][1]) > model.release_gap_m)
            phase = 'neutral_rim'
    horizontal = np.asarray(acceleration)/gravity+(mass/moment)*point[:2]
    limit = np.sin(np.radians(model.max_lean_deg))
    clipped = bool(np.linalg.norm(horizontal) > limit)
    horizontal = limit_norm(horizontal, limit)
    return np.r_[horizontal, np.sqrt(max(0., 1.-horizontal@horizontal))], dict(
        phase=phase, reference_clipped=clipped, moving_reference_allowed=moving_reference_allowed,
        support_reference_W=point.copy(), mass_kg=mass, upper_first_moment_kg_m=moment)


def conditional_rim_reference(plant, velocity, normal, support, side):
    """One RELEASED-edge hypothesis, not a declaration that two rims can roll."""
    if support['region'] != 'rim':
        return terrain_rolling_reference(plant, velocity, normal)
    index = (0 if side > 0 else 1) if side else int(np.argmin(support['gaps']))
    model, data = plant.model, plant.data
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, ('shell_A', 'shell_B')[index])
    jac = np.zeros((3, model.nv))
    mujoco.mj_jac(model, data, jac, None, data.qpos[:3]+support['points'][index], body)
    rows = np.c_[jac[:, 2], jac[:, 6:9]]
    scales = np.array([.3, 5., 5., 5.])
    result = scales*np.linalg.lstsq(rows*scales, -jac[:, :2]@velocity, rcond=1e-7)[0]
    return np.r_[velocity, result[0], np.zeros(3), result[1:]], np.zeros(5)


def tilt_coordinates(up, rotation):
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    c, s = np.cos(yaw), np.sin(yaw)
    xy = np.array([[c, s], [-s, c]])@np.asarray(up)[:2]
    size = float(np.linalg.norm(xy))
    return np.zeros(2) if size < 1e-12 else np.arcsin(np.clip(size, 0., 1.))*np.array([-xy[1], xy[0]])/size


class ComputedCaptureDH(TrackingGeometryGapDH):
    """Original DH gains, computed lean and feedback-based task capture."""
    def __init__(self, plant, design, belt_enabled=True, model=None):
        super().__init__(plant, design, belt_enabled)
        self.capture_model = model or CaptureModel()
        self.support_side = 0
        self.filtered_up_xy = plant.data.xmat[plant.fork_id].reshape(3, 3)[:2, 2].copy()
        self.reference_time = None
        self.computed_up = np.r_[self.filtered_up_xy, np.sqrt(max(0., 1.-self.filtered_up_xy@self.filtered_up_xy))]
        self.capture_diagnostics = {}

    def measure(self):
        state, phase, axis, match = super().measure()
        rotation = self.plant.data.xmat[self.plant.fork_id].reshape(3, 3)
        state[2:4] += tilt_coordinates(self.reference_up, rotation)-tilt_coordinates(self.computed_up, rotation)
        self.reference_up = self.computed_up.copy()
        if not self.capture_model.direct_position_feedback:
            state[:2] = 0.
        return state, phase, axis, match

    def command(self):
        self.update_normal()
        if self.task_path is None:
            raise ValueError('A persistent global task reference is required')
        data = self.plant.data
        xy, velocity, acceleration = self.task_path(float(data.time))
        acmd, vcmd = task_recovery(data.qpos[:2], data.qvel[:2], (xy, velocity, acceleration), self.capture_model)
        support = geometric_support(self.plant, self.normal)
        raw, details = computed_reference(self.plant, self.normal, acmd, support, self.support_side, self.capture_model)
        dt = self.plant.dt if self.reference_time is None else max(0., float(data.time)-self.reference_time)
        blend = dt/(self.capture_model.lean_time_constant_s+dt)
        self.filtered_up_xy += blend*(raw[:2]-self.filtered_up_xy)
        self.reference_time = float(data.time)
        self.computed_up = np.r_[self.filtered_up_xy, np.sqrt(max(0., 1.-self.filtered_up_xy@self.filtered_up_xy))]
        if not details['moving_reference_allowed']:
            vcmd = np.zeros(2)
        qvel, rolling = conditional_rim_reference(self.plant, vcmd, self.normal, support, self.support_side)
        self.set_reference(xy, qvel, rolling[3:], acmd)
        self.policy = GapPolicy()  # no extra degree-valued lean pulse
        path = self.task_path
        self.task_path = None  # retain our computed references through parent command
        try:
            command = super().command()
        finally:
            self.task_path = path
        self.capture_diagnostics = dict(**details, support_region=support['region'],
            axial_offset_m=float(support['offset']), task_acceleration=acmd.copy(),
            task_velocity=vcmd.copy(), computed_up=self.computed_up.copy(), raw_up=raw.copy())
        return command

    def memory(self):
        return dict(**super().memory(), filtered_up_xy=self.filtered_up_xy.copy(), reference_time=self.reference_time,
                    capture_diagnostics=copy.deepcopy(self.capture_diagnostics))

    def restore_memory(self, state):
        super().restore_memory(state)
        self.filtered_up_xy = state['filtered_up_xy'].copy()
        self.reference_time = state['reference_time']
        self.capture_diagnostics = copy.deepcopy(state['capture_diagnostics'])
        self.computed_up = np.r_[self.filtered_up_xy, np.sqrt(max(0., 1.-self.filtered_up_xy@self.filtered_up_xy))]


class ModelBasedSamplingDH:
    """Sample support hypotheses; compute each hypothesis's feedback action.

    Preview includes the whole feedback continuation, not a timed pulse that
    silently hands control back to a different controller. Same first command
    across phase-uncertainty branches; actual feedback updates every 5ms.
    """
    def __init__(self, plant, design, path, params=None, model=None, preview_steps=256,
                 position_multiplier=8., tilt_multiplier=2.):
        self.plant, self.path = plant, path
        self.params = params or SamplingParameters(execute_steps=20)
        self.model_options = model or CaptureModel()
        self.base = ComputedCaptureDH(plant, design, model=self.model_options)
        self.prediction = TerrainPredictionPlant(plant)
        self.roll = ComputedCaptureDH(self.prediction, design, model=self.model_options)
        self.base.task_path = self.roll.task_path = path
        self.preview_steps = int(preview_steps)
        if self.preview_steps < self.params.execute_steps:
            raise ValueError('Preview must include the next selection interval')
        self.position_multiplier, self.tilt_multiplier = position_multiplier, tilt_multiplier
        if min(position_multiplier, tilt_multiplier) <= 0:
            raise ValueError('Cost multipliers must be positive')
        self.remaining = 0
        self.selected_side = 0
        self.diagnostics = []

    def set_reference(self, *args):
        # Existing runner interface; persistent task_path remains authoritative.
        self.base.set_reference(*args)

    def cost(self, command, step):
        p, data = self.prediction, self.prediction.data
        xy, velocity, acceleration = self.path(float(data.time))
        rotation = data.xmat[p.fork_id].reshape(3, 3)
        nominal_up = balanced_up(p, p.ground['normal'], acceleration)
        actual_up = rotation[:, 2]
        absolute = np.arccos(np.clip(actual_up[2], -1., 1.))
        if not np.isfinite(data.qpos).all() or p.bad_contact() or absolute > np.radians(40):
            return 1e6, True
        angle = np.arccos(np.clip(actual_up@self.roll.computed_up, -1., 1.))
        position = float(np.sum((data.qpos[:2]-xy)**2)/.05**2)
        speed = float(np.sum((data.qvel[:2]-velocity)**2)/.15**2)
        load, slip2 = tangent_contact_cost_metrics(p.model, data)
        value = 2*self.position_multiplier*position+.3*speed+2*self.tilt_multiplier*(angle/np.radians(4.))**2
        value += .03*np.sum((data.qvel[7:9]/30.)**2)+.002*np.sum((command/self.plant.bounds)**2)
        value += .5 if load < .05*1.86*9.81 else .05*slip2/.1**2
        value += .1*max(0., load/(1.86*9.81)-2.)**2
        if step == self.preview_steps-1:
            # Terminal pose is the COMMON terrain/task reference, not the
            # candidate's own lean target. A candidate cannot redefine success.
            terminal_angle = np.arccos(np.clip(actual_up@nominal_up, -1., 1.))
            value += 20*self.position_multiplier*position+8*self.tilt_multiplier*(terminal_angle/np.radians(4.))**2+speed
        return float(value), False

    def plan(self):
        started = time.perf_counter()
        memory = self.base.memory()
        shift = self.params.phase_uncertainty_m/self.base.R
        shifts = (-shift, 0., shift) if shift > 0 else (0.,)
        candidates = [0, 1, -1]
        scores, firsts, memories, trace = [], [], [], []
        valid = []
        for side in candidates:
            self.prediction.reset_from(self.plant)
            self.roll.restore_memory(memory)
            self.roll.support_side = side
            first = np.clip(self.roll.command(), -self.plant.bounds, self.plant.bounds)
            after = self.roll.memory()
            costs, branches = [], []
            candidate_failed = False
            for phase_shift in shifts:
                self.prediction.reset_from(self.plant, phase_shift)
                self.roll.restore_memory(after)
                self.roll.support_side = side
                value, failed = 0., False
                modes = []
                for step in range(self.preview_steps):
                    command = first if step == 0 else np.clip(self.roll.command(), -self.plant.bounds, self.plant.bounds)
                    self.prediction.step(command)
                    increment, failed = self.cost(command, step)
                    value += increment
                    if step % 10 == 0:
                        modes.append(contact_label(self.prediction.model, self.prediction.data))
                    if failed:
                        break
                candidate_failed |= failed
                costs.append(value)
                final_goal = self.path(float(self.prediction.data.time))[0]
                branches.append(dict(phase_shift_rad=phase_shift, failed=bool(failed),
                    final_error_mm=float(1000*np.linalg.norm(self.prediction.data.qpos[:2]-final_goal)),
                    modes=modes))
            scores.append((1-self.params.risk)*np.mean(costs)+self.params.risk*max(costs)+
                          .01*(side != self.selected_side)+(1e8 if candidate_failed else 0.))
            firsts.append(first)
            memories.append(after)
            trace.append(branches)
            valid.append(not candidate_failed)
        # No branch was certified by the preview. Do not describe the least
        # bad failed candidate as feasible; revert explicitly to neutral.
        selected = int(np.argmin(scores)) if any(valid) else 0
        self.selected_side = candidates[selected]
        self.base.restore_memory(memories[selected])
        self.base.support_side = self.selected_side
        self.remaining = self.params.execute_steps-1
        self.diagnostics.append(dict(time_s=float(self.plant.data.time), selected_side=self.selected_side,
            scores=[float(value) for value in scores], candidates=candidates, branches=trace,
            wall_s=time.perf_counter()-started, shared_first_action=True, phase_shifts_rad=list(shifts),
            predicted_feasible=valid[selected], all_candidates_failed=not any(valid),
            fallback='none' if any(valid) else 'neutral_unverified',
            preview_steps=self.preview_steps, controller='computed_support_and_capture'))
        return firsts[selected].copy()

    def command(self):
        if self.remaining > 0:
            self.remaining -= 1
            return self.base.command()
        offset = abs(self.base.axial_offset())
        xy, velocity, _ = self.path(float(self.plant.data.time))
        error = np.linalg.norm(xy-self.plant.data.qpos[:2])
        idle = error < .003 and np.linalg.norm(self.plant.data.qvel[:2]-velocity) < .01
        preparing = float(self.plant.data.time) < float(getattr(self.path, 'start_s', 0.))
        if offset < self.params.activation_m and not (idle or preparing):
            return self.plan()
        self.base.support_side = 0
        return self.base.command()
