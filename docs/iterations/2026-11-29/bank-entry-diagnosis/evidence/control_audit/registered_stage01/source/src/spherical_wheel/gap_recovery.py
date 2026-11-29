"""Opt-in bounded posture transfer for a nearly stationary two-rim support.

Only supplied state and inferred loads are used. This module does not read a
plant, contacts or terrain, and does not change a normal estimate or torque.
The limits below are declared simulation design assumptions, not hardware
ratings or a closed-loop stability guarantee.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np

from .tilt_reference import TiltReference, TiltReferenceSettings


@dataclass(frozen=True)
class GapRecoverySettings:
    requested_speed_m_s: float = .01
    stopped_speed_m_s: float = .003
    entry_shell_share: float = .08
    release_shell_share: float = .03
    maximum_belt_share: float = .02
    minimum_load_fraction: float = .1
    minimum_across_fraction: float = .35
    entry_dwell_s: float = .25
    recovered_speed_m_s: float = .015
    recovered_dwell_s: float = .1
    maximum_shift_s: float = 5.
    cooldown_s: float = 2.
    maximum_offset_deg: float = 2.5
    offset_rate_deg_s: float = .8
    offset_time_constant_s: float = .5
    maximum_reference_tilt_deg: float = 14.
    abort_body_tilt_deg: float = 13.
    abort_angular_speed_rad_s: float = .8

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            value = float(getattr(self, name))
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
            object.__setattr__(self, name, value)
        for name in ['entry_shell_share', 'release_shell_share', 'maximum_belt_share',
                     'minimum_load_fraction', 'minimum_across_fraction']:
            if getattr(self, name) >= 1:
                raise ValueError(f'{name} must be below one')
        if self.release_shell_share >= self.entry_shell_share:
            raise ValueError('Contact release share must be below entry share')
        if self.stopped_speed_m_s >= self.recovered_speed_m_s:
            raise ValueError('Recovered speed must exceed the stopped speed')
        if not self.maximum_offset_deg < self.maximum_reference_tilt_deg < 90:
            raise ValueError('Offset and reference tilt bounds must be ordered below 90 degrees')


def _vector(value, size, name):
    a = np.asarray(value, float)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f'{name} must contain {size} finite values')
    return a


def _unit(value, name):
    a = _vector(value, 3, name)
    length = float(np.linalg.norm(a))
    if length < 1e-12:
        raise ValueError(f'{name} must have nonzero length')
    return a/length


def quaternion_up(quat):
    q = _vector(quat, 4, 'quaternion')
    length = np.linalg.norm(q)
    if length < 1e-12:
        raise ValueError('Quaternion must have nonzero length')
    w, x, y, z = q/length
    return np.array([2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)])


def _multiply(a, b):
    w, v = a[0], a[1:]
    x, u = b[0], b[1:]
    return np.r_[w*x-v@u, w*u+x*v+np.cross(v, u)]


def apply_world_lean(native_quat, offset_rad, maximum_tilt_rad):
    """Left-compose a world-horizontal tilt, preserving native bytes at zero.

    The offset coordinates describe desired horizontal up-vector direction:
    offset(+x) rotates about world +y. The current-yaw right composition in
    native feedback leaves the resulting up vector unchanged. If native tilt
    already exceeds the recovery cap, preserve native attitude and add none.
    A geometric safety projection may shorten the delivered offset; filter
    rate/acceleration bounds apply to its requested offset, not this projection
    or the underlying independently changing native attitude.
    """
    q = _vector(native_quat, 4, 'native quaternion')
    offset = _vector(offset_rad, 2, 'posture offset')
    cap = float(maximum_tilt_rad)
    if not np.isfinite(cap) or not 0 < cap < np.pi/2:
        raise ValueError('Tilt cap must lie between zero and pi/2')
    angle = float(np.linalg.norm(offset))
    native_up = quaternion_up(q)
    native_tilt = float(np.arctan2(np.linalg.norm(native_up[:2]), native_up[2]))
    if angle < 1e-15 or native_tilt >= cap:
        return q.copy(), np.zeros(2), 0. if angle else 1.
    axis = np.array([-offset[1], offset[0], 0.])/angle
    def compose(scale):
        half = .5*scale*angle
        return _multiply(np.r_[math.cos(half), math.sin(half)*axis], q)
    def admissible(result):
        up = quaternion_up(result)
        return float(np.arctan2(np.linalg.norm(up[:2]), up[2])) <= cap+1e-14
    scale = 1.
    used = compose(scale)
    if not admissible(used):
        lo, hi = 0., 1.
        for _ in range(40):
            mid = .5*(lo+hi)
            if admissible(compose(mid)): lo = mid
            else: hi = mid
        scale = lo; used = compose(scale)
    return used, scale*offset, scale


class GapRecovery:
    """Latch a bounded exit posture after persistent two-rim travel stall.

    Exit direction is the requested motion component across the rim pair.
    It is latched in world XY to avoid changing side when a near-zero reference
    component changes sign. Contact release, recovered speed, stop/reversal,
    excessive posture/rate, saturation or timeout request a smooth return.
    No integral grows without a bound. The existing normal hold stays active.
    """
    def __init__(self, weight_N, radius_m, gap_half_m, gap_margin_m=.002, settings=None):
        self.settings = settings or GapRecoverySettings()
        if not isinstance(self.settings, GapRecoverySettings):
            raise ValueError('settings must be GapRecoverySettings')
        self.weight = float(weight_N); self.radius = float(radius_m)
        self.gap_half = float(gap_half_m); self.gap_margin = float(gap_margin_m)
        if not np.isfinite([self.weight, self.radius, self.gap_half, self.gap_margin]).all() or min(self.weight, self.radius, self.gap_half) <= 0 or self.gap_margin < 0:
            raise ValueError('Weight/geometry must be finite and positive, with nonnegative margin')
        cfg = self.settings
        self._filter = TiltReference(TiltReferenceSettings(
            time_constant_s=cfg.offset_time_constant_s, max_rate_deg_s=cfg.offset_rate_deg_s,
            use_rate_reference=False), np.radians(cfg.maximum_offset_deg))
        self.reset()

    def reset(self):
        self.mode = 'idle'; self._time = None; self._entry_time = 0.
        self._recovered_time = 0.; self._shift_start = None
        self._cooldown_until = -np.inf; self._direction = np.zeros(2)
        self._selected_rim = None; self._reason = 'idle'; self._last = None
        self._filter.reset()

    def update(self, time_s, desired_velocity_xy, actual_velocity_xy, loads_N,
               rim_axis_world, normal_world, body_up_world, angular_speed_rad_s,
               actuator_saturated=False):
        now = float(time_s); cfg = self.settings
        if not np.isfinite(now) or now < 0 or (self._time is not None and now < self._time-1e-12):
            raise ValueError('Time must be finite, nonnegative and monotone; reset explicitly')
        desired = _vector(desired_velocity_xy, 2, 'desired XY velocity')
        actual = _vector(actual_velocity_xy, 2, 'actual XY velocity')
        loads = _vector(loads_N, 4, 'support loads')
        if np.any(loads < 0): raise ValueError('Support loads must be nonnegative')
        axis = _unit(rim_axis_world, 'rim axis'); normal = _unit(normal_world, 'normal')
        up = _unit(body_up_world, 'body up'); omega = float(angular_speed_rad_s)
        if not np.isfinite(omega) or omega < 0: raise ValueError('Angular speed must be finite and nonnegative')
        if self._time is not None and abs(now-self._time) <= 1e-12:
            return {k:v.copy() if isinstance(v,np.ndarray) else v for k,v in self._last.items()}
        dt = 0. if self._time is None else now-self._time
        self._time = now
        total = float(loads.sum()); shares = loads/max(total, 1e-30)
        commanded = float(np.linalg.norm(desired)); speed = float(np.linalg.norm(actual))
        horizontal = float(np.linalg.norm(axis[:2])); cross_axis = axis[:2]/max(horizontal,1e-30)
        across = float(desired@cross_axis)
        tilt = float(np.degrees(np.arctan2(np.linalg.norm(up[:2]), up[2])))
        unsafe = tilt >= cfg.abort_body_tilt_deg or omega >= cfg.abort_angular_speed_rad_s or bool(actuator_saturated)
        in_gap = self.radius*abs(float(axis@normal)) <= self.gap_half+self.gap_margin
        supported = total >= cfg.minimum_load_fraction*self.weight
        both = min(shares[:2]) >= cfg.entry_shell_share and shares[2:].sum() <= cfg.maximum_belt_share
        eligible = (supported and in_gap and both and horizontal > .25 and
            commanded > cfg.requested_speed_m_s and speed < cfg.stopped_speed_m_s and
            abs(across) >= cfg.minimum_across_fraction*commanded and not unsafe)
        if self.mode == 'idle':
            self._entry_time = self._entry_time+dt if eligible and now >= self._cooldown_until else 0.
            if self._entry_time >= cfg.entry_dwell_s-1e-12:
                self.mode = 'shift'; self._shift_start = now; self._recovered_time = 0.
                self._direction = (1. if across >= 0 else -1.)*cross_axis
                self._selected_rim = 0 if across >= 0 else 1
                self._reason = 'persistent_two_rim_travel_stall'
        if self.mode == 'shift':
            along = float(actual@self._direction)
            self._recovered_time = self._recovered_time+dt if along >= cfg.recovered_speed_m_s else 0.
            reason = None
            if unsafe: reason = 'safety_return'
            elif commanded <= .5*cfg.requested_speed_m_s: reason = 'stop_requested'
            elif float(desired@self._direction) < -.2*commanded: reason = 'direction_reversed'
            elif not supported: reason = 'support_lost'
            elif min(shares[:2]) <= cfg.release_shell_share or shares[2:].sum() > cfg.maximum_belt_share: reason = 'rim_support_released'
            elif self._recovered_time >= cfg.recovered_dwell_s: reason = 'travel_recovered'
            elif now-self._shift_start >= cfg.maximum_shift_s: reason = 'bounded_shift_timeout'
            if reason is not None:
                self.mode = 'return'; self._reason = reason; self._entry_time = 0.
        target = (np.radians(cfg.maximum_offset_deg)*self._direction if self.mode == 'shift' else np.zeros(2))
        filtered = self._filter.update(target, now)
        offset, rate = filtered['theta_rad'], filtered['theta_dot_rad_s']
        if self.mode == 'return' and np.linalg.norm(offset) <= np.radians(.01) and np.linalg.norm(rate) <= np.radians(.03):
            self.mode = 'idle'; self._cooldown_until = now+cfg.cooldown_s
        result = dict(time_s=now, mode=self.mode, reason=self._reason, eligible=bool(eligible),
            selected_rim=self._selected_rim, entry_dwell_s=self._entry_time,
            target_offset_rad=target.copy(), offset_rad=offset.copy(), offset_rate_rad_s=rate.copy(),
            offset_acceleration_rad_s2=filtered['theta_ddot_rad_s2'].copy(),
            latched_direction_xy=self._direction.copy(), inferred_load_shares=shares,
            requested_speed_m_s=commanded, actual_speed_m_s=speed, across_velocity_m_s=across,
            in_gap=bool(in_gap), safety_return=bool(unsafe), body_tilt_deg=tilt)
        self._last=result
        return {k:v.copy() if isinstance(v,np.ndarray) else v for k,v in result.items()}
