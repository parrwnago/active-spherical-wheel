"""Causal desired-up rate only; native attitude/holding/reference geometry stay unchanged.

The backward geodesic difference chooses the minimum rotation taking the
previous desired up into the current desired up. It adds no spin around up,
does not differentiate carried actual yaw, and reads no physical contact.
"""
from __future__ import annotations

import copy
import numpy as np


def rotation(quat):
    q = np.asarray(quat, float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-12:
        raise ValueError('Finite nonzero wxyz quaternion required')
    w, x, y, z = q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def smoothstep5(value):
    x = float(np.clip(value, 0., 1.))
    return x*x*x*(10.-15.*x+6.*x*x)


def window_weight(time_s, start_s=105.4, end_s=106.3, ramp_s=.1):
    if not start_s < end_s or ramp_s <= 0 or 2*ramp_s > end_s-start_s:
        raise ValueError('Ordered active window and nonoverlapping positive ramps required')
    # Native accumulated clocks can miss a nominal5ms endpoint by ~1e-11s.
    # Keep both nominal active-window endpoints exactly native as registered.
    if time_s <= start_s+1e-9 or time_s >= end_s-1e-9:
        return 0.
    return smoothstep5((time_s-start_s)/ramp_s)*smoothstep5((end_s-time_s)/ramp_s)


def minimal_up_rate(previous_up, desired_up, dt):
    previous_up, desired_up = np.asarray(previous_up, float), np.asarray(desired_up, float)
    if previous_up.shape != (3,) or desired_up.shape != (3,) or not np.isfinite(np.r_[previous_up, desired_up, dt]).all() or dt <= 0:
        raise ValueError('Finite unit up vectors and positive elapsed time required')
    if not np.isclose(np.linalg.norm(previous_up), 1., atol=1e-10, rtol=0) or not np.isclose(np.linalg.norm(desired_up), 1., atol=1e-10, rtol=0):
        raise ValueError('Unit desired-up vectors required')
    cross = np.cross(previous_up, desired_up)
    sine = float(np.linalg.norm(cross)); cosine = float(np.clip(previous_up@desired_up, -1., 1.))
    if sine < 1e-14:
        if cosine < 0:
            raise ValueError('Antipodal desired-up jump has no unique minimum rotation')
        return np.zeros(3)
    return cross*(np.arctan2(sine, cosine)/(sine*float(dt)))


class DesiredUpRate:
    def __init__(self, enabled, start_s=105.4, end_s=106.3, ramp_s=.1,
                 max_rate_deg_s=60., control_dt_s=.005):
        if not isinstance(enabled, (bool, np.bool_)):
            raise ValueError('enabled must be boolean')
        if not np.isfinite(np.r_[start_s, end_s, ramp_s, max_rate_deg_s, control_dt_s]).all() or max_rate_deg_s <= 0 or control_dt_s <= 0:
            raise ValueError('Finite settings and positive rate/step required')
        window_weight(start_s, start_s, end_s, ramp_s)
        self.enabled = bool(enabled)
        self.start_s, self.end_s, self.ramp_s = float(start_s), float(end_s), float(ramp_s)
        self.max_rate_rad_s = float(np.radians(max_rate_deg_s))
        self.control_dt_s = float(control_dt_s)
        self.reset()

    def reset(self):
        self._time = self._up = self._body_rotation = self._result = None

    def update(self, time_s, native_quat, actual_body_rotation):
        time_s = float(time_s)
        body = np.asarray(actual_body_rotation, float)
        if not np.isfinite(time_s) or time_s < 0 or body.shape != (3, 3) or not np.isfinite(body).all():
            raise ValueError('Finite time and actual body rotation required')
        if not np.allclose(body.T@body, np.eye(3), rtol=0, atol=1e-10) or not np.isclose(np.linalg.det(body), 1., rtol=0, atol=1e-10):
            raise ValueError('Actual body matrix must be a proper rotation')
        up = rotation(native_quat)[:, 2]
        if self._time is not None and time_s < self._time:
            raise ValueError('Controller clock moved backward; reset policy explicitly')
        if self._time is not None and time_s == self._time:
            if not np.array_equal(up, self._up) or not np.array_equal(body, self._body_rotation):
                raise ValueError('Inconsistent desired-up/body inputs at the same clock')
            return copy.deepcopy(self._result)
        previous = up.copy() if self._up is None else self._up.copy()
        dt = 0. if self._time is None else time_s-self._time
        if dt and abs(dt-self.control_dt_s) > 1e-8:
            raise ValueError('Exactly one policy update per native5ms command required')
        raw = np.zeros(3) if not dt else minimal_up_rate(previous, up, dt)
        norm = float(np.linalg.norm(raw))
        bounded = raw.copy() if norm <= self.max_rate_rad_s else raw*(self.max_rate_rad_s/norm)
        weight = window_weight(time_s, self.start_s, self.end_s, self.ramp_s)
        world = weight*bounded if self.enabled and weight > 0 else np.zeros(3)
        body_rate = body.T@world if np.any(world) else np.zeros(3)
        result = dict(time_s=time_s, desired_up_world=up.copy(), previous_up_world=previous,
            elapsed_s=dt, raw_rate_world_rad_s=raw, bounded_rate_world_rad_s=bounded,
            rate_world_rad_s=world, rate_body_rad_s=body_rate, window_weight=weight,
            raw_rate_clipped=norm > self.max_rate_rad_s,
            override_angular_reference=self.enabled and weight > 0.,
            actual_body_rotation=body.copy())
        self._time, self._up, self._body_rotation = time_s, up.copy(), body.copy()
        self._result = copy.deepcopy(result)
        return result
