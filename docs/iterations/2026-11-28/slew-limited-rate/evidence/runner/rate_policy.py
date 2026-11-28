"""I88 causal desired-up rate with a finite-horizon sampled world slew bound.

Native attitude is untouched. The final rate is the nearest feasible point to
I87's weighted raw target, in the intersection of an acceleration ball around
the previous final WORLD rate and a magnitude/end-stop ball around zero.
The guarantee concerns adjacent 5 ms references, not actual robot acceleration
or a continuously differentiable reference between held command samples.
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
        if cosine < 0: raise ValueError('Antipodal desired-up jump has no unique minimum rotation')
        return np.zeros(3)
    return cross*(np.arctan2(sine, cosine)/(sine*float(dt)))


def _ball_projection(target, centre, radius):
    delta = target-centre
    distance = float(np.linalg.norm(delta))
    return target.copy() if distance <= radius else centre+delta*(radius/distance)


def project_rate_lens(target, previous, slew_radius, origin_radius):
    """Exact Euclidean projection on B(previous,r) intersect B(0,R).

    If the unconstrained target or either single-ball projection is feasible,
    it is already the intersection optimum. Otherwise both constraints bind;
    the optimum is the nearest point of their intersection circle. All vectors
    are in the same fixed world frame. Returns point and a descriptive branch.
    """
    target, previous = np.asarray(target, float), np.asarray(previous, float)
    r, R = float(slew_radius), float(origin_radius)
    if target.shape != (3,) or previous.shape != (3,) or not np.isfinite(np.r_[target, previous, r, R]).all() or min(r, R) < 0:
        raise ValueError('Finite world vectors and nonnegative ball radii required')
    distance = float(np.linalg.norm(previous))
    tolerance = 1e-13*max(1., distance, r, R)
    if distance > r+R+tolerance:
        raise ValueError('Rate lens is empty; previous rate violated end-stop feasibility')
    if R == 0.:
        return np.zeros(3), 'zero_origin'
    if r == 0.:
        if distance > R+tolerance: raise ValueError('Zero-slew point lies outside origin ball')
        return previous.copy(), 'zero_slew'
    if np.linalg.norm(target) <= R and np.linalg.norm(target-previous) <= r:
        return target.copy(), 'target_feasible'
    on_origin = _ball_projection(target, np.zeros(3), R)
    if np.linalg.norm(on_origin-previous) <= r+tolerance:
        return on_origin, 'origin_ball'
    on_slew = _ball_projection(target, previous, r)
    if np.linalg.norm(on_slew) <= R+tolerance:
        return on_slew, 'slew_ball'
    if distance < tolerance:
        return _ball_projection(target, np.zeros(3), min(r, R)), 'concentric'
    direction = previous/distance
    height = (distance*distance+R*R-r*r)/(2.*distance)
    circle_squared = R*R-height*height
    if circle_squared < -tolerance:
        raise ArithmeticError('Invalid nondegenerate rate-lens intersection circle')
    circle_radius = np.sqrt(max(0., circle_squared))
    centre = height*direction
    perpendicular = target-direction*float(target@direction)
    norm = float(np.linalg.norm(perpendicular))
    if norm <= tolerance:
        # All circle points have the same objective for an axial target.
        basis = np.eye(3)[int(np.argmin(np.abs(direction)))]
        perpendicular = basis-direction*float(basis@direction)
        perpendicular /= np.linalg.norm(perpendicular)
    else:
        perpendicular /= norm
    result = centre+circle_radius*perpendicular
    if np.linalg.norm(result) > R+5*tolerance or np.linalg.norm(result-previous) > r+5*tolerance:
        raise ArithmeticError('Rate-lens projection lost numerical feasibility')
    return result, 'intersection_circle'


class DesiredUpRate:
    """Causal raw-up history and bounded final world-rate state."""
    def __init__(self, enabled, start_s=105.4, end_s=106.3, ramp_s=.1,
                 max_rate_deg_s=60., control_dt_s=.005, max_slew_deg_s2=150.):
        if not isinstance(enabled, (bool, np.bool_)): raise ValueError('enabled must be boolean')
        values = np.r_[start_s, end_s, ramp_s, max_rate_deg_s, control_dt_s, max_slew_deg_s2]
        if not np.isfinite(values).all() or min(max_rate_deg_s, control_dt_s, max_slew_deg_s2) <= 0:
            raise ValueError('Finite settings and positive rate/slew/step required')
        window_weight(start_s, start_s, end_s, ramp_s)
        self.enabled = bool(enabled)
        self.start_s, self.end_s, self.ramp_s = float(start_s), float(end_s), float(ramp_s)
        self.max_rate_rad_s = float(np.radians(max_rate_deg_s))
        self.max_slew_rad_s2 = float(np.radians(max_slew_deg_s2))
        self.control_dt_s = float(control_dt_s)
        self.start_tick, self.end_tick = self._tick(start_s), self._tick(end_s)
        self.reset()

    def _tick(self, time_s):
        tick = int(round(float(time_s)/self.control_dt_s))
        if abs(tick*self.control_dt_s-float(time_s)) > 1e-8:
            raise ValueError('Policy clock must lie on the native5ms grid')
        return tick

    def reset(self):
        self._time = self._tick_previous = self._up = self._body_rotation = self._result = None
        self._world_rate = np.zeros(3)

    def update(self, time_s, native_quat, actual_body_rotation):
        time_s = float(time_s); body = np.asarray(actual_body_rotation, float)
        if not np.isfinite(time_s) or time_s < 0 or body.shape != (3, 3) or not np.isfinite(body).all():
            raise ValueError('Finite time and actual body rotation required')
        if not np.allclose(body.T@body, np.eye(3), rtol=0, atol=1e-10) or not np.isclose(np.linalg.det(body), 1., rtol=0, atol=1e-10):
            raise ValueError('Actual body matrix must be a proper rotation')
        tick = self._tick(time_s)
        up = rotation(native_quat)[:, 2]
        if self._time is not None and time_s < self._time:
            raise ValueError('Controller clock moved backward; reset policy explicitly')
        if self._time is not None and time_s == self._time:
            if not np.array_equal(up, self._up) or not np.array_equal(body, self._body_rotation):
                raise ValueError('Inconsistent desired-up/body inputs at the same clock')
            return copy.deepcopy(self._result)
        previous_up = up.copy() if self._up is None else self._up.copy()
        dt = 0. if self._time is None else time_s-self._time
        if dt and (tick-self._tick_previous != 1 or abs(dt-self.control_dt_s) > 1e-8):
            raise ValueError('Exactly one policy update per native5ms command required')
        raw = np.zeros(3) if not dt else minimal_up_rate(previous_up, up, dt)
        raw_norm = float(np.linalg.norm(raw))
        bounded = raw.copy() if raw_norm <= self.max_rate_rad_s else raw*(self.max_rate_rad_s/raw_norm)
        weight = window_weight(time_s, self.start_s, self.end_s, self.ramp_s)
        desired = weight*bounded
        previous_world = self._world_rate.copy()
        remaining = max(0, self.end_tick-tick)*self.control_dt_s
        end_radius = self.max_slew_rad_s2*remaining
        origin_radius = min(self.max_rate_rad_s, end_radius)
        slew_radius = self.max_slew_rad_s2*(self.control_dt_s if dt else 0.)
        active = self.enabled and self.start_tick < tick < self.end_tick
        if active:
            world, branch = project_rate_lens(desired, previous_world, slew_radius, origin_radius)
        else:
            world, branch = np.zeros(3), 'inactive_exact_zero'
            if self.enabled and dt and np.linalg.norm(previous_world) > slew_radius+1e-12:
                raise AssertionError('Exact endpoint zero violates sampled slew guarantee')
        delta = world-previous_world
        sampled_slew = float(np.linalg.norm(delta)/self.control_dt_s) if dt else 0.
        if sampled_slew > self.max_slew_rad_s2+1e-10:
            raise AssertionError('Final WORLD reference violates sampled slew limit')
        body_rate = body.T@world if np.any(world) else np.zeros(3)
        result = dict(time_s=time_s, logical_tick=tick, desired_up_world=up.copy(), previous_up_world=previous_up,
            elapsed_s=dt, raw_rate_world_rad_s=raw, bounded_rate_world_rad_s=bounded,
            desired_rate_world_rad_s=desired, previous_rate_world_rad_s=previous_world,
            rate_world_rad_s=world, rate_body_rad_s=body_rate, window_weight=weight,
            raw_rate_clipped=raw_norm > self.max_rate_rad_s,
            slew_delta_world_rad_s=delta, rate_slew_rad_s2=sampled_slew, max_slew_rad_s2=self.max_slew_rad_s2,
            origin_radius_rad_s=origin_radius, end_stop_radius_rad_s=end_radius,
            projection_limited=bool(active and np.linalg.norm(world-desired) > 1e-12),
            projection_branch=branch, state_up_spin_rad_s=float(world@up),
            override_angular_reference=bool(active), actual_body_rotation=body.copy())
        self._time, self._tick_previous = time_s, tick
        self._up, self._body_rotation = up.copy(), body.copy()
        self._world_rate = world.copy(); self._result = copy.deepcopy(result)
        return result
