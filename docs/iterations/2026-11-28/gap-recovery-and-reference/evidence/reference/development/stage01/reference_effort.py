"""Restrict joint-rate reference effort using the current feedback command.

This changes reference tracking, never measured-rate damping or balance gains.
It is an opt-in, instantaneous algebraic constraint, not a plant predictor or
a guarantee of closed-loop balance, achievable speed, or bounded acceleration.
"""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class ReferenceEffortSettings:
    """Scalar recovery rate is a simulation choice, not a motor specification."""
    recovery_rate_per_s: float = 20.
    feasibility_tolerance: float = 1e-12

    def __post_init__(self):
        if not np.isfinite(self.recovery_rate_per_s) or self.recovery_rate_per_s <= 0:
            raise ValueError('Scale recovery rate must be finite and positive')
        if not np.isfinite(self.feasibility_tolerance) or self.feasibility_tolerance < 0:
            raise ValueError('Feasibility tolerance must be finite and nonnegative')


def feasible_scale_interval(base_command, reference_command, bounds, tolerance=1e-12):
    """Exact scalar intersection for -bounds <= base + a*reference <= bounds."""
    base, direction, cap = [np.asarray(x, float) for x in (base_command, reference_command, bounds)]
    if base.ndim != 1 or direction.shape != base.shape or cap.shape != base.shape:
        raise ValueError('Matching one-dimensional command vectors required')
    if not all(np.isfinite(x).all() for x in (base, direction, cap)) or np.any(cap <= 0):
        raise ValueError('Finite commands and positive input bounds required')
    lo, hi = 0., 1.
    for b, d, limit in zip(base, direction, cap):
        if d == 0.:
            if abs(b) > limit+tolerance:
                return None
            continue
        ends = ((-limit-b)/d, (limit-b)/d)
        lo, hi = max(lo, min(ends)), min(hi, max(ends))
        if lo > hi+tolerance:
            return None
    if lo > hi:
        # A roundoff-width intersection is represented by its midpoint.
        lo = hi = .5*(lo+hi)
    return np.array([max(0., lo), min(1., hi)])


class ReferenceEffortLimiter:
    """Largest feasible fraction of native joint references, with slow recovery.

Current constraints can require an immediate reduction. Recovery toward the
native reference is limited to 20 scale-units/s by default (50 ms for 0->1),
unless the current feasible interval itself requires a larger increase.
Neither this scalar rate nor feasibility bounds joint-rate/command slew.

If no scalar works, return the native reference unchanged and explicitly flag
the limitation. Scaling a travel reference cannot repair a balance command
which is infeasible for every such reference. Final actuator clipping remains
necessary. No gain, measured velocity or feedback-error component is clipped.
"""
    def __init__(self, settings=None):
        self.settings = settings or ReferenceEffortSettings()
        self.reset()

    def reset(self):
        self.scale = 1.
        self.time_s = None

    def update(self, native_reference, gain_columns, native_command, bounds, time_s, dt_s):
        r, B, u, cap = [np.asarray(x, float) for x in (native_reference, gain_columns, native_command, bounds)]
        if r.shape != (3,) or B.shape != (5, 3) or u.shape != (5,) or cap.shape != (5,):
            raise ValueError('Expected references[3], gain[5,3], command[5], bounds[5]')
        if not all(np.isfinite(x).all() for x in (r, B, u, cap)) or np.any(cap <= 0):
            raise ValueError('Finite references/gains/commands and positive bounds required')
        now, dt = float(time_s), float(dt_s)
        if not np.isfinite(now) or not np.isfinite(dt) or dt <= 0:
            raise ValueError('Finite timestamp and positive controller interval required')
        if self.time_s is not None and now <= self.time_s:
            raise ValueError('Limiter must update exactly once per increasing control timestamp')
        elapsed = dt if self.time_s is None else now-self.time_s
        direction = B@r
        base = u-direction
        interval = feasible_scale_interval(base, direction, cap, self.settings.feasibility_tolerance)
        previous = self.scale
        recovery_override = False
        if interval is None:
            alpha = 1.
            status = 'no_feasible_scalar_native_fallback'
        else:
            recovery_ceiling = min(1., previous+self.settings.recovery_rate_per_s*elapsed)
            alpha = float(min(interval[1], recovery_ceiling))
            if alpha < interval[0]:
                alpha = float(interval[0])
                recovery_override = True
            alpha = float(np.clip(alpha, 0., 1.))
            status = 'native' if alpha == 1. else 'reference_limited'
        used = r.copy() if alpha == 1. else alpha*r
        predicted = u.copy() if alpha == 1. else base+B@used
        feasible = bool(np.all(abs(predicted) <= cap+self.settings.feasibility_tolerance))
        if interval is not None and not feasible:
            raise ArithmeticError('Scalar projection did not satisfy its declared command box')
        self.scale, self.time_s = alpha, now
        return used, dict(native_joint_reference_rad_s=r.copy(), used_joint_reference_rad_s=used.copy(),
            native_presync_command=u.copy(), zero_joint_reference_command=base,
            native_reference_command=direction, projected_presync_command=predicted,
            physical_input_bounds=cap.copy(), gain_reference_columns=B.copy(),
            scale=alpha, previous_scale=previous, scale_interval=None if interval is None else interval.copy(),
            feasible_scalar_exists=interval is not None, projected_presync_feasible=feasible,
            base_alone_feasible=bool(np.all(abs(base) <= cap+self.settings.feasibility_tolerance)),
            recovery_rate_override=recovery_override, changed=not np.array_equal(used,r), status=status,
            elapsed_s=elapsed, time_s=now,
            limitation='Pre-sync instantaneous command feasibility; no speed, acceleration, stability or future-contact guarantee. Infeasible scalar falls back to native.')
