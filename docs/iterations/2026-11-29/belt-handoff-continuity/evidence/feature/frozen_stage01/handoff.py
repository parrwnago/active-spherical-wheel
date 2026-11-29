"""I108 belt-only final-command continuity; no model, truth or observer calls."""
from __future__ import annotations

import math
import numpy as np


class BeltHandoff:
    def __init__(self, settings):
        self.settings = dict(settings)
        self.dt = float(settings['control_dt_s'])
        self.start = int(settings['enable_control_index'])
        self.full_load = float(settings['full_load_fraction'])
        self.transfer = float(settings['load_transfer_duration_s'])
        self.slew = float(settings['max_surface_speed_slew_m_s2'])
        self.axis_squared_min = float(settings['minimum_projected_axis_norm_squared'])
        self.clock_tolerance = float(settings['clock_tolerance_s'])
        values = [self.dt, self.full_load, self.transfer, self.slew,
                  self.axis_squared_min, self.clock_tolerance]
        if not all(math.isfinite(x) and x > 0 for x in values):
            raise ValueError('Finite positive handoff settings required')
        if self.start < 0 or self.full_load > 1:
            raise ValueError('Invalid handoff enable/load settings')
        self.reset()

    def reset(self):
        self.alpha = 0.
        self.last_index = None
        self.was_enabled = False

    def update(self, time_s, native_applied_B, previous_applied_B, bound_B,
               load_fraction_B, preview_weight_B, preview_target=None):
        """One update per actual fixed control row, including pre-enable rows.

        The previous speed is the physically applied last input supplied by the
        caller. It is not this object's previous request. Missing/degenerate
        preview targets use native speed as desired, while retaining the final
        slew bound. Alpha continues updating through such a fallback.
        """
        values = [time_s, native_applied_B, previous_applied_B, bound_B,
                  load_fraction_B, preview_weight_B]
        if not all(math.isfinite(float(x)) for x in values):
            raise ValueError('Finite handoff inputs required')
        index = int(round(float(time_s) / self.dt))
        if index < 0 or abs(float(time_s) - index*self.dt) > self.clock_tolerance:
            raise ValueError('Handoff requires the fixed control grid')
        if self.last_index is not None and index != self.last_index + 1:
            raise ValueError('Handoff requires one adjacent update per control row')
        if bound_B <= 0 or not 0 <= load_fraction_B <= 1 or not 0 <= preview_weight_B <= 1:
            raise ValueError('Invalid command bound, load fraction or preview weight')
        if abs(native_applied_B) > bound_B + 1e-12 or abs(previous_applied_B) > bound_B + 1e-12:
            raise ValueError('Native and preceding applied speeds must satisfy actual bounds')
        enabled = index >= self.start
        first = bool(enabled and not self.was_enabled)
        before = self.alpha
        alpha_target = float(np.clip(load_fraction_B/self.full_load, 0., 1.))
        alpha_step = self.dt/self.transfer
        if not enabled or first:
            after = 0.
        else:
            after = float(before + np.clip(alpha_target-before, -alpha_step, alpha_step))

        available, eligible, fallback = False, False, 'absent_preview_target'
        target_speed, axis_norm, matching = None, None, None
        if preview_target is not None:
            target_speed = float(preview_target['target_surface_speed_m_s'])
            axis_norm = float(preview_target['predicted_control_axis_norm'])
            if not math.isfinite(target_speed) or not math.isfinite(axis_norm) or axis_norm < 0:
                raise ValueError('Invalid finite preview target or projected axis')
            if abs(target_speed) > bound_B + 1e-12:
                raise ValueError('Preview target exceeds actual belt speed bound')
            if axis_norm*axis_norm < self.axis_squared_min:
                fallback = 'degenerate_preview_axis'
            else:
                available = True
                eligible = bool(preview_weight_B > 0. or load_fraction_B >= self.full_load)
                matching = target_speed if eligible else 0.
                fallback = None

        desired = float(native_applied_B)
        if enabled and available:
            desired = float((1.-after)*matching + after*native_applied_B)
        step = self.slew*self.dt
        lower = max(-float(bound_B), float(previous_applied_B)-step)
        upper = min(float(bound_B), float(previous_applied_B)+step)
        if lower > upper:
            raise ValueError('Empty actual speed/slew feasible interval')
        used = float(np.clip(desired, lower, upper)) if enabled else float(native_applied_B)
        self.alpha, self.last_index, self.was_enabled = after, index, enabled
        return dict(time_s=float(time_s), control_index=index, enabled=enabled,
            first_enabled_row=first, alpha_before=float(before), alpha_target=alpha_target,
            alpha_after=after, alpha_step_limit=alpha_step,
            load_fraction_B=float(load_fraction_B), preview_weight_B=float(preview_weight_B),
            preview_target_B=target_speed, projected_axis_norm_B=axis_norm,
            matching_available=available, matching_eligible=eligible, matching_B=matching,
            fallback_reason=fallback, desired_B=desired,
            previous_applied_B=float(previous_applied_B), native_applied_B=float(native_applied_B),
            slew_step_limit_m_s=step, interval_lower_B=lower, interval_upper_B=upper,
            used_B=used, slew_limited=bool(enabled and used != desired),
            preceding_input_source='plant.last_input actual applied, not prior request')
