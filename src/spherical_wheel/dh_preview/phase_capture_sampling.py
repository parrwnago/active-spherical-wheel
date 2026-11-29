"""Contact-stage task priority for the non-oscillatory reference variant.

While two ideal rim hypotheses are not separated geometrically, a requested
unload prioritizes body lean over centre-position feedback. Position feedback
and rolling reference return smoothly with clearance. This is an experimental
geometry guard, not sensed release or a proof of impact/contact feasibility.
"""
from types import FunctionType

import numpy as np

from .model_based_sampling import geometric_support, conditional_rim_reference
from .velocity_capture_sampling import VelocityCaptureDH, VelocityCaptureSamplingDH


def release_fraction(support, side, tolerance):
    if support['region'] != 'rim' or not side:
        return 1.
    other = 1 if side > 0 else 0
    return float(np.clip((support['gaps'][other]-tolerance)/(2*tolerance), 0., 1.))


def blended_rim_reference(plant, velocity, normal, support, side):
    tolerance = .0005
    # Same declared geometric tolerance as the default CaptureModel. The
    # release blend spans 0.5--1.5mm, without changing physical gap geometry.
    blend = release_fraction(support, side, tolerance)
    return conditional_rim_reference(plant, np.asarray(velocity)*blend, normal, support, side)


class PhaseCaptureDH(VelocityCaptureDH):
    command = FunctionType(VelocityCaptureDH.command.__code__,
        dict(VelocityCaptureDH.command.__globals__, conditional_rim_reference=blended_rim_reference),
        'command', VelocityCaptureDH.command.__defaults__, VelocityCaptureDH.command.__closure__)

    def measure(self):
        state, phase, axis, match = super().measure()
        support = geometric_support(self.plant, self.normal)
        blend = release_fraction(support, self.support_side, self.capture_model.release_gap_m)
        state[:2] *= blend
        return state, phase, axis, match


class PhaseCaptureSamplingDH(VelocityCaptureSamplingDH):
    def __init__(self, plant, design, path, params=None, model=None, preview_steps=256,
                 position_multiplier=8., tilt_multiplier=2.):
        super().__init__(plant, design, path, params, model, preview_steps,
                         position_multiplier, tilt_multiplier)
        if abs(self.model_options.release_gap_m-.0005) > 1e-12:
            raise ValueError('This diagnostic variant declares a 0.5mm release tolerance')
        self.base = PhaseCaptureDH(plant, design, model=self.model_options)
        self.roll = PhaseCaptureDH(self.prediction, design, model=self.model_options)
        self.base.task_path = self.roll.task_path = path
