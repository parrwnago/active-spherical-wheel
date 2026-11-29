"""Ablation-derived variant: avoid a second acceleration-to-lean feedback loop.

The original DH LQR still supplies state feedback. Position recovery also
modifies the desired rolling velocity. Acceleration-to-lean uses the TASK's
nominal acceleration only; adding another high-bandwidth position/velocity
PD through this channel caused the observed 3Hz oscillation. Geometric rim
unloading and private support-hypothesis rollouts are retained unchanged.
"""
from types import FunctionType

import numpy as np

from .model_based_sampling import (ComputedCaptureDH, ModelBasedSamplingDH,
                                    limit_norm, task_recovery)


def nominal_acceleration_reference(position, velocity, reference, model):
    _, velocity_command = task_recovery(position, velocity, reference, model)
    acceleration = limit_norm(np.asarray(reference[2]), model.max_acceleration_m_s2)
    return acceleration, velocity_command


class VelocityCaptureDH(ComputedCaptureDH):
    # Private globals preserve the original implementation and __class__
    # closure; no global monkeypatch of the old controller is performed.
    command = FunctionType(ComputedCaptureDH.command.__code__,
        dict(ComputedCaptureDH.command.__globals__, task_recovery=nominal_acceleration_reference),
        'command', ComputedCaptureDH.command.__defaults__, ComputedCaptureDH.command.__closure__)


class VelocityCaptureSamplingDH(ModelBasedSamplingDH):
    def __init__(self, plant, design, path, params=None, model=None, preview_steps=256,
                 position_multiplier=8., tilt_multiplier=2.):
        super().__init__(plant, design, path, params, model, preview_steps,
                         position_multiplier, tilt_multiplier)
        self.base = VelocityCaptureDH(plant, design, model=self.model_options)
        self.roll = VelocityCaptureDH(self.prediction, design, model=self.model_options)
        self.base.task_path = self.roll.task_path = path
