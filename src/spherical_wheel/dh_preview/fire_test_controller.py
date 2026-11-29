"""Reference interface for the existing DH v4; no new gains or slope remedies.

Multiple inheritance keeps the v4 supervisor's original implementation. Only
the v3 blend's feedback errors acquire position/rate/acceleration references.
The runner supplies the same rolling-reference allocator used by upstream.
"""
import numpy as np
from .dh_blend import (
    DHBlendAdapter, DHYawAlignAdapter, quat_to_matrix,
)


class ReferenceBlend(DHBlendAdapter):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.reference_velocity = np.zeros(9)
        self.reference_belt = np.zeros(2)
        self.reference_acceleration = np.zeros(2)

    def set_reference(self, xy, qvel, belt, acceleration):
        self.anchor = np.asarray(xy, float).copy()
        self.reference_velocity = np.asarray(qvel, float).copy()
        self.reference_belt = np.asarray(belt, float).copy()
        self.reference_acceleration = np.asarray(acceleration, float).copy()

    def measure(self):
        x, phase, axis, match = super().measure()
        rotation = quat_to_matrix(self.plant.data.qpos[3:7])
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        heading = np.array([[c, s], [-s, c]])
        gravity = abs(self.plant.config['simulation']['gravity_m_s2'][2])
        ax, ay = self.reference_acceleration
        desired_tilt = heading @ np.array([-np.arctan2(ay, gravity), np.arctan2(ax, gravity)])
        x[2:4] -= desired_tilt
        x[7:10] -= self.reference_velocity[6:9] * np.array([1., 1., -1.])
        return x, phase, axis, match

    def command(self):
        # Same operations as DHBlendAdapter.command, except the reference belt
        # speed is subtracted from its feedback state. At a zero reference the
        # whole v4 command must match the original implementation exactly.
        x, phase, axis, match = self.measure()
        polar = np.arccos(min(1., abs(axis[2])))
        weight = self.design.belt_weight(polar)
        index = 0 if axis[2] < 0 else 1
        torque = np.zeros(3)
        if weight < 1:
            torque += (1 - weight) * (-self.design.shell_gain(phase) @ x)
        if weight > 0:
            gain = self.design.belt_gains[1 if index == 0 else 0]
            state = np.r_[x, self.belt[index] - self.reference_belt[index]]
            out = -gain @ state
            torque += weight * out[:3]
            self.belt_request = self.belt[index] + self.plant.dt * out[3]
            stepped = np.clip(self.belt_request, -.3, .3)
            self.belt[index] = (1 - weight) * match + weight * stepped
        else:
            self.belt[index] = match
            self.belt_request = match
        self.belt[1 - index] = (1 - weight) * match
        self.mode_log.append(0 if weight < .5 else 1 + index)
        self._last = (x, weight, axis)
        return np.r_[torque[0], torque[1], -torque[2], self.belt if self.belt_enabled else np.zeros(2)]


class DHReferenceV4(DHYawAlignAdapter, ReferenceBlend):
    """Unchanged v4 yaw/keep-out supervisor over reference-aware v3 feedback."""
