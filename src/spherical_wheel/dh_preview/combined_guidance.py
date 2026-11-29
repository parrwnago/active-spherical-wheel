"""The combined controller's task guidance as an auxiliary trajectory for native N (opt-in).

Idea: the combined (DH-preview) lineage tracked better than native N on some
routes (hills_eight_directions, rough_side_to_side) but was less robust as a
whole controller. Here the combined controller does not command anything. Its
task-level guidance (the velocity and acceleration it would itself track) is
handed to native N as N's reference, and N's own observer, LQR, fade and
clipping act unchanged. Guidance is applied only while the path is moving.

Guidance modes, both from model_based_sampling.CaptureModel defaults:
  'velocity'  DHP's ``nominal_acceleration_reference``: path velocity plus a
              bounded position correction (2 rad/s x error, at most 0.06 m/s);
              path acceleration (at most 0.6 m/s^2)
  'capture'   the original combined ``task_recovery``: the same velocity, and a
              critically damped acceleration toward the path (at most 0.6 m/s^2),
              which also changes N's lean reference

Both are stateless functions of the current state and the path, so the
combined controller need not run in a shadow loop. Same information as N.
"""
import numpy as np

from ..offroad_control import OffroadController
from .model_based_sampling import CaptureModel, task_recovery
from .velocity_capture_sampling import nominal_acceleration_reference

GUIDANCE = {'velocity': nominal_acceleration_reference, 'capture': task_recovery}


class CombinedGuidedController(OffroadController):
    """Native N tracking the combined controller's task guidance instead of the raw path."""
    def __init__(self, *args, guidance='velocity', capture_model=None, **kwargs):
        if guidance not in GUIDANCE:
            raise ValueError(f'guidance must be one of {tuple(GUIDANCE)}')
        super().__init__(*args, **kwargs)
        self.guidance, self.capture_model = guidance, capture_model or CaptureModel()
        self.last_guidance = None

    def command(self, xy, velocity, acceleration):
        velocity, acceleration = np.asarray(velocity, float), np.asarray(acceleration, float)
        if np.linalg.norm(velocity) > 0:
            data = self.plant.data
            guided_acceleration, guided_velocity = GUIDANCE[self.guidance](
                data.qpos[:2].copy(), data.qvel[:2].copy(), (xy, velocity, acceleration), self.capture_model)
            self.last_guidance = (guided_velocity-velocity, guided_acceleration-acceleration)
            velocity, acceleration = guided_velocity, guided_acceleration
        else:
            self.last_guidance = None
        return super().command(xy, velocity, acceleration)


def guided_controller(guidance):
    """A class with ``run_offroad``'s constructor signature and the guidance bound."""
    class Bound(CombinedGuidedController):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, guidance=guidance, **kwargs)
    return Bound


# A gentler capture guidance: G2 saturated inputs in 20 of 46 jobs (frequency 2 rad/s,
# acceleration up to 0.6 m/s^2), so this halves both.
SOFT_CAPTURE = CaptureModel(frequency_rad_s=1., max_acceleration_m_s2=.3)


def guided_rest_damped_controller(guidance, capture_model=None):
    """Combined guidance while moving plus NRYD's yaw damping once the path has stopped."""
    from .native_heading import RestYawDampingController

    class GuidedRestDamped(CombinedGuidedController, RestYawDampingController):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, guidance=guidance, capture_model=capture_model, **kwargs)
    return GuidedRestDamped
