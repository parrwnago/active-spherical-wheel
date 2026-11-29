"""Runner-compatible entry point for the combined DH-preview controller.

``DHPreviewOffroadController`` exposes what ``offroad_experiments.run_offroad``
and ``place_on_ground`` use from ``OffroadController`` (``plant``,
``ordinary``, ``lean_factor``, ``carrier_id``, ``reset``, ``command``,
``after_step``), so the unchanged runner, logging and mobility scoring drive
it. Port of the adapter used by the TheSphere benchmark campaigns, reduced to
what this controller needs.

Ground information, chosen with ``ground``:

  'map'              the declared terrain map (the DHP-01 campaigns). The
                     controller runs on the simulated plant; the solver
                     contact is measured AFTER the command, for the run log
                     only, and is never fed back.
  'native_estimate'  no terrain map (DHP-02). The controller runs on the
                     ``StateMirror`` that ``run_offroad`` gives ``hardware``
                     mode, which carries the robot's state and applied inputs
                     only, and it uses the native hardware-mode ground
                     estimate (ground_estimate.py). Same information as the
                     native ``hardware`` controller.

Both modes use the exact simulated robot state. Neither is a sensor-noise or
hardware result.
"""
import time

import numpy as np

from ..contact_sensing import measure_contact
from ..offroad_control import OffroadController, OffroadParams
from .balance_lqr import AnalyticBalanceLQR, Weights
from .cap_switch import cap_preview_variant
from .contact_pipeline import optional_sampler_class
from .gap_control import SamplingParameters
from .ground_estimate import NativeGroundEstimate
from .model_based_sampling import CaptureModel
from .tracking_gap_control import geometric_gravity_torque

# Heading v2: hold heading through free-shell momentum; frozen at rest; 3.5 rad/s target cap.
HEADING_V2 = dict(heading_mode='hold', rest_speed_m_s=.02, free_target_cap_rad_s=3.5)
# The evaluated candidate: v2 + shell traction guard + slow turns that avoid
# grazing a polar cap on slopes steeper than 5 deg.
DEFAULT_SETTINGS = dict(heading=dict(HEADING_V2, heading_mode='graze', max_turn_rate=.06), slip={})
# What the runner must pass so that run_offroad hands this controller the plant itself.
RUN_PARAMS = dict(mode='terrain_aware', schedule_on_ground_normal=False,
                  rolling_allocation='least_squares', track_contact_point=False)
# ... or, for ground='native_estimate', the StateMirror (as for native hardware mode).
RUN_PARAMS_MAP_FREE = dict(RUN_PARAMS, mode='hardware')
GROUND_SOURCES = ('map', 'native_estimate')
# Support-side policy near the gap: 'dh_preview' (DHP-01/02: 120 ms DH-FK
# preview plus the settings' layers) or 'sampling' (the original combined
# controller with private MuJoCo roll-outs; settings do not apply).
POLICIES = ('dh_preview', 'sampling')


def run_params(ground='map'):
    """``OffroadParams`` keywords for ``run_offroad`` with this ground source."""
    if ground not in GROUND_SOURCES:
        raise ValueError(f'ground must be one of {GROUND_SOURCES}')
    return dict(RUN_PARAMS if ground == 'map' else RUN_PARAMS_MAP_FREE)


def up_quaternion(up):
    up = np.asarray(up, float)
    scalar = np.sqrt(max(0., (1.+up[2])/2.))
    return np.array([scalar, -up[1]/(2*scalar), up[0]/(2*scalar), 0.])


class RawCommandRecorder:
    """Observe the controller's own command returns; never rerun or change them.

    A preview decision step returns the private roll's first command; other
    steps return the live inner controller's. Each returned request is checked
    against the applied command, so saturation accounting uses the true
    pre-clipping request.
    """
    def __init__(self, sampler):
        self.sampler = sampler
        self.raw_base = None
        self.raw_candidates = {}
        original_base, original_roll = sampler.base.command, sampler.roll.command

        def base_command():
            raw = original_base()
            self.raw_base = np.array(raw, copy=True)
            return raw

        def roll_command():
            raw = original_roll()
            if abs(float(sampler.prediction.data.time)-float(sampler.plant.data.time)) < 1e-8:
                self.raw_candidates[sampler.roll.support_side] = np.array(raw, copy=True)
            return raw
        sampler.base.command, sampler.roll.command = base_command, roll_command

    def command(self):
        self.raw_base, self.raw_candidates = None, {}
        count = len(self.sampler.diagnostics)
        applied = self.sampler.command()
        requested = self.raw_candidates[self.sampler.selected_side] if len(self.sampler.diagnostics) > count else self.raw_base
        if requested is None:
            raise RuntimeError('No pre-clipping command recorded')
        bounds = self.sampler.plant.bounds
        np.testing.assert_allclose(np.clip(requested, -bounds, bounds), np.clip(applied, -bounds, bounds),
                                   atol=1e-12, rtol=0.)
        return np.asarray(applied), requested


class DHPreviewOffroadController:
    """Drop-in for ``OffroadController`` in ``run_offroad`` (bind ``path`` first).

    ``design`` is the runner's flat gain library; it is used only to borrow the
    ordinary placement data (and, map-free, the native estimator objects).
    Feedback comes from the analytic DH-model LQR.
    """
    def __init__(self, plant, design, params=None, phase=None, record_diagnostics=False, *,
                 path, settings=None, analytic_design=None, ground='map', policy='dh_preview',
                 execute_steps=20):
        if record_diagnostics:
            raise ValueError('Use the common run log; hardware-only diagnostic columns are not produced')
        if ground not in GROUND_SOURCES:
            raise ValueError(f'ground must be one of {GROUND_SOURCES}')
        if policy not in POLICIES:
            raise ValueError(f'policy must be one of {POLICIES}')
        self.policy = policy
        if execute_steps < 1:
            raise ValueError('execute_steps must be positive')
        self.execute_steps = int(execute_steps)  # control steps (5 ms) each plan or preview choice is held
        mapped = getattr(plant, 'terrain', None) is not None
        if mapped != (ground == 'map'):
            raise ValueError("ground='map' needs the simulated plant, 'native_estimate' the StateMirror; "
                             'pass run_params(ground) to run_offroad')
        self.plant, self.params, self.path, self.ground = plant, params, path, ground
        if ground == 'map':
            placement = OffroadController(plant, design, OffroadParams(), phase)
            self.ground_estimate = None
        else:
            # Native hardware mode on the same mirror; only its estimator runs.
            placement = OffroadController(plant, design, OffroadParams(mode='hardware'), phase)
            self.ground_estimate = NativeGroundEstimate(placement, rollouts=policy == 'sampling')
        self.ordinary, self.lean_factor = placement.ordinary, placement.lean_factor
        self.carrier_id = placement.carrier_id
        self.analytic_design = analytic_design or AnalyticBalanceLQR(weights=Weights(yaw_rate_rad_s=2.))
        self.settings = DEFAULT_SETTINGS if settings is None else settings
        self.inner = None

    def reset(self, phase=None):
        if self.ground_estimate is not None:
            # The mirror already follows the placed robot (place_on_ground).
            self.ground_estimate.reset(phase)
            self.plant.ground_estimate = self.ground_estimate
        if self.policy == 'dh_preview':
            sampler, sampling = cap_preview_variant(**self.settings), False
        else:
            # The original combined sampling controller ("Combined/sample"), as the
            # TheSphere adapter built it: private MuJoCo roll-outs choose the support side.
            sampler, sampling = optional_sampler_class(), True
        self.inner = sampler(self.plant, self.analytic_design, self.path,
                             params=SamplingParameters(execute_steps=self.execute_steps, recovery_horizon_steps=256),
                             model=CaptureModel(), preview_steps=256, sampling_enabled=sampling)
        self.recorder = RawCommandRecorder(self.inner)
        self.command_times = []

    def command(self, xy, velocity, acceleration):
        started = time.perf_counter()
        if self.ground_estimate is not None:
            self.ground_estimate.update()  # once per interval, before the controller reads the normal
        command, requested = self.recorder.command()
        self.command_times.append(time.perf_counter()-started)
        base = self.inner.base
        normal = np.array(base.normal, copy=True)
        support = self.plant.data.xmat[self.carrier_id].reshape(3, 3).T@normal
        if self.ground_estimate is None:
            measurement = measure_contact(self.plant)  # evaluation only, after the command
            friction, observed = float(self.plant.ground['friction']), None
        else:
            # The mirror has no contacts; run_offroad measures the simulated robot itself.
            measurement = None
            friction, observed = float(self.ground_estimate.estimate['friction']), self.ground_estimate.sensed
        diagnostics = dict(requested=requested, estimate=dict(normal=normal, friction=friction),
                           measurement=measurement, reference_quat=up_quaternion(base.computed_up),
                           effective_phase_rad=float(np.arctan2(-support[0], support[2])), drive_fade=np.ones(5),
                           support_torque=geometric_gravity_torque(self.plant, normal))
        if observed is not None:
            diagnostics['observed'] = observed
        return np.clip(command, -self.plant.bounds, self.plant.bounds), diagnostics

    def after_step(self):
        pass


def bound_controller(path, settings=None, ground='map', policy='dh_preview', execute_steps=20):
    """A class with ``run_offroad``'s constructor signature, path, ground source and policy bound."""
    class Bound(DHPreviewOffroadController):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, path=path, settings=settings, ground=ground, policy=policy,
                             execute_steps=execute_steps, **kwargs)
    return Bound
