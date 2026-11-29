"""Deterministic120ms DH preview comparator; no contact-force prediction.

Predeclared follow-up to the neutral-policy ablation. Same combined inner
feedback/reference and100ms commitment, but incoming support is selected from
constant-generalized-velocity FK instead of private physical rollout scores.
"""
import time

import mujoco
import numpy as np

from .contact_pipeline import optional_sampler_class
from .dh_support_estimation import NativeDHFrames


class DHPreviewCapture(optional_sampler_class()):
    def __init__(self, *args, sampling_enabled=False, **kwargs):
        super().__init__(*args, sampling_enabled=False, **kwargs)
        self.frames = NativeDHFrames(self.plant.model, self.base.R)
        self.preview_horizon_s = .12

    def command(self):
        if self.remaining > 0:
            self.remaining -= 1
            return self.base.command()
        offset = abs(self.base.axial_offset())
        xy, velocity, _ = self.path(float(self.plant.data.time))
        error = np.linalg.norm(xy-self.plant.data.qpos[:2])
        idle = error < .003 and np.linalg.norm(self.plant.data.qvel[:2]-velocity) < .01
        preparing = float(self.plant.data.time) < float(getattr(self.path, 'start_s', 0.))
        if offset >= self.params.activation_m or idle or preparing:
            self.base.support_side = 0
            return self.base.command()
        started = time.perf_counter()
        q = self.plant.data.qpos.copy()
        mujoco.mj_integratePos(self.plant.model, q, self.plant.data.qvel, self.preview_horizon_s)
        axis = self.frames.evaluate(q)['shell_axis']
        future_offset = -self.base.R*float(axis@self.base.normal)
        # A positive support offset belongs to shell A. The0.5mm deadband is
        # the existing declared geometric release scale, not tuned on scores.
        if abs(future_offset) > self.model_options.release_gap_m:
            self.selected_side = 1 if future_offset > 0 else -1
        elif not self.selected_side:
            current = -self.base.R*float(self.frames.evaluate(self.plant.data.qpos)['shell_axis']@self.base.normal)
            self.selected_side = 1 if current >= 0 else -1
        self.base.support_side = self.selected_side
        self.remaining = self.params.execute_steps-1
        # Evaluate ONE current-state feedback action through the same clone
        # hook used by RawCommandRecorder. No physics step or future contact
        # reaction is evaluated for policy selection. Transfer its controller
        # memory exactly as the existing sampler does for a selected action.
        self.prediction.reset_from(self.plant)
        self.roll.restore_memory(self.base.memory())
        self.roll.support_side = self.selected_side
        command = self.roll.command()
        self.base.restore_memory(self.roll.memory())
        self.diagnostics.append(dict(time_s=float(self.plant.data.time), selected_side=self.selected_side,
            wall_s=time.perf_counter()-started, horizon_s=self.preview_horizon_s,
            forecast_kind='DH FK at constant generalized velocity; filtered local normal held',
            predicted_offset_m=future_offset, constraints_checked=False, predicted_feasible=None,
            all_candidates_failed=False, fallback='not_applicable_no_candidate_optimization',
            candidate_count=0, execute_steps=self.params.execute_steps))
        return np.clip(command, -self.plant.bounds, self.plant.bounds)
