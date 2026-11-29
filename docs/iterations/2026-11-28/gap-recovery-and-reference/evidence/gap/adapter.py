"""I95 result-owned integration of bounded posture transfer, no core edits."""
from contextlib import contextmanager
from unittest.mock import patch
import numpy as np

from spherical_wheel.gap_recovery import (
    GapRecovery, GapRecoverySettings, apply_world_lean, quaternion_up)


class FeatureAdapter:
    def __init__(self, controller):
        self.controller = controller
        self.recovery = GapRecovery(controller.weight, controller.radius,
            controller.gap_half, controller.params.gap_margin_m, GapRecoverySettings())
        self.previous_requested = None
        self._diagnostics = None

    @contextmanager
    def command_context(self, velocity):
        controller = self.controller
        native = controller._terrain_feedback
        self._diagnostics = None
        requested_velocity = np.asarray(velocity, float).copy()
        def feedback(qref, vref, feedforward, normal, measurement, touching):
            if self._diagnostics is not None:
                raise AssertionError('One native feedback call required per gap update')
            data = controller.plant.data
            axis = data.xmat[controller.carrier_id].reshape(3,3)[:,0].copy()
            up = data.xmat[controller.plant.fork_id].reshape(3,3)[:,2].copy()
            loads = np.array([measurement['loads_N'][name] for name in ['shell_A','shell_B','belt_A','belt_B']],float)
            saturated = (False if self.previous_requested is None else
                bool(np.any(abs(self.previous_requested) >= .95*np.asarray(controller.plant.bounds))))
            raw_qref, raw_vref = np.array(qref,copy=True), np.array(vref,copy=True)
            state = self.recovery.update(data.time, requested_velocity, data.qvel[:2], loads,
                axis, normal, up, np.linalg.norm(data.qvel[3:6]), saturated)
            native_quat = raw_qref[3:7].copy()
            used_quat, delivered, scale = apply_world_lean(native_quat, state['offset_rad'],
                np.radians(self.recovery.settings.maximum_reference_tilt_deg))
            # Mutation is intentional so native outer reference_qpos records
            # the actual target. Its earlier reference_quat copy is repaired
            # explicitly by finish(), with native/used targets both retained.
            qref[3:7] = used_quat
            before_normal = controller.estimator.normal.copy()
            before_feedforward = np.array(feedforward,copy=True)
            command, info = native(qref,vref,feedforward,normal,measurement,touching)
            np.testing.assert_array_equal(before_normal,controller.estimator.normal)
            np.testing.assert_array_equal(before_feedforward,feedforward)
            self._diagnostics = dict(state, native_qref=raw_qref,
                native_reference_quat=native_quat, used_qref=np.array(qref,copy=True),
                used_reference_quat=np.array(used_quat,copy=True), native_vref=raw_vref,
                delivered_offset_rad=delivered, geometric_projection_scale=scale,
                supplied_inferred_loads_N=loads, supplied_rim_axis_world=axis,
                supplied_normal_world=np.array(normal,copy=True),
                supplied_body_up_world=up, prior_command_near_limit=saturated,
                estimator_normal_unchanged=True, rolling_feedforward_unchanged=True,
                reference_rotation='Left-compose world horizontal tilt Exp([-dy,dx,0]) with native raw quaternion; yaw composition stays native.',
                added_rate_reference=False)
            return command, info
        with patch.object(controller,'_terrain_feedback',feedback):
            yield

    def finish(self, info):
        if self._diagnostics is None:
            raise AssertionError('Gap adapter did not observe native feedback')
        diag = self._diagnostics
        np.testing.assert_array_equal(info['reference_qpos'][3:7],diag['used_reference_quat'])
        info['reference_quat'] = np.array(diag['used_reference_quat'],copy=True)
        self.previous_requested = np.array(info['requested'],copy=True)
        info['gap_recovery'] = diag
        return diag


def validate(controller, info, xy, acceleration, diag):
    """Validate the explicitly changed target; remaining native guard stays external."""
    expected_native = controller.reference_attitude(info['estimate']['normal'],acceleration)
    np.testing.assert_array_equal(diag['native_reference_quat'],expected_native)
    used, delivered, scale = apply_world_lean(expected_native,diag['offset_rad'],
        np.radians(GapRecoverySettings().maximum_reference_tilt_deg))
    np.testing.assert_array_equal(info['reference_quat'],used)
    np.testing.assert_array_equal(info['reference_qpos'][3:7],used)
    np.testing.assert_array_equal(info['reference_qpos'][:2],xy)
    np.testing.assert_array_equal(diag['delivered_offset_rad'],delivered)
    assert diag['geometric_projection_scale'] == scale
    assert diag['estimator_normal_unchanged'] and diag['rolling_feedforward_unchanged']
    assert np.linalg.norm(diag['offset_rad']) <= np.radians(GapRecoverySettings().maximum_offset_deg)+1e-12
    # Native zero-offset commands/targets must stay bit-identical.
    if not np.any(diag['offset_rad']):
        np.testing.assert_array_equal(used,expected_native)
