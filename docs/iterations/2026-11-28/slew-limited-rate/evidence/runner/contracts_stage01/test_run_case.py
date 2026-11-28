"""I88 dispatch/isolation and exact-prefix contracts, without physics."""
from pathlib import Path
from types import SimpleNamespace
import sys
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_case as runner


def test_angular_override_copy_has_no_allocation_reference_mutation():
    native = np.arange(9, dtype=float); saved = native.tobytes()
    result = dict(override_angular_reference=True, rate_body_rad_s=np.array([.1, .2, .3]))
    changed = runner.angular_reference(native, result)
    assert native.tobytes() == saved
    np.testing.assert_array_equal(changed[[0, 1, 2, 6, 7, 8]], native[[0, 1, 2, 6, 7, 8]])
    assert runner.angular_reference(native, dict(override_angular_reference=False)) is native


def test_argument_guard_detects_signedzero_and_nan_payload_change():
    values = np.array([0., np.nan]); same = values.copy()
    assert runner.argument_digest((values, {'loads': np.zeros(4)})) == runner.argument_digest((same, {'loads': np.zeros(4)}))
    same[0] = -0.; assert runner.argument_digest(values) != runner.argument_digest(same)
    same = values.copy(); same.view(np.uint64)[1] ^= np.uint64(1)
    assert runner.argument_digest(values) != runner.argument_digest(same)


def test_feedback_only_rate_restores_native_held_reference_and_preserves_arguments():
    data = SimpleNamespace(time=105.6, xmat=np.eye(3).reshape(1, 9), qpos=np.r_[np.zeros(3), 1., np.zeros(6)], qvel=np.zeros(9))
    controller = SimpleNamespace(plant=SimpleNamespace(data=data, fork_id=0), _held=None)
    seen = []
    def feedback(q, v, ff, n, m, touching):
        seen.append(v.copy())
        if touching: controller._held = dict(vref=v.copy(), loads=m['loads_N'].copy())
        returned = v.copy(); returned[2] = -float(n[:2]@v[:2])/max(n[2], .2)
        return np.zeros(5), dict(reference_qvel=returned)
    controller._terrain_feedback = feedback
    capture = runner.RateCapture('S', None); capture.initialize(controller)
    qref = np.r_[np.zeros(3), 1., np.zeros(6)]; vref = np.arange(9, dtype=float); vref[3:6] = 0.
    normal = np.array([.1, 0., np.sqrt(.99)]); ff = np.arange(5, dtype=float); measurement = dict(loads_N={'shell_A': 1.})
    digest = runner.argument_digest((qref, vref, ff, normal, measurement, True))
    controller._terrain_feedback(qref, vref, ff, normal, measurement, True)
    data.time += .005; qref[3:7] = [np.cos(.002/2), 0., np.sin(.002/2), 0.]
    digest = runner.argument_digest((qref, vref, ff, normal, measurement, True))
    _, returned = controller._terrain_feedback(qref, vref, ff, normal, measurement, True)
    assert digest == runner.argument_digest((qref, vref, ff, normal, measurement, True))
    assert 0. < np.linalg.norm(returned['reference_qvel'][3:6]) <= np.radians(150.)*.005+1e-12
    np.testing.assert_array_equal(controller._held['vref'], vref)
    np.testing.assert_array_equal(vref[3:6], np.zeros(3))
    np.testing.assert_array_equal(capture.current['native_reference_quat'], qref[3:7])
    np.testing.assert_array_equal(capture.current['native_feedback_reference_qvel'][[0, 1, 6, 7, 8]], vref[[0, 1, 6, 7, 8]])


def precision():
    result = {key: np.zeros((5, 2)) for key in ('exact_qpos', 'exact_qvel', 'exact_observer_wrench',
        'exact_observer_generalized', 'exact_observer_interval_mean', 'exact_previous_applied',
        'truth_time_s', 'truth_patch_loads_N', 'truth_patch_points_m', 'truth_patch_contact_counts', 'truth_equivalent_point_m')}
    result.update(time_s=np.array([105.39, 105.395, 105.4, 105.405, 105.41]), exact_applied=np.zeros((5, 5)))
    for i in range(79-len(result)): result[f'other_{i}'] = np.zeros(5)
    return result


def test_prefix_includes_nominal_activation_boundary_and_first_applied_state(tmp_path):
    native = precision(); changed = {k: v.copy() for k, v in native.items()}
    changed['exact_applied'][3, 0] = .1; changed['exact_qpos'][4, 0] = .2
    n, r = tmp_path/'n.npz', tmp_path/'r.npz'; np.savez(n, **native); np.savez(r, **changed)
    assert runner.prefix_comparison(n, r)['first_applied_difference_index'] == 3
    changed['exact_observer_wrench'][3, 0] = .01; np.savez(r, **changed)
    with pytest.raises(AssertionError, match='before first applied'):
        runner.prefix_comparison(n, r)


def test_prefix_rejects_even_signedzero_reference_change_before_activation(tmp_path):
    native = precision(); changed = {k: v.copy() for k, v in native.items()}
    changed['other_0'][2] = -0.
    n, r = tmp_path/'n.npz', tmp_path/'r.npz'; np.savez(n, **native); np.savez(r, **changed)
    with pytest.raises(AssertionError, match='Inactive prefix'):
        runner.prefix_comparison(n, r)
