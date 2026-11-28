"""I89 hold/isolation/parity contracts; no physics or gain construction."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util
import json
from unittest.mock import patch

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('i89_contract_runner', HERE/'run_case.py')
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)


def test_hold_has_exact_anchor20commands_native_release_and_no_aliases():
    policy = m.HoldingVector(True)
    anchor = np.array([.3, .1, 0., 0., 0.])
    rows = []
    for tick in range(21105, 21130):
        native = anchor+np.array([(tick-21107)*.001, 0., 0., 0., 0.])
        row = policy.update(tick*.005-2e-11, native); rows.append(row)
        if row['hold_active']:
            np.testing.assert_array_equal(row['used_support_command'], anchor)
        else:
            np.testing.assert_array_equal(row['used_support_command'], native)
        native[:] = 99.
    assert sum(row['hold_active'] for row in rows) == 20
    assert sum(row['anchor_captured'] for row in rows) == 1
    entry = next(row for row in rows if row['anchor_captured'])
    assert not entry['holding_delta'].any()
    assert not rows[-1]['hold_active']
    np.testing.assert_array_equal(policy._anchor, anchor)


def test_native_disabled_still_caches_entry_but_never_changes_contribution():
    policy = m.HoldingVector(False)
    for tick in range(21106, 21129):
        row = policy.update(tick*.005, np.array([tick/1e5, .1, 0., 0., 0.]))
        assert not row['hold_active'] and not row['holding_delta'].any()
    assert policy._anchor is not None and np.linalg.norm(policy._anchor) > 0


def test_skipped_zero_or_duplicate_anchor_fail_explicitly():
    with pytest.raises(ValueError, match='entry was skipped'):
        m.HoldingVector(True).update(105.54, np.ones(5))
    with pytest.raises(ValueError, match='nonzero anchor'):
        m.HoldingVector(True).update(105.535, np.zeros(5))
    policy = m.HoldingVector(True); policy.update(105.535, np.ones(5))
    with pytest.raises(ValueError, match='One support evaluation'):
        policy.update(105.535, np.ones(5))


def fake_controller(controller_type=SimpleNamespace):
    data = SimpleNamespace(qpos=np.r_[np.zeros(3), 1., np.zeros(6)], qvel=np.zeros(9), time=105.535)
    private = SimpleNamespace(qpos=np.zeros(10), qvel=np.zeros(9), time=0.,
        xpos=np.zeros((2, 3)), xmat=np.zeros((2, 9)))
    observer = SimpleNamespace(generalized=np.zeros(9), interval_mean=np.zeros(9),
        _previous=(105.53, np.eye(9), np.zeros(9), np.zeros(9)), update=lambda *a: None)
    synchronizer = SimpleNamespace(_data=private, _plane=(np.zeros(3), np.array([0., 0., 1.])),
                                  preview=lambda *a: None)
    gain = np.arange(90., dtype=float).reshape(5, 18)*1e-4
    c = controller_type(plant=SimpleNamespace(data=data, last_input=np.zeros(5)),
        params=SimpleNamespace(support_feedforward=1.), observer=observer, synchronizer=synchronizer,
        estimator=SimpleNamespace(normal=np.array([0., 0., 1.]), loaded=True),
        nominal_joints=np.zeros(3), _vref=np.zeros(9), _held=None,
        _plane=(np.zeros(3), np.array([0., 0., 1.])), _sync={'commands':np.zeros(5)},
        _slow_normal=np.array([0., 0., 1.]), _yaw_error=None,
        ordinary={'design': {'K':gain.copy()}}, support_native_calls=0)
    def support(normal, loads):
        c.support_native_calls += 1
        return np.array([.3+(c.plant.data.time-105.535), .1, 0., 0., 0.])
    def feedback(qref, vref, feedforward, normal, measurement, touching):
        c._held = dict(loads=measurement['loads_N'].copy(), gain=gain.copy(), vref=vref.copy(), feedforward=feedforward.copy())
        actual = c.support_torque(normal, measurement['loads_N'])
        projected = vref.copy(); projected[2] = -float(normal[:2]@vref[:2])/max(normal[2], .2)
        return actual+feedforward, dict(support_torque=actual.copy(), reference_qvel=projected,
            K=gain.copy(), error=np.zeros(18))
    c.support_torque = support; c._terrain_feedback = feedback
    c.reference_attitude = lambda normal, acceleration: np.array([1., 0., 0., 0.])
    return c


def native_command(controller, xy, velocity, acceleration):
    c = controller; c.observer.update(); c.synchronizer.preview()
    qref = c.plant.data.qpos.copy(); qref[:2] = xy
    vref = np.r_[velocity, np.zeros(7)]; ff = np.array([0., .02, 0., 0., 0.])
    normal = np.array([.1, 0., np.sqrt(.99)])
    measurement = {'loads_N': {'shell_A':18., 'shell_B':0., 'belt_A':0., 'belt_B':0.}}
    applied, feedback = c._terrain_feedback(qref, vref, ff, normal, measurement, True)
    info = dict(requested=applied.copy(), support_command=feedback['support_torque'],
        estimate={'normal':normal}, measurement=measurement, reference_quat=qref[3:7].copy(),
        reference_qpos=qref, reference_qvel=vref, feedback_reference_qvel=feedback['reference_qvel'],
        feedback_gain=feedback['K'], error=feedback['error'], heading_command=np.zeros(5))
    return applied, info


def test_hook_changes_only_support_and_parent_guard_does_not_recall_native():
    c = fake_controller(); rows, counts = [], {}
    hook = m.HoldingCapture('H', native_command, rows, counts)
    xy, vel, acc = np.zeros(2), np.array([.01, .02]), np.zeros(2)
    _, first = hook.command(c, xy, vel, acc); hook.parent_guard(c, first, xy, acc)
    c.plant.data.time = 105.54
    _, second = hook.command(c, xy, vel, acc); hook.parent_guard(c, second, xy, acc)
    assert c.support_native_calls == hook.support_calls == hook.feedback_calls == hook.command_calls == 2
    assert counts == dict(commands=2, previews=2, observer_updates=2)
    np.testing.assert_array_equal(second['support_command'], first['support_command'])
    assert hook.rows[-1]['native_support_command'][0] > second['support_command'][0]
    np.testing.assert_array_equal(first['reference_qpos'], second['reference_qpos'])
    np.testing.assert_array_equal(first['reference_qvel'], second['reference_qvel'])
    np.testing.assert_array_equal(c._held['vref'], second['reference_qvel'])
    assert hook.rows[-1]['arguments_unchanged'] and len(rows) == 2
    np.testing.assert_array_equal(hook.rows[-1]['support_input_normal'], second['estimate']['normal'])
    np.testing.assert_array_equal(hook.rows[-1]['support_input_loads_N'], [18., 0., 0., 0.])
    assert not np.shares_memory(hook.rows[-1]['support_input_normal'], second['estimate']['normal'])


def test_native_capture_returns_unmodified_holding_and_references():
    c = fake_controller(); hook = m.HoldingCapture('N', native_command, [], {})
    for moment in [105.535, 105.54]:
        c.plant.data.time = moment
        hook.command(c, np.zeros(2), np.zeros(2), np.zeros(2))
        assert not hook.current['holding_delta'].any()
        assert not hook.current['hold_active']


def test_installed_class_hook_binds_controller_and_observer_once():
    class Controller(SimpleNamespace):
        command = native_command
    controller = fake_controller(Controller)
    hook = m.HoldingCapture('N', native_command, [], {})
    with patch.object(Controller, 'command', m.command_descriptor(hook)):
        controller.command(np.zeros(2), np.zeros(2), np.zeros(2))
    assert hook.controller is controller
    assert hook.command_calls == hook.support_calls == hook.feedback_calls == 1


def test_guard_rejects_gain_or_support_tampering_without_extra_native_call():
    c = fake_controller(); hook = m.HoldingCapture('H', native_command, [], {})
    _, info = hook.command(c, np.zeros(2), np.zeros(2), np.zeros(2))
    calls = c.support_native_calls
    info['support_command'] = info['support_command']+.01
    with pytest.raises(AssertionError): hook.parent_guard(c, info, np.zeros(2), np.zeros(2))
    info['support_command'] = hook.current['used_support_command'].copy()
    info['feedback_gain'] = info['feedback_gain']+.01
    with pytest.raises(AssertionError, match='gain routing'): hook.parent_guard(c, info, np.zeros(2), np.zeros(2))
    assert c.support_native_calls == calls


@pytest.mark.parametrize('duplicate', ['observer', 'preview'])
def test_duplicate_native_observer_or_preview_rejected(duplicate):
    c = fake_controller()
    def wrong(controller, *args):
        result = native_command(controller, *args)
        if duplicate == 'observer': controller.observer.update()
        else: controller.synchronizer.preview()
        return result
    hook = m.HoldingCapture('N', wrong, [], {})
    with pytest.raises(AssertionError, match='Exactly one native'):
        hook.command(c, np.zeros(2), np.zeros(2), np.zeros(2))


def test_settings_exact_schema_and_capture_counts():
    m.validate_settings({'iteration':'I-89', 'runner_settings':m.SETTINGS.copy()})
    with pytest.raises(ValueError):
        m.validate_settings({'iteration':'I-89', 'runner_settings':dict(m.SETTINGS, physical_stop_s=133.)})
    assert m.SETTINGS['expected_substeps'] == 1300 and m.SETTINGS['expected_holds'] == 260
    assert sum(m.in_capture_window(i*.005) for i in range(21301)) == 261


def prefix_data():
    n = m.SETTINGS['expected_precision_rows']
    required = ['exact_qpos','exact_qvel','exact_observer_wrench','exact_observer_generalized',
        'exact_observer_interval_mean','exact_previous_applied','truth_time_s','truth_patch_loads_N',
        'truth_patch_points_m','truth_patch_contact_counts','truth_equivalent_point_m']
    raw = {'time_s':np.arange(n)*.005, 'exact_applied':np.zeros((n,5))}
    raw.update({name:np.zeros((n,1)) for name in required})
    for i in range(79-len(raw)): raw['signal'+str(i)] = np.zeros((n,1))
    return raw


def test_matched_prefix_preserves_entry_kick_and_state_before_first_input(tmp_path):
    native = prefix_data(); probe = {k:v.copy() for k,v in native.items()}
    first = 21108; probe['exact_applied'][first,0] = .001
    np.savez_compressed(tmp_path/'n.npz', **native); np.savez_compressed(tmp_path/'h.npz', **probe)
    result = m.verify_matched_prefix(tmp_path/'n.npz',tmp_path/'h.npz')
    assert result['first_applied_difference_index'] == first and result['prefix_rows'] == 21108
    probe['exact_qvel'][first,0] = .01
    np.savez_compressed(tmp_path/'bad.npz', **probe)
    with pytest.raises(AssertionError, match='history changed'):
        m.verify_matched_prefix(tmp_path/'n.npz',tmp_path/'bad.npz')


def test_prefix_detects_signed_zero_and_raw_trace_metadata_exception(tmp_path):
    native = prefix_data(); probe = {k:v.copy() for k,v in native.items()}
    probe['signal0'][0,0] = -0.
    np.savez_compressed(tmp_path/'n.npz', **native); np.savez_compressed(tmp_path/'bad.npz', **probe)
    with pytest.raises(AssertionError, match='prefix changed'):
        m.verify_matched_prefix(tmp_path/'n.npz',tmp_path/'bad.npz')
    np.savez_compressed(tmp_path/'t0.npz', time_s=np.array([1.]), held_input=np.zeros((1,5)), metadata_json='original')
    np.savez_compressed(tmp_path/'t1.npz', time_s=np.array([1.]), held_input=np.zeros((1,5)), metadata_json='new caller')
    assert m.trace_parity(tmp_path/'t0.npz',tmp_path/'t1.npz')['passed']
    np.savez_compressed(tmp_path/'t2.npz', time_s=np.array([1.]), held_input=np.ones((1,5)), metadata_json='new caller')
    assert not m.trace_parity(tmp_path/'t0.npz',tmp_path/'t2.npz')['passed']
