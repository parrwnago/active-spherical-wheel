"""I88 native-angle, desired-up-rate-only comparison via the untouched I82 harness."""
from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch
import argparse
import copy
import hashlib
import importlib.util
import json
import shutil
import struct
import sys
import traceback

import numpy as np
from spherical_wheel.offroad_control import OffroadController

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
SETTINGS = json.loads((HERE/'settings.json').read_text())
PRECISION_CHILD = Path('native/child/campaign/runs/eight_m100_N/precision.npz')


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def safe(value):
    if isinstance(value, dict): return {str(k): safe(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)): return [safe(v) for v in value]
    if isinstance(value, np.ndarray): return safe(value.tolist())
    if isinstance(value, np.generic): return safe(value.item())
    if isinstance(value, Path): return str(value)
    if isinstance(value, float) and not np.isfinite(value): return None
    return value


def save(path, value):
    with Path(path).open('x') as stream:
        json.dump(safe(value), stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    sys.modules[name] = result
    spec.loader.exec_module(result)
    return result


def preflight(path, arm):
    protocol = json.loads(Path(path).read_text())
    if protocol.get('iteration') != 'I-88' or protocol.get('runner_settings') != SETTINGS:
        raise ValueError('Frozen I88 protocol with exact settings required')
    if arm not in SETTINGS['arms']:
        raise ValueError('One N/S arm required')
    for group in ('source_sha256', 'input_sha256'):
        for name, expected in protocol[group].items():
            if sha(ROOT/name) != expected:
                raise AssertionError('Frozen source/input changed: '+name)
    for path in (Path(__file__).resolve(), ROOT/SETTINGS['policy_module'], ROOT/SETTINGS['old_runner']):
        if protocol['source_sha256'].get(str(path.relative_to(ROOT))) != sha(path):
            raise AssertionError('Canonical I88 dependency absent from registration: '+str(path))
    return protocol


def differing_rows(left, right):
    a, b = np.asarray(left), np.asarray(right)
    if a.shape != b.shape or a.dtype != b.dtype:
        raise ValueError('Equal shape/dtype required for exact comparison')
    if not len(a): return np.zeros(0, bool)
    return np.any(np.ascontiguousarray(a).view(np.uint8).reshape(len(a), -1) !=
                  np.ascontiguousarray(b).view(np.uint8).reshape(len(b), -1), axis=1)


def exact_comparison(first, second):
    with np.load(first, allow_pickle=False) as a, np.load(second, allow_pickle=False) as b:
        if set(a.files) != set(b.files) or len(a.files) != 79:
            raise AssertionError('All original79 precision fields required')
        different = [key for key in a.files if a[key].shape != b[key].shape or a[key].dtype != b[key].dtype or differing_rows(a[key], b[key]).any()]
        if different: raise AssertionError('Native B060 replay differs: '+','.join(different))
        if len(a['time_s']) != SETTINGS['expected_rows'] or abs(float(a['time_s'][-1])-133.) > 1e-8:
            raise AssertionError('Full original133s clock required')
        return dict(all79_fields_exact=True, rows=len(a['time_s']), end_time_s=float(a['time_s'][-1]),
            comparison='dtype,shape,everyuint8byte including signedzero/NaNpayload')


def prefix_comparison(native, candidate):
    with np.load(native, allow_pickle=False) as n, np.load(candidate, allow_pickle=False) as r:
        if set(n.files) != set(r.files) or len(n.files) != 79:
            raise AssertionError('Native/S precision schemas differ')
        common = min(len(n['time_s']), len(r['time_s']))
        before = np.flatnonzero(r['time_s'][:common] <= SETTINGS['active_window_s'][0]+1e-9)
        changed = [key for key in n.files if differing_rows(n[key][before], r[key][before]).any()]
        if changed: raise AssertionError('Inactive prefix changed: '+','.join(changed))
        applied = np.flatnonzero(differing_rows(n['exact_applied'][:common], r['exact_applied'][:common]))
        first = None if not len(applied) else int(applied[0]); through = common if first is None else first+1
        fields = ('time_s', 'exact_qpos', 'exact_qvel', 'exact_observer_wrench', 'exact_observer_generalized',
            'exact_observer_interval_mean', 'exact_previous_applied', 'truth_time_s', 'truth_patch_loads_N',
            'truth_patch_points_m', 'truth_patch_contact_counts', 'truth_equivalent_point_m')
        for key in fields:
            if differing_rows(n[key][:through], r[key][:through]).any():
                raise AssertionError('State/observer history changed before first applied difference: '+key)
        return dict(all79_inactive_prefix_exact=True, inactive_prefix_rows=len(before),
            first_applied_difference_index=first, first_applied_difference_time_s=None if first is None else float(r['time_s'][first]),
            state_observer_prefix_through_first_applied_difference_exact=True)


def argument_digest(values):
    """Guard all array bytes, including signed zero/NaN payload, recursively."""
    h = hashlib.sha256()
    def add(value):
        if isinstance(value, np.ndarray):
            h.update(str((value.dtype.str, value.shape)).encode()); h.update(value.tobytes())
        elif isinstance(value, dict):
            for key in sorted(value): h.update(str(key).encode()); add(value[key])
        elif isinstance(value, (tuple, list)):
            for item in value: add(item)
        elif isinstance(value, (float, np.floating)):
            h.update(struct.pack('!d', float(value)))
        elif value is None or isinstance(value, (str, bool, int, np.integer, np.bool_)):
            h.update(repr(value).encode())
        else: raise TypeError('Unexpected native feedback argument '+type(value).__name__)
    add(values)
    return h.hexdigest()


def angular_reference(vref, result):
    if not result['override_angular_reference']: return vref
    changed = np.asarray(vref, float).copy(); changed[3:6] = result['rate_body_rad_s']
    return changed


class RateCapture:
    def __init__(self, arm, native_command):
        self.arm, self.native_command = arm, native_command
        self.controller = self.policy = self.native_feedback = None
        self.rows, self.observed = [], []
        self.feedback_calls = self.command_calls = 0
        self.current = None

    def initialize(self, controller):
        self.controller = controller
        source = module(ROOT/SETTINGS['policy_module'], '_i88_frozen_desired_up_rate')
        self.policy = source.DesiredUpRate(self.arm == 'S', *SETTINGS['active_window_s'],
            SETTINGS['ramp_s'], SETTINGS['max_rate_deg_s'], SETTINGS['control_dt_s'],
            max_slew_deg_s2=SETTINGS['max_slew_deg_s2'])
        self.native_feedback = controller._terrain_feedback
        def feedback(qref, vref, feedforward, normal, measurement, touching):
            self.feedback_calls += 1
            before = argument_digest((qref, vref, feedforward, normal, measurement, touching))
            native = np.asarray(vref).copy(); quat = np.asarray(qref[3:7]).copy()
            result = self.policy.update(controller.plant.data.time, quat,
                controller.plant.data.xmat[controller.plant.fork_id].reshape(3, 3))
            supplied = angular_reference(vref, result)
            value = self.native_feedback(qref, supplied, feedforward, normal, measurement, touching)
            # _terrain_feedback caches the reference before its vertical projection.
            # Keep this cache native so later unloaded rolling-reference holds cannot
            # accidentally carry the feedback-only angular-rate intervention.
            if result['override_angular_reference'] and touching and controller._held is not None:
                np.testing.assert_array_equal(controller._held['vref'], supplied)
                controller._held['vref'] = native.copy()
            if argument_digest((qref, vref, feedforward, normal, measurement, touching)) != before:
                raise AssertionError('Native feedback arguments mutated by rate-only hook')
            native_feedback_vref = native.copy()
            native_feedback_vref[2] = -float(normal[:2]@native[:2])/max(normal[2], .2)
            actual_feedback = np.asarray(value[1]['reference_qvel']).copy()
            unaffected = np.r_[0:3, 6:len(native)]
            np.testing.assert_array_equal(actual_feedback[unaffected], native_feedback_vref[unaffected])
            expected_rate = result['rate_body_rad_s'] if result['override_angular_reference'] else native[3:6]
            np.testing.assert_array_equal(actual_feedback[3:6], expected_rate)
            self.current = dict(**result, native_reference_quat=quat,
                native_reference_qvel=native, native_feedback_reference_qvel=native_feedback_vref,
                feedback_reference_qvel=actual_feedback, arguments_unchanged=True,
                held_native_reference_qvel=(np.asarray(controller._held['vref']).copy() if controller._held is not None else native.copy()))
            return value
        controller._terrain_feedback = feedback

    def command(self, controller, xy, velocity, acceleration):
        if self.controller is None: self.initialize(controller)
        if controller is not self.controller: raise AssertionError('One controller per arm required')
        data = controller.plant.data
        self.observed.append(dict(time_s=float(data.time), qpos=data.qpos.copy(), qvel=data.qvel.copy(),
            xy=np.asarray(xy).copy(), velocity=np.asarray(velocity).copy(), acceleration=np.asarray(acceleration).copy()))
        self.current = None
        before_calls = self.feedback_calls
        applied, info = self.native_command(controller, xy, velocity, acceleration)
        self.command_calls += 1
        if self.feedback_calls != before_calls+1 or self.current is None:
            raise AssertionError('Exactly one terrain feedback evaluation per native command required')
        current = copy.deepcopy(self.current)
        if np.asarray(info['reference_quat']).tobytes() != current['native_reference_quat'].tobytes():
            raise AssertionError('Rate-only hook changed native target quaternion')
        np.testing.assert_array_equal(info['reference_qvel'], current['native_reference_qvel'])
        np.testing.assert_array_equal(info['feedback_reference_qvel'], current['feedback_reference_qvel'])
        if np.any(info['heading_command']): raise AssertionError('Heading helper unexpectedly enabled')
        current.update(changed_reference_quat=np.asarray(info['reference_quat']).copy(),
            estimated_normal=np.asarray(info['estimate']['normal']).copy(), raw_qpos=data.qpos.copy(),
            raw_qvel=data.qvel.copy(), applied=np.asarray(applied).copy())
        self.rows.append(current)
        return applied, info

    def save(self, out):
        if self.rows:
            names = ('time_s', 'native_reference_quat', 'changed_reference_quat', 'desired_up_world',
                'previous_up_world', 'elapsed_s', 'raw_rate_world_rad_s', 'bounded_rate_world_rad_s',
                'rate_world_rad_s', 'rate_body_rad_s', 'window_weight', 'raw_rate_clipped',
                'desired_rate_world_rad_s', 'previous_rate_world_rad_s', 'slew_delta_world_rad_s',
                'rate_slew_rad_s2', 'max_slew_rad_s2', 'origin_radius_rad_s', 'end_stop_radius_rad_s',
                'projection_limited', 'projection_branch', 'state_up_spin_rad_s', 'logical_tick',
                'override_angular_reference', 'actual_body_rotation', 'native_reference_qvel',
                'native_feedback_reference_qvel', 'feedback_reference_qvel', 'held_native_reference_qvel',
                'estimated_normal', 'raw_qpos', 'raw_qvel', 'applied', 'arguments_unchanged')
            np.savez_compressed(out/'policy.npz', **{name: np.asarray([row[name] for row in self.rows]) for name in names})
        if self.observed:
            np.savez_compressed(out/'observed_states.npz', **{name: np.asarray([row[name] for row in self.observed])
                for name in ('time_s', 'qpos', 'qvel', 'xy', 'velocity', 'acceleration')})
        save(out/'instrumentation_receipt.json', dict(iteration='I-88', arm=self.arm,
            completed_commands=len(self.rows), observed_states=len(self.observed), command_calls=self.command_calls,
            feedback_hook_calls=self.feedback_calls, native_target_quaternion_unchanged=True,
            native_arguments_byte_guard=True, held_rolling_reference_kept_native=True,
            no_second_reference_feedback_observer_preview_evaluation=True,
            derivative='Backward desired-up geodesic weighted as I87, then analytic projection onto sampled-world-slew and finite-horizon magnitude balls. Carried actual yaw not differentiated. Final world state may have a component about current desired-up; report it rather than claiming zero spin.',
            sampled_slew_limit_deg_s2=SETTINGS['max_slew_deg_s2'],
            bound_scope='Nominal5ms final world-reference finite difference, not continuous-time or actual robot angular acceleration.',
            native_reference_rule='Original angle formula at THIS arm current state, never same-clock N target.',
            inner_metadata='Inherited I82 B060 identifies harness/capacity; outer I88 defines rate-only intervention.'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--registration', type=Path, required=True)
    parser.add_argument('--arm', choices=SETTINGS['arms'], required=True)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--native-baseline', type=Path)
    parser.add_argument('--preflight-only', action='store_true')
    parser.add_argument('--run', action='store_true')
    args = parser.parse_args(); protocol = preflight(args.registration, args.arm)
    if args.preflight_only:
        print(json.dumps(dict(iteration='I-88', passed=True, arm=args.arm, physics_run=False)), flush=True); return
    if not args.run or args.output is None: raise SystemExit('Explicit --run and NEW --output required')
    if args.arm == 'S':
        if args.native_baseline is None: raise ValueError('R requires freshly completed native N')
        baseline = json.loads((args.native_baseline/'outcome.json').read_text())
        if not baseline.get('baseline_all79_exact') or not baseline.get('physical_horizon_reached'):
            raise ValueError('Fresh full native N with all79 parity required before R')
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=False)
    save(out/'registered_before_physics.json', dict(iteration='I-88', arm=args.arm,
        utc=datetime.now(timezone.utc).isoformat(), registration_sha256=sha(args.registration),
        source_sha256=protocol['source_sha256'], input_sha256=protocol['input_sha256'], runner_settings=SETTINGS,
        authority='Outer I88 defines N/S. Original angle, holding/routing/observer/gains retained; angular feedback-reference only.'))
    for name in protocol['source_sha256']:
        target = out/'source'/name; target.parent.mkdir(parents=True, exist_ok=True); shutil.copyfile(ROOT/name, target)
    capture = RateCapture(args.arm, OffroadController.command)
    returned, failure = False, None
    try:
        old = module(ROOT/SETTINGS['old_runner'], '_i88_unchanged_i82_runner')
        argv = [str(ROOT/SETTINGS['old_runner']), '--protocol', str(ROOT/SETTINGS['old_protocol']),
            '--arm', 'B060', '--output', str(out/'native'), '--native-baseline', str(ROOT/SETTINGS['old_native030']), '--run']
        def hooked(controller, xy, velocity, acceleration): return capture.command(controller, xy, velocity, acceleration)
        with patch.object(sys, 'argv', argv), patch.object(OffroadController, 'command', hooked): old.main()
        returned = True
    except BaseException as error:
        failure = dict(type=type(error).__name__, traceback=traceback.format_exc(), classification='NATIVE_RUNNER_EXCEPTION')
        save(out/'failure.json', failure)
    finally: capture.save(out)
    result = dict(iteration='I-88', arm=args.arm, runner_recording_completed=returned,
        physical_horizon_reached=False, baseline_all79_exact=False,
        physical_failure=None if failure is None else failure['classification'],
        actual_observed_end_s=None if not capture.observed else capture.observed[-1]['time_s'],
        inherited_native_output=str(out/'native'), precision_exists=(out/PRECISION_CHILD).is_file())
    validation_failure = None
    if returned:
        try:
            inner = json.loads((out/'native/outcome.json').read_text())
            result.update(physical_horizon_reached=inner['physical_horizon_reached'], physical_failure=inner['physical_failure'])
            if args.arm == 'N':
                parity = exact_comparison(ROOT/SETTINGS['old_native060']/'child/campaign/runs/eight_m100_N/precision.npz', out/PRECISION_CHILD)
                save(out/'native_parity.json', parity); result['baseline_all79_exact'] = True
            else:
                save(out/'native_prefix.json', prefix_comparison(args.native_baseline/PRECISION_CHILD, out/PRECISION_CHILD))
            receipt = json.loads((out/'native/capacity_receipt.json').read_text())
            counts = receipt['native_command_preview_counts']
            if counts != dict(commands=len(capture.rows), previews=len(capture.rows)):
                raise AssertionError('Exactly one native preview per command required')
            if receipt['cap_m_s'] != .6 or not receipt['config_and_design_unchanged']:
                raise AssertionError('Fixed capacity/design identity changed')
            with np.load(out/PRECISION_CHILD, allow_pickle=False) as precision:
                np.testing.assert_array_equal(precision['time_s'], np.asarray([row['time_s'] for row in capture.rows]))
                if not np.all(precision['native_observer_update_count'] == 1):
                    raise AssertionError('Exactly one observer update per native command required')
        except BaseException as error:
            validation_failure = dict(type=type(error).__name__, traceback=traceback.format_exc(), classification='POST_RUN_INTEGRITY_FAILURE')
            save(out/'validation_failure.json', validation_failure)
    result['post_run_integrity_passed'] = returned and validation_failure is None
    save(out/'outcome.json', result)
    preflight(args.registration, args.arm)
    save(out/'artifact_manifest.json', dict(iteration='I-88', arm=args.arm,
        files={str(p.relative_to(out)): dict(bytes=p.stat().st_size, sha256=sha(p))
               for p in sorted(out.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}))
    print(json.dumps(safe(result)), flush=True)
    if failure is not None or validation_failure is not None: raise SystemExit(2)


if __name__ == '__main__': main()
