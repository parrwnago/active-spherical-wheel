"""I89 short matched-prefix hold of only the static support contribution.

Native N and holding probe H retain the I76 .30 design and I82 .60 operating
cap. H caches the actual nonzero support vector at105.535 and holds it until
105.635; other controller inputs remain live. Physical holds105.0–106.3 are
captured1ms. Both runs end106.5, not the full133s route.
"""
from contextlib import ExitStack
import copy
import struct
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch
import argparse
import hashlib
import importlib.util
import json
import shutil
import sys
import traceback

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
OLD = ROOT/'results/tangent_heading_routes_20261127'
I82 = ROOT/'results/current_belt_capacity_20261128'
I81_RUNNER = ROOT/'results/slope_response_trace_20261128/runner/run_trace.py'
I82_RUNNER = I82/'runner/run_case.py'
HELPER = ROOT/'results/causal_replay_20261126/substep_trace.py'
ORIGINAL_PROTOCOL_SHA = '53106cdb758d76436e04b747c9483c4081abcc7ec1f2a163ace90b58b82085c2'
BASELINE = I82/'campaign/runs/B060/child/campaign/runs/eight_m100_N/precision.npz'
BASELINE_SEAL = I82/'campaign/outputs_sealed.json'
I86_TRACE = ROOT/'results/baseline_recovery_trace_20261128/campaign/native106p5_stage01/substeps.npz'
PRECISION_CHILD = Path('child/campaign/runs/eight_m100_N/precision.npz')
SUPPORT_PATCHES = ('shell_A', 'shell_B', 'belt_A', 'belt_B')
SETTINGS = dict(arms=['N', 'H'], case_id='eight_m100_N', physical_stop_s=106.5,
    nominal_route_stop_s=133., operating_belt_cap_m_s=.6, design_belt_cap_m_s=.3,
    capture_window_s=[105., 106.3], analysis_window_s=[105.4, 106.1],
    initial_probe_window_s=[105.520, 105.530], hold_window_s=[105.535, 105.635], physics_dt_s=.001,
    control_dt_s=.005, expected_substeps=1300, expected_holds=260,
    expected_preview_rows=261, expected_precision_rows=21301,
    preview_horizon_s=.12)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    sys.modules[name] = result
    spec.loader.exec_module(result)
    return result


legacy = module(I81_RUNNER, '_i89_immutable_i81_capture')
capacity = module(I82_RUNNER, '_i89_immutable_i82_capacity')
write = legacy.write


def in_capture_window(time_s):
    lo, hi = SETTINGS['capture_window_s']
    return lo-1e-9 <= float(time_s) <= hi+1e-9


def validate_settings(protocol):
    if protocol.get('iteration') != 'I-89' or protocol.get('runner_settings') != SETTINGS:
        raise ValueError('I89 runner settings differ from the registered unchanged-baseline diagnostic')


def preflight(protocol_path):
    protocol = json.loads(Path(protocol_path).read_text())
    validate_settings(protocol)
    for group in ('source_sha256', 'input_sha256'):
        for name, expected in protocol[group].items():
            if sha(ROOT/name) != expected:
                raise ValueError('I89 registered source/input changed: '+name)
    original_path = OLD/'protocol/protocol.json'
    if sha(original_path) != ORIGINAL_PROTOCOL_SHA:
        raise ValueError('Original I76 protocol changed')
    original = json.loads(original_path.read_text())
    for group in ('source_sha256', 'input_sha256'):
        for name, expected in original[group].items():
            if sha(ROOT/name) != expected:
                raise ValueError('Original native source/input changed: '+name)
    for path in (Path(__file__).resolve(), I81_RUNNER, I82_RUNNER,
                 HELPER, OLD/'campaign_tools/run_case.py'):
        if protocol['source_sha256'].get(str(path.relative_to(ROOT))) != sha(path):
            raise ValueError('Canonical runner dependency missing from I89 bindings: '+str(path))
    seal = json.loads(BASELINE_SEAL.read_text())
    bound = seal['files'][str(BASELINE.relative_to(I82))]
    if sha(BASELINE) != bound['sha256'] or BASELINE.stat().st_size != bound['bytes']:
        raise ValueError('Saved B060 baseline differs from its closed I82 seal')
    return protocol, original


def verify_prefix(old_path, new_path):
    checks = []
    with np.load(old_path, allow_pickle=False) as old, np.load(new_path, allow_pickle=False) as new:
        if set(old.files) != set(new.files) or len(old.files) != 79:
            raise AssertionError('All79 original precision fields are required')
        n = len(new['time_s'])
        if n != SETTINGS['expected_precision_rows'] or abs(float(new['time_s'][-1])-SETTINGS['physical_stop_s']) > 1e-8:
            raise AssertionError('Wrong diagnostic prefix length')
        for key in old.files:
            expected = old[key][:n].copy()
            if key == 'command_held_after_row':
                expected[-1] = False
            actual = new[key]
            checks.append(dict(field=key, bit_exact=(actual.dtype == expected.dtype
                and actual.shape == expected.shape and actual.tobytes() == expected.tobytes()),
                shortened_terminal_mask_exception=(key == 'command_held_after_row')))
    return dict(iteration='I-89', passed=all(x['bit_exact'] for x in checks),
        prefix_rows=n, actual_end_s=SETTINGS['physical_stop_s'], fields=checks,
        scope='All79 original I82B060 precision fields through106.5s, final unheld mask explicitly shortened. No full133s replay/completion claim.')


def differing_rows(left, right):
    left, right = np.asarray(left), np.asarray(right)
    if left.shape != right.shape or left.dtype != right.dtype:
        raise ValueError('Equal dtype/shape required for byte comparison')
    return np.any(np.ascontiguousarray(left).view(np.uint8).reshape(len(left), -1) !=
                  np.ascontiguousarray(right).view(np.uint8).reshape(len(right), -1), axis=1)


def verify_matched_prefix(native, probe):
    with np.load(native, allow_pickle=False) as n, np.load(probe, allow_pickle=False) as h:
        if set(n.files) != set(h.files) or len(n.files) != 79:
            raise AssertionError('All79 original fields required in both arms')
        time = h['time_s']; before = time <= SETTINGS['hold_window_s'][0]+1e-9
        if len(time) != SETTINGS['expected_precision_rows']:
            raise AssertionError('Probe did not reach the registered prefix endpoint')
        for name in n.files:
            if differing_rows(n[name][before], h[name][before]).any():
                raise AssertionError('Initial/entry prefix changed: '+name)
        changed = np.flatnonzero(differing_rows(n['exact_applied'], h['exact_applied']))
        first = None if not len(changed) else int(changed[0])
        through = len(time) if first is None else first+1
        for name in ('time_s', 'exact_qpos', 'exact_qvel', 'exact_observer_wrench',
                     'exact_observer_generalized', 'exact_observer_interval_mean',
                     'exact_previous_applied', 'truth_time_s', 'truth_patch_loads_N',
                     'truth_patch_points_m', 'truth_patch_contact_counts', 'truth_equivalent_point_m'):
            if differing_rows(n[name][:through], h[name][:through]).any():
                raise AssertionError('Measurement history changed before first altered input: '+name)
    return dict(iteration='I-89', all79_prefix_through_entry_exact=True,
        prefix_rows=int(before.sum()), state_observer_through_first_applied_change_exact=True,
        first_applied_difference_index=first,
        first_applied_difference_time_s=None if first is None else float(time[first]),
        anchor_command_exact=True, initial_unload_reload_preserved=True)


def trace_parity(native_path, produced_path):
    """All raw state/contact/held-input arrays; metadata records different callers."""
    fields = []
    with np.load(native_path, allow_pickle=False) as old, np.load(produced_path, allow_pickle=False) as new:
        if set(old.files) != set(new.files): raise AssertionError('Raw trace schemas differ')
        for key in old.files:
            if key == 'metadata_json': continue
            a, b = old[key], new[key]
            exact = a.shape == b.shape and a.dtype == b.dtype and a.tobytes() == b.tobytes()
            fields.append(dict(field=key, bit_exact=exact))
    return dict(iteration='I-89', passed=all(x['bit_exact'] for x in fields), fields=fields,
        scope='Every raw I86 substep array bitexact; caller metadata_json explicitly excluded.')


def argument_digest(values):
    h = hashlib.sha256()
    def add(value):
        if isinstance(value, np.ndarray):
            h.update(str((value.dtype.str, value.shape)).encode()); h.update(value.tobytes())
        elif isinstance(value, dict):
            for key in sorted(value): h.update(str(key).encode()); add(value[key])
        elif isinstance(value, (tuple, list)):
            for item in value: add(item)
        elif isinstance(value, (float, np.floating)): h.update(struct.pack('!d', float(value)))
        elif value is None or isinstance(value, (str, bool, int, np.integer, np.bool_)):
            h.update(repr(value).encode())
        else: raise TypeError('Unexpected feedback argument '+type(value).__name__)
    add(values)
    return h.hexdigest()


class HoldingVector:
    """Read each native vector once, cache exactly at entry, hold20 commands."""
    def __init__(self, enabled, start_s=105.535, end_s=105.635, dt_s=.005):
        self.enabled = bool(enabled); self.dt_s = float(dt_s)
        self.start_tick = self.tick(start_s); self.end_tick = self.tick(end_s)
        if self.end_tick-self.start_tick != 20: raise ValueError('Exactly100ms/20commands required')
        self._anchor = self._last = self._result = None

    def tick(self, time_s):
        if not np.isfinite(time_s): raise ValueError('Finite native5ms clock required')
        tick = int(round(float(time_s)/self.dt_s))
        if abs(tick*self.dt_s-time_s) > 1e-8:
            raise ValueError('Finite native5ms clock required')
        return tick

    def update(self, time_s, native):
        native = np.asarray(native, float)
        if native.shape != (5,) or not np.isfinite(native).all():
            raise ValueError('Finite native holding vector5 required')
        tick = self.tick(time_s)
        if self._last is not None and tick <= self._last:
            raise ValueError('One support evaluation per increasing native command clock required')
        captured = tick == self.start_tick
        if tick >= self.start_tick and self._anchor is None:
            if not captured: raise ValueError('Hold entry was skipped')
            if np.linalg.norm(native) <= 1e-9: raise ValueError('Registered support hold requires a nonzero anchor')
            self._anchor = native.copy()
        window = self.start_tick <= tick < self.end_tick
        active = bool(self.enabled and window)
        used = self._anchor.copy() if active else native.copy()
        result = dict(time_s=float(time_s), logical_tick=tick, native_support_command=native.copy(),
            used_support_command=used, holding_delta=used-native,
            anchor_support_command=np.zeros(5) if self._anchor is None else self._anchor.copy(),
            in_hold_window=bool(window), hold_active=active, anchor_captured=bool(captured))
        if captured and used.tobytes() != native.tobytes():
            raise AssertionError('First hold command introduced an entry jump')
        self._last, self._result = tick, copy.deepcopy(result)
        return result


class HoldingCapture:
    def __init__(self, arm, native_command, preview_rows, counts):
        if arm not in SETTINGS['arms']: raise ValueError('One N/H arm required')
        self.arm, self.controller = arm, None
        self.policy = HoldingVector(arm == 'H', *SETTINGS['hold_window_s'])
        self.native_command = captured_command(native_command, preview_rows, counts)
        self.rows, self.current = [], None
        self.command_calls = self.support_calls = self.feedback_calls = 0

    def initialize(self, controller):
        self.controller = controller
        if controller.params.support_feedforward != 1.:
            raise AssertionError('Actual support contribution assumes native factor1.0')
        native_support, native_feedback = controller.support_torque, controller._terrain_feedback
        def support(normal, loads):
            self.support_calls += 1
            before = argument_digest((normal, loads))
            callback_normal = np.asarray(normal).copy()
            callback_loads = np.asarray([loads[name] for name in SUPPORT_PATCHES], dtype=float)
            raw = native_support(normal, loads)
            if argument_digest((normal, loads)) != before:
                raise AssertionError('Native support calculation mutated its arguments')
            result = self.policy.update(controller.plant.data.time, raw)
            result.update(support_input_normal=callback_normal, support_input_loads_N=callback_loads,
                support_input_arguments_sha256=before)
            self.current = result
            return result['used_support_command'].copy() if result['hold_active'] else raw
        def feedback(qref, vref, feedforward, normal, measurement, touching):
            self.feedback_calls += 1
            before = argument_digest((qref, vref, feedforward, normal, measurement, touching))
            native_vref = np.asarray(vref).copy(); native_quat = np.asarray(qref[3:7]).copy()
            value = native_feedback(qref, vref, feedforward, normal, measurement, touching)
            if self.current is None: raise AssertionError('Native terrain feedback did not evaluate holding torque')
            np.testing.assert_array_equal(value[1]['support_torque'], self.current['used_support_command'])
            if argument_digest((qref, vref, feedforward, normal, measurement, touching)) != before:
                raise AssertionError('Holding hook altered native feedback inputs')
            expected = native_vref.copy()
            expected[2] = -float(normal[:2]@native_vref[:2])/max(normal[2], .2)
            np.testing.assert_array_equal(value[1]['reference_qvel'], expected)
            self.current.update(native_reference_quat=native_quat, native_reference_qvel=native_vref,
                feedback_reference_qvel=np.asarray(value[1]['reference_qvel']).copy(),
                arguments_unchanged=True)
            return value
        controller.support_torque = support
        controller._terrain_feedback = feedback

    def command(self, controller, xy, velocity, acceleration):
        if self.controller is None: self.initialize(controller)
        if self.controller is not controller: raise AssertionError('Only one native live controller per arm')
        before = (self.support_calls, self.feedback_calls)
        self.current = None
        applied, info = self.native_command(controller, xy, velocity, acceleration)
        if (self.support_calls, self.feedback_calls) != (before[0]+1, before[1]+1):
            raise AssertionError('Exactly one live support and terrain-feedback call per command required')
        if self.current is None: raise AssertionError('Missing holding hook record')
        self.command_calls += 1
        row = copy.deepcopy(self.current); data = controller.plant.data
        np.testing.assert_array_equal(info['support_command'], row['used_support_command'])
        np.testing.assert_array_equal(info['reference_quat'], row['native_reference_quat'])
        np.testing.assert_array_equal(info['reference_qvel'], row['native_reference_qvel'])
        np.testing.assert_array_equal(info['feedback_reference_qvel'], row['feedback_reference_qvel'])
        if np.any(info['feedback_reference_qvel'][3:6]): raise AssertionError('Native zero angular-rate reference changed')
        row.update(raw_qpos=data.qpos.copy(), raw_qvel=data.qvel.copy(), applied=np.asarray(applied).copy(),
            requested=np.asarray(info['requested']).copy(), estimated_normal=np.asarray(info['estimate']['normal']).copy(),
            feedback_gain=np.asarray(info['feedback_gain']).copy(), error=np.asarray(info['error']).copy())
        self.current = copy.deepcopy(row); self.rows.append(row)
        return applied, info

    def parent_guard(self, controller, info, xy, acceleration):
        """Retain legacy gain/raw-angle/XY checks; validate registered support exception.

        The original guard calls support_torque a second time. This result-owned
        guard instead compares its actual contribution with the recorded single
        live evaluation/cache. Independent analysis checks the native formula.
        """
        normal = np.asarray(info['estimate']['normal']); held = controller._held
        gain = np.array(controller.ordinary['design']['K'] if held is None else held['gain'], copy=True)
        gain[0] = controller.ordinary['design']['K'][0]
        if not np.array_equal(info['feedback_gain'], gain): raise AssertionError('Native gain routing changed')
        np.testing.assert_array_equal(info['support_command'], self.current['used_support_command'])
        if not np.array_equal(info['reference_quat'], controller.reference_attitude(normal, acceleration)):
            raise AssertionError('Native raw target angle changed')
        if not np.array_equal(info['reference_qpos'][:2], xy): raise AssertionError('Native timed XY target changed')

    def save(self, out):
        if self.rows:
            np.savez_compressed(out/'holding.npz', **{name: np.asarray([row[name] for row in self.rows])
                for name in self.rows[0]})
        write(out/'holding_receipt.json', dict(iteration='I-89', arm=self.arm,
            rows=len(self.rows), command_calls=self.command_calls, support_calls=self.support_calls,
            feedback_calls=self.feedback_calls, active_command_rows=sum(x['hold_active'] for x in self.rows),
            anchor_capture_rows=sum(x['anchor_captured'] for x in self.rows),
            support_input_patch_order=list(SUPPORT_PATCHES),
            entry_has_no_new_step=True, direct_support_only=True,
            legacy_guard_qualification='Inherited native_feedback_boundary_verified retains gain/angle/XY/input checks; original support re-call is replaced by exact registered held-contribution validation.',
            no_second_live_support_feedback_observer_preview_call=True,
            native_angle_and_reference_arguments_unchanged=True))


def command_descriptor(capture):
    """Return a function descriptor so installed class hooks bind the controller."""
    def command(controller, xy, velocity, acceleration):
        return capture.command(controller, xy, velocity, acceleration)
    return command


def captured_command(native_command, rows, counts):
    """Evaluate native command/observer/preview once; only copy existing state."""
    def command(controller, xy, velocity, acceleration):
        preview, update = controller.synchronizer.preview, controller.observer.update
        calls = dict(preview=0, observer=0)
        def counted_preview(*args, **kwargs):
            calls['preview'] += 1
            return preview(*args, **kwargs)
        def counted_update(*args, **kwargs):
            calls['observer'] += 1
            return update(*args, **kwargs)
        with patch.object(controller.synchronizer, 'preview', counted_preview), \
                patch.object(controller.observer, 'update', counted_update):
            applied, info = native_command(controller, xy, velocity, acceleration)
        if calls != dict(preview=1, observer=1):
            raise AssertionError('Exactly one native observer update and preview per command required')
        counts['commands'] = counts.get('commands', 0)+1
        counts['previews'] = counts.get('previews', 0)+calls['preview']
        counts['observer_updates'] = counts.get('observer_updates', 0)+calls['observer']
        if in_capture_window(controller.plant.data.time):
            before = legacy.capture_guard(controller, applied, info)
            row = legacy.export_preview_row(controller, xy, velocity, acceleration, applied, info)
            if legacy.capture_guard(controller, applied, info) != before:
                raise AssertionError('Read-only capture mutated native state/history/output')
            row['native_preview_call_count'] = calls['preview']
            row['native_observer_update_count'] = calls['observer']
            rows.append(row)
        return applied, info
    return command


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--registration', type=Path, required=True)
    ap.add_argument('--arm', choices=SETTINGS['arms'], required=True)
    ap.add_argument('--output', type=Path)
    ap.add_argument('--native-baseline', type=Path)
    ap.add_argument('--preflight-only', action='store_true')
    ap.add_argument('--run', action='store_true')
    args = ap.parse_args()
    protocol, original = preflight(args.registration.resolve())
    if args.preflight_only:
        print(json.dumps(dict(passed=True, arm=args.arm, physics_run=False, settings=SETTINGS)), flush=True)
        return
    if not args.run or args.output is None:
        raise SystemExit('New physics requires explicit --run and new --output')
    if args.arm == 'H':
        if args.native_baseline is None: raise ValueError('H requires a fresh registered native N')
        native = json.loads((args.native_baseline/'outcome.json').read_text())
        if not native.get('baseline_all79_exact') or not native.get('physical_horizon_reached') or not native.get('post_run_integrity_passed'):
            raise ValueError('Fresh N must finish106.5s with exact baseline parity before H')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    for name in protocol['source_sha256']:
        dest = out/'source'/name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT/name, dest)
    shutil.copy2(args.registration, out/'protocol.json')
    write(out/'registered_before_physics.json', dict(iteration='I-89',
        utc=datetime.now(timezone.utc).isoformat(), settings=SETTINGS,
        arm=args.arm, registration_sha256=sha(args.registration), sources=protocol['source_sha256'], inputs=protocol['input_sha256'],
        intervention='N unchanged. H holds only actual nonzero static support contribution105.535–105.635; entry cachednative, allothernativeinputs live. One observer/preview/command/support evaluation per5ms; splitrun5only105.0–106.3.',
        measurement_boundary='Physical contacts are diagnostic-only; no terrain or solver contact feeds live inferred-contact controller.',
        capture='Raw bridge state before/after1ms solve and last-solve fullcontact rows; new command acts after command-start state.',
        impulse_qualification='Force-times1ms is a sampled integral, not an exact independent solver impulse record.',
        com_qualification='WholeCOM reconstructed offline from rawq/v and saved identical model; no additional live model forwards.',
        required_parity='N all79 B060 prefix21301/terminalunheldflag; N rawsubsteps exactI86 excludingcallermetadata. H all79 through105.535 andstatehistorythroughfirstchangedinput.',
        controller_intervention=args.arm == 'H', no_default_change=True, no_full_route_acceptance=True,
        native_guard_qualification='Result-owned guard retains native gain/angle/XY checks; support check uses registered one-call contribution/cache instead of second live support_torque call.'))
    child = out/'child'
    for folder, names in dict(adapter=['tangent_heading_adapter.py'],
                              runtime=['route.py', 'heading_reference.py'],
                              protocol=['protocol.json']).items():
        (child/folder).mkdir(parents=True)
        for name in names:
            shutil.copy2(OLD/folder/name, child/folder/name)
    parent = module(OLD/'campaign_tools/run_case.py', '_i89_original_native_parent')
    recorder = module(HELPER, '_i89_immutable_substep_helper')
    parent.BOUNDS = capacity.operating_bounds(.6)
    from spherical_wheel.offroad_control import OffroadController
    import spherical_wheel.gazebo.experiments as gx
    true_plant, true_mirror, true_run = gx.GazeboWorkspace.plant, gx.GazeboWorkspace.mirror, gx.run_gazebo
    true_command = OffroadController.command
    state, traces, rows, counts = {'configured': False}, [], [], {}
    success, receipt, failure = False, None, None
    capture = HoldingCapture(args.arm, true_command, rows, counts)
    with ExitStack() as stack:
        def plant(workspace, terrain):
            obj = true_plant(workspace, terrain)
            if 'physical' in state and state['physical'] is not obj:
                raise AssertionError('Unexpected additional physical plant')
            state.update(workspace=workspace, physical=obj)
            if not traces:
                trace = recorder.SubstepTrace(obj, start_s=105., end_s=106.3)
                stack.enter_context(trace.instrument())
                traces.append(trace)
            return obj
        def mirror(workspace):
            obj = true_mirror(workspace)
            if not state['configured']:
                before = parent.design_identity(workspace.design)
                config_sha = capacity.apply_operating_cap(workspace, state['physical'], obj, .6)
                if parent.design_identity(workspace.design) != before:
                    raise AssertionError('Operating cap changed numerical design gains')
                state.update(mirror=obj, config_sha=config_sha, bank_identity=before, configured=True)
                write(out/'capacity_before_controller.json', dict(iteration='I-89',
                    cap_m_s=.6, design_config_belt_cap_m_s=.3, config_sha256=config_sha,
                    bank_numeric_sha256=before, original_designer_bounds=workspace.design.designer.bounds,
                    physical_operating_bounds=state['physical'].bounds, mirror_operating_bounds=obj.bounds,
                    applied_after_design_before_live_controller=True))
            elif obj is not state['mirror']:
                raise AssertionError('Native mirror was replaced')
            capacity.verify_operating_cap(workspace, state['physical'], obj, .6, state['config_sha'])
            return obj
        def run(workspace, terrain, path, params=None, **kwargs):
            kwargs['duration_s'] = SETTINGS['physical_stop_s']
            return true_run(workspace, terrain, path, params, **kwargs)
        try:
            with patch.object(gx.GazeboWorkspace, 'plant', plant), \
                    patch.object(gx.GazeboWorkspace, 'mirror', mirror), \
                    patch.object(gx, 'run_gazebo', run), \
                    patch.object(parent, 'assert_native_feedback', capture.parent_guard), \
                    patch.object(OffroadController, 'command', command_descriptor(capture)):
                parent.run_case(child, SETTINGS['case_id'])
            success = True
        except BaseException:
            failure = dict(traceback=traceback.format_exc(), classification='NATIVE_DIAGNOSTIC_EXCEPTION')
            write(out/'failure.json', failure)
        finally:
            if traces:
                receipt = traces[0].save(out/'substeps.npz')
                write(out/'capture_receipt.json', receipt)
            capture.save(out)
            write(out/'preview_rows.json', dict(schema_version=1, iteration='I-89',
                timing='Copies after native command, before actuation; returnedcommand actsnext. No preview recomputation.',
                nonfinite_values='null', rows=rows))
            write(out/'diagnostic_metadata.json', dict(iteration='I-89', native_run_returned=success,
                settings=SETTINGS, arm=args.arm, full_route_completion_claim=False, controller_intervention=args.arm == 'H',
                command_preview_counts=counts, parity_validation_pending=True,
                inherited_metadata_override='Child I76 route labels are inherited; outerI89 specifies106.5sprefix,.60operatingcap,1mscapture andholding-onlyH.'))
    validation_failure, baseline_exact = None, False
    n = SETTINGS['expected_precision_rows']
    if success:
        try:
            if receipt is None or receipt['substep_rows'] != SETTINGS['expected_substeps'] or receipt['metadata']['completed_holds'] != SETTINGS['expected_holds'] or receipt['metadata']['failed_holds'] != 0:
                raise AssertionError('Wrong physical substep/hold capture')
            if len(rows) != SETTINGS['expected_preview_rows'] or not all(row['capture_state_guard_passed'] for row in rows):
                raise AssertionError('Wrong read-only preview capture count')
            if counts != dict(commands=n, previews=n, observer_updates=n):
                raise AssertionError('Wrong native command/observer/preview count')
            if not capture.command_calls == capture.support_calls == capture.feedback_calls == n:
                raise AssertionError('Wrong live support/feedback evaluation count')
            np.testing.assert_allclose(np.asarray([row['time_s'] for row in rows]), np.arange(21000, 21261)*.005, atol=1e-8, rtol=0)
            if args.arm == 'N':
                parity = verify_prefix(BASELINE, out/PRECISION_CHILD)
                write(out/'parity_receipt.json', parity)
                if not parity['passed']: raise AssertionError('N instrumentation changed B060 evolution')
                baseline_exact = True
                raw_parity = trace_parity(I86_TRACE, out/'substeps.npz')
                write(out/'substep_parity.json', raw_parity)
                if not raw_parity['passed']: raise AssertionError('N raw1ms trace differs from I86')
            else:
                prefix = verify_matched_prefix(args.native_baseline/PRECISION_CHILD, out/PRECISION_CHILD)
                write(out/'native_prefix.json', prefix)
            with np.load(out/'holding.npz', allow_pickle=False) as z:
                if np.count_nonzero(z['anchor_captured']) != 1: raise AssertionError('Anchor was not captured exactly once')
                if np.count_nonzero(z['hold_active']) != (20 if args.arm == 'H' else 0): raise AssertionError('Wrong number of held support commands')
                if np.any(z['holding_delta'][~z['hold_active']]): raise AssertionError('Direct support intervention leaked outside window')
            capacity.verify_operating_cap(state['workspace'], state['physical'], state['mirror'], .6, state['config_sha'])
            if parent.design_identity(state['workspace'].design) != state['bank_identity']:
                raise AssertionError('Numerical bank changed during trace')
        except BaseException:
            validation_failure = dict(traceback=traceback.format_exc(), classification='POST_RUN_INTEGRITY_FAILURE')
            write(out/'validation_failure.json', validation_failure)
    preflight(args.registration.resolve())
    integrity = success and validation_failure is None
    write(out/'outcome.json', dict(iteration='I-89', arm=args.arm, runner_recording_completed=success,
        baseline_all79_exact=baseline_exact, physical_horizon_reached=success,
        post_run_integrity_passed=integrity, actual_observed_end_s=None if not capture.rows else capture.rows[-1]['time_s'],
        diagnostic_horizon_s=SETTINGS['physical_stop_s'], full_route_completion_claim=False,
        precision_rows=len(capture.rows), physical_failure=None if failure is None else failure['classification'],
        controller_intervention=args.arm == 'H', source_and_input_bindings_unchanged=True))
    write(out/'artifact_manifest.json', dict(files={str(p.relative_to(out)):
        dict(bytes=p.stat().st_size, sha256=sha(p)) for p in sorted(out.rglob('*'))
        if p.is_file() and '__pycache__' not in p.parts}))
    print(json.dumps(dict(arm=args.arm, post_run_integrity_passed=integrity, prefix_rows=len(capture.rows),
        substeps=0 if receipt is None else receipt['substep_rows'], command_rows=len(rows), controller_intervention=args.arm == 'H')), flush=True)
    if not integrity: raise SystemExit(2)


if __name__ == '__main__':
    main()
