"""I87 feedback-only intervention algebra at each arm's own recorded state.

This diagnostic never calls a controller, preview, observer or simulator. The
zero-angular-reference counterfactual holds actual R state, angle, K, support
and rolling/equilibrium terms fixed, and stops BEFORE synchronization/fade/clips.
"""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import json
import shutil
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
BASE = Path(__file__).resolve().parents[1]
PRECISION = Path('native/child/campaign/runs/eight_m100_N/precision.npz')
START, END = 105.4, 106.3
LIMIT_RAD_S = float(np.radians(60.))


def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            value.update(block)
    return value.hexdigest()


def binding(path):
    return dict(bytes=Path(path).stat().st_size, sha256=sha(path))


def clean(value):
    if isinstance(value, dict): return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)): return [clean(v) for v in value]
    if isinstance(value, np.ndarray): return clean(value.tolist())
    if isinstance(value, np.generic): return clean(value.item())
    if isinstance(value, Path): return str(value)
    return value


def write(path, value):
    with Path(path).open('x') as stream:
        json.dump(clean(value), stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def load(path):
    with np.load(path, allow_pickle=False) as arrays:
        return {key: arrays[key].copy() for key in arrays.files}


def peaks(times, values):
    values = np.asarray(values)
    if values.ndim == 1: values = values[:, None]
    return [dict(channel=j, time_s=float(times[i]), value=float(values[i, j]))
            for j in range(values.shape[1]) for i in [int(np.argmax(abs(values[:, j])))]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--campaign', type=Path, default=BASE/'campaign/runs')
    parser.add_argument('--seal', type=Path, default=BASE/'campaign/outputs_sealed.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=False)
    files = [Path(__file__).resolve(), BASE/'runner/run_case.py', BASE/'runner/rate_policy.py',
             BASE/'runner/settings.json', ROOT/'src/spherical_wheel/sim.py', ROOT/'src/spherical_wheel/offroad_control.py',
             args.seal.resolve()]
    for arm in ('N', 'R'):
        files.extend([args.campaign.resolve()/arm/PRECISION, args.campaign.resolve()/arm/'policy.npz'])
    bindings = {str(p.relative_to(ROOT)): binding(p) for p in files}
    write(out/'registered_before_arrays.json', dict(iteration='I-87 supplemental intervention audit',
        utc=datetime.now(timezone.utc).isoformat(), source_and_input_bindings=bindings,
        active_window_s=[START, END], raw_rate_cap_rad_s=LIMIT_RAD_S,
        planned_algebra='e_zero = actual_e + omega_used in columns12:15. delta_LQR=K[:,12:15]@omega_used. Same actual state/native target/holding/K, PRE-sync only.',
        limits='No physical or post-sync counterfactual. R-minus-N at common clocks is different closed-loop histories, never called same-state.',
        hold_timing='Only intervals whose command is held and starts within[105.4,106.3) enter window clipping durations.',
        no_new_physics=True, no_new_test_count=True))
    shutil.copy2(Path(__file__), out/'intervention_audit.py')
    seal = json.loads(args.seal.read_text())
    for arm in ('N', 'R'):
        for name in (PRECISION, Path('policy.npz')):
            path = args.campaign.resolve()/arm/name
            expected = seal['files'][str(path.relative_to(BASE))]
            assert binding(path) == expected, path
    reports, saved = {}, {}
    for arm in ('N', 'R'):
        p = load(args.campaign/arm/PRECISION)
        s = load(args.campaign/arm/'policy.npz')
        times = p['time_s']; used = s['rate_body_rad_s']; actual_ref = p['exact_feedback_reference_qvel']
        np.testing.assert_array_equal(times, s['time_s'])
        np.testing.assert_array_equal(actual_ref, s['feedback_reference_qvel'])
        np.testing.assert_array_equal(actual_ref[:, 3:6], used)
        np.testing.assert_array_equal(s['held_native_reference_qvel'], s['native_reference_qvel'])
        np.testing.assert_array_equal(p['exact_reference_qvel'], s['native_reference_qvel'])
        np.testing.assert_array_equal(s['changed_reference_quat'], s['native_reference_quat'])
        np.testing.assert_array_equal(p['exact_reference_quat'], s['native_reference_quat'])
        assert np.all(s['arguments_unchanged'])
        outside = (times <= START+1e-9) | (times >= END-1e-9)
        assert not np.any(used[outside])
        assert np.max(np.linalg.norm(s['bounded_rate_world_rad_s'], axis=1)) <= LIMIT_RAD_S+1e-12
        assert np.max(np.linalg.norm(used, axis=1)) <= LIMIT_RAD_S+1e-12
        gain, error = p['exact_feedback_gain'], p['exact_error']
        actual_lqr = -np.einsum('nij,nj->ni', gain, error)
        np.testing.assert_allclose(actual_lqr, p['exact_lqr_command'], rtol=0, atol=1e-12)
        zero_error = error.copy(); zero_error[:, 12:15] += used
        zero_lqr = -np.einsum('nij,nj->ni', gain, zero_error)
        delta = np.einsum('nij,nj->ni', gain[:, :, 12:15], used)
        np.testing.assert_allclose(actual_lqr-zero_lqr, delta, rtol=0, atol=1e-12)
        actual_presync = p['exact_equilibrium_command']+p['exact_rolling_feedforward']+p['exact_support_command']+actual_lqr
        zero_presync = p['exact_equilibrium_command']+p['exact_rolling_feedforward']+p['exact_support_command']+zero_lqr
        ledger = actual_presync+p['exact_transition_command_delta']+p['exact_heading_command']+p['exact_fade_command_delta']
        np.testing.assert_allclose(ledger, p['exact_requested'], rtol=0, atol=1e-12)
        np.testing.assert_array_equal(np.clip(p['exact_requested'], -p['exact_input_bounds'], p['exact_input_bounds']), p['exact_applied'])
        assert np.max(abs(actual_presync-zero_presync-delta)) < 1e-12
        duration = np.r_[np.diff(times), 0.]
        held = p['command_held_after_row'].astype(bool) & (times >= START-1e-9) & (times < END-1e-9)
        clip = abs(p['exact_requested']) > p['exact_input_bounds']+1e-12
        applied_at_cap = abs(p['exact_applied']) >= p['exact_input_bounds']-1e-12
        active = (times > START+1e-9) & (times < END-1e-9)
        norms = np.linalg.norm(used, axis=1)
        axisup_dot = np.einsum('ij,ij->i', s['rate_world_rad_s'], s['desired_up_world'])
        report = dict(recorded_rows=len(times), direct_reference_isolation_passed=True,
            actual_feedback_rate_matches_sidecar=True, target_angle_rule_unchanged=True,
            held_native_rolling_reference_exact=True, direct_rates_zero_outside_window=True,
            no_spin_about_desired_up_max_abs_dot=float(np.max(abs(axisup_dot))),
            raw_rate_cap_activations_full=int(np.sum(s['raw_rate_clipped'])),
            raw_rate_cap_activations_active=int(np.sum(s['raw_rate_clipped'][active])),
            used_rate_max_rad_s=float(np.max(norms)), used_rate_max_deg_s=float(np.degrees(np.max(norms))),
            used_rate_peak_time_s=float(times[np.argmax(norms)]),
            window_held_command_rows=int(np.sum(held)), window_held_duration_s=float(duration[held].sum()),
            window_requested_clipping_rows_by_channel=np.sum(clip[held], axis=0),
            window_requested_clipping_duration_s_by_channel=np.sum(duration[held, None]*clip[held], axis=0),
            window_any_requested_clipping_duration_s=float(duration[held & clip.any(axis=1)].sum()),
            window_applied_at_cap_rows_by_channel=np.sum(applied_at_cap[held], axis=0),
            max_pre_sync_rate_only_delta_by_channel=peaks(times, delta),
            max_pre_sync_rate_only_delta_normalized_by_cap=peaks(times, delta/p['exact_input_bounds']),
            algebraic_delta_max_residual=float(np.max(abs(actual_lqr-zero_lqr-delta))),
            actual_pre_sync_ledger_max_residual=float(np.max(abs(ledger-p['exact_requested']))),
            pre_sync_counterfactual='Same arm actual state, actual K and native angle/holding/feedforward; angularreferencezero ONLY.',
            no_post_sync_counterfactual=True,
            interpretation='This audit identifies algebraic command contribution, not physical causal motion effects. The actual changed pre-sync command is naturally fed through unchanged synchronization/fade/clipping algorithms.')
        if arm == 'N':
            assert not np.any(used) and not np.any(delta)
        reports[arm] = report
        for name, value in dict(time_s=times, actual_lqr=actual_lqr, same_state_zero_rate_lqr=zero_lqr,
            rate_only_pre_sync_delta=delta, actual_pre_sync_command=actual_presync,
            same_state_zero_rate_pre_sync_command=zero_presync, held_window=held).items():
            saved[arm+'__'+name] = value
    write(out/'report.json', dict(iteration='I-87 supplemental intervention audit', reports=reports,
        same_state_scope='Counterfactualzeroangularreference computed at each actual arm state BEFORE sync/fade/clips.',
        causal_limits='No controller/preview/observer/model step; no post-sync counterfactual and no same-clockRminusN causal interpretation.',
        passed=True, no_new_test_count=True))
    np.savez_compressed(out/'signals.npz', **saved)
    for name, expected in bindings.items(): assert binding(ROOT/name) == expected, name
    write(out/'artifact_manifest.json', dict(files={p.name: binding(p) for p in out.iterdir() if p.is_file()}))
    print(json.dumps(clean(dict(passed=True, output=str(out), reports=reports)), indent=2))


if __name__ == '__main__': main()
