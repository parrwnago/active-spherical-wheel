"""I-94 primary gap-hold probe reduction; definitions frozen before new physics."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import importlib.util
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
LEGACY = ROOT / 'results/baseline_trajectory_suite_20261128/evaluation/core.py'
BASE = ROOT / 'results/baseline_trajectory_suite_20261128/campaign/runs/eight_p090_N/child/campaign/runs/eight_p090_N/precision.npz'
DEFINITIONS = {
    'iteration': 'I-94', 'status': 'causal probe, not controller acceptance',
    'case': 'eight_p090_N', 'physical_stop_s': 45., 'nominal_route_stop_s': 133.,
    'intervention_window_s': [25., 40.], 'focus_window_s': [27.5, 40.],
    'control_dt_s': .005, 'expected_rows': 9001, 'low_motion_actual_below_m_s': .001,
    'low_motion_desired_above_m_s': .01, 'minimum_reported_low_motion_span_s': .5,
    'angle_scoring': 'Own branch native desired-up, and saved untouched native desired-up at same physical clock. Neither replaces absolute tilt.',
    'primary': 'All qualifying sampled low-motion spans and 5ms sample exposure in [25,40); continuous-grid span is last sample time minus first, not exact continuous physics duration.',
    'secondary': 'Peaks/RMS in fixed windows, state at40 before release and45 after release; no goal-arrival/full-route/rotation-stop claim.',
    'no_outcome_tuning': True, 'no_adoption_gate': True,
}


def binding(path):
    return {'bytes': path.stat().st_size, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def clean(value):
    if isinstance(value, dict): return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)): return [clean(v) for v in value]
    if isinstance(value, np.ndarray): return clean(value.tolist())
    if isinstance(value, np.generic): return clean(value.item())
    if isinstance(value, float) and not np.isfinite(value): return None
    return value


def write(path, value):
    with path.open('x') as f:
        json.dump(clean(value), f, indent=2, sort_keys=True, allow_nan=False)
        f.write('\n')


def load(path):
    with np.load(path, allow_pickle=False) as z: return {k: z[k].copy() for k in z.files}


def gridmask(t, lo, hi, terminal=True):
    return (t >= lo - 1e-8) & ((t <= hi + 1e-8) if terminal else (t < hi - 1e-8))


def spans(t, condition):
    result = []; ids = np.flatnonzero(condition)
    if not len(ids): return result
    starts = np.r_[0, np.flatnonzero(np.diff(ids) != 1) + 1]
    ends = np.r_[starts[1:] - 1, len(ids) - 1]
    for a, b in zip(starts, ends):
        first, last = ids[a], ids[b]
        duration = t[last] - t[first]
        if duration >= DEFINITIONS['minimum_reported_low_motion_span_s'] - 1e-8:
            result.append({'start_s': t[first], 'last_sample_s': t[last],
                           'continuous_grid_span_s': duration, 'sample_count': last - first + 1})
    return result


def angular_error(up, reference):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(up, reference), axis=1), np.sum(up * reference, axis=1)))


def statistics(t, value, mask):
    a = np.asarray(value)[mask]; times = t[mask]
    if not len(a): return None
    j = int(np.argmax(a))
    return dict(maximum=float(a[j]), peak_time_s=float(times[j]), rms=float(np.sqrt(np.mean(a*a))))


def register():
    write(HERE / 'registered_before_physics.json', {
        'utc': datetime.now(timezone.utc).isoformat(), 'definitions': DEFINITIONS,
        'sources': {str(p.relative_to(ROOT)): binding(p) for p in [Path(__file__).resolve(), LEGACY, ROOT / 'results/tangent_heading_routes_20261127/evaluation/metrics.py']},
        'known_original_baseline': {str(BASE.relative_to(ROOT)): binding(BASE)},
        'scope': 'Primary analysis source and descriptive metrics frozen before I94 simulation; new output inputs bound before reduction.'})


def run(args):
    reg = json.loads((HERE / 'registered_before_physics.json').read_text())
    assert reg['definitions'] == DEFINITIONS
    for name, expected in reg['sources'].items(): assert binding(ROOT / name) == expected
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=False)
    write(out / 'registered_before_arrays.json', {
        'utc': datetime.now(timezone.utc).isoformat(), 'definitions': DEFINITIONS,
        'inputs': {str(p.resolve().relative_to(ROOT)): binding(p.resolve()) for p in [args.native, args.candidate, BASE]},
        'source_registration': binding(HERE / 'registered_before_physics.json')})
    spec = importlib.util.spec_from_file_location('i94_primary_i91_metrics', LEGACY)
    core = importlib.util.module_from_spec(spec); spec.loader.exec_module(core)
    original = load(BASE); native = load(args.native); candidate = load(args.candidate)
    n = DEFINITIONS['expected_rows']; parity = {}
    assert set(original) == set(native) == set(candidate) and len(native) == 79
    for key in original:
        expected = original[key][:n].copy()
        if key == 'command_held_after_row': expected[-1] = False
        parity[key] = expected.dtype == native[key].dtype and expected.shape == native[key].shape and expected.tobytes() == native[key].tobytes()
    assert all(parity.values()), [k for k, good in parity.items() if not good]
    t = native['time_s']; assert len(t) == n and np.array_equal(t, candidate['time_s'])
    assert abs(t[-1] - 45.) < 1e-8
    changed = {key: np.flatnonzero(np.any(native[key] != candidate[key], axis=tuple(range(1, native[key].ndim)))) if native[key].ndim > 1 else np.flatnonzero(native[key] != candidate[key]) for key in ['exact_qpos', 'exact_qvel', 'exact_applied', 'exact_estimated_normal', 'exact_reference_quat']}
    first = {key: float(t[rows[0]]) if len(rows) else None for key, rows in changed.items()}
    data = {}; allseries = {}
    saved_up = core.legacy.rotation(native['exact_reference_quat'])[:, :, 2]
    for label, p in [('native', native), ('release_moving_hold', candidate)]:
        s = core.signals(p, 'eight'); up = core.legacy.rotation(p['exact_qpos'][:, 3:7])[:, :, 2]
        s['saved_native_up_error_deg'] = angular_error(up, saved_up)
        # Fixed50ms differences; this is wheel-centre acceleration, not COM force.
        accel = np.full(n, np.nan)
        accel[10:] = np.linalg.norm((p['exact_qvel'][10:, :3] - p['exact_qvel'][:-10, :3]) / .05, axis=1)
        s['acceleration_50ms_3d_m_s2'] = accel
        desired = np.linalg.norm(p['exact_reference_velocity_m_s'], axis=1)
        low = (s['xy_speed_m_s'] < .001) & (desired > .01) & gridmask(t, 25., 40., False)
        windows = {}
        for name, lo, hi in [('intervention', 25., 40.), ('focus', 27.5, 40.), ('after_release', 40., 45.), ('whole_prefix', 0., 45.)]:
            m = gridmask(t, lo, hi)
            windows[name] = {key: statistics(t, s[key], m & np.isfinite(s[key])) for key in ['timed_error_m', 'geometric_error_m', 'xy_speed_m_s', 'timed_velocity_residual_m_s', 'native_up_error_deg', 'saved_native_up_error_deg', 'absolute_tilt_deg', 'total_angular_speed_rad_s', 'acceleration_50ms_3d_m_s2']}
        snapshots = []
        for target in [25., 28., 30., 35.4, 38.4, 40., 45.]:
            j = int(np.argmin(abs(t - target))); assert abs(t[j] - target) < 1e-8
            snapshots.append(dict(time_s=t[j], xy=p['exact_qpos'][j, :2], reference_xy=p['exact_reference_xy'][j],
                                  signals={key: value[j] for key, value in s.items() if np.ndim(value) == 1 and len(value) == n},
                                  truth_loads_N=p['truth_patch_loads_N'][j], inferred_loads_N=p['exact_estimated_support_loads_N'][j],
                                  preceding_input=p['exact_previous_applied'][j], new_input_after_state=p['exact_applied'][j]))
        data[label] = dict(low_motion_spans=spans(t, low), low_motion_sample_exposure_s=float(np.sum(low)*.005),
                           windows=windows, snapshots=snapshots, commands=core.command_metrics(p))
        allseries[label] = s
    write(out / 'report.json', {'iteration': 'I-94', 'definitions': DEFINITIONS, 'native_all79_parity': parity,
                              'first_difference_s': first, 'arms': data,
                              'limitation': 'One45s prefix and one normal-hold rule ablation; no133s route/goal/settling acceptance. Changes in filtered normal affect multiple native consumers. After40s includes release/history effects.'})
    np.savez_compressed(out / 'plot_arrays.npz', **{label+'__'+key: value for label, s in allseries.items() for key, value in s.items() if isinstance(value, np.ndarray) and value.shape[:1] == (n,)})
    fig, axes = plt.subplots(6, 1, figsize=(12, 15), sharex=True)
    for label, p in [('native', native), ('release_moving_hold', candidate)]:
        s = allseries[label]
        for ax, key, scale in [(axes[0], 'xy_speed_m_s', 1000), (axes[1], 'timed_error_m', 1000), (axes[2], 'geometric_error_m', 1000), (axes[3], 'native_up_error_deg', 1), (axes[4], 'absolute_tilt_deg', 1), (axes[5], 'total_angular_speed_rad_s', 180/np.pi)]:
            ax.plot(t, scale*s[key], label=label)
        axes[0].plot(t, 1000*np.linalg.norm(p['exact_reference_velocity_m_s'], axis=1), ls=':', alpha=.5)
    for ax, name in zip(axes, ['XY speed (mm/s)', 'Timed error (mm)', 'Path distance (mm)', 'Own desired-up error (deg)', 'Absolute tilt (deg)', 'Total angular speed (deg/s)']):
        ax.set_ylabel(name); ax.set_xlim(24, 45); ax.axvline(25, color='gray', ls=':'); ax.axvline(40, color='black', ls='--'); ax.grid(alpha=.25); ax.legend(fontsize=8)
    axes[-1].set_xlabel('Physical time (s); intervention ends at40 before release command acts')
    fig.suptitle('I-94: one moving-rim normal-hold causal ablation; same LQR, observer, gains and limits')
    fig.tight_layout(rect=(0, 0, 1, .97)); fig.savefig(out / 'gap_hold_comparison.png', dpi=140); fig.savefig(out / 'gap_hold_comparison.pdf'); plt.close(fig)
    write(out / 'artifact_manifest.json', {'files': {p.name: binding(p) for p in sorted(out.iterdir()) if p.is_file()}})
    print(json.dumps(clean({'output': str(out), 'first_difference_s': first,
                            'low_motion': {label: arm['low_motion_spans'] for label, arm in data.items()}})))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__); ap.add_argument('--register', action='store_true')
    ap.add_argument('--native', type=Path); ap.add_argument('--candidate', type=Path); ap.add_argument('--output', type=Path)
    args = ap.parse_args()
    if args.register: register()
    else:
        assert args.native and args.candidate and args.output
        run(args)
