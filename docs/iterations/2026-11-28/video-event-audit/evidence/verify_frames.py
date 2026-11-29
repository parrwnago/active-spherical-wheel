"""Independent I-92 frame/command audit; saved I-91 arrays only, no simulator."""
from pathlib import Path
from datetime import datetime, timezone
import hashlib
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
BASE = ROOT / 'results/baseline_trajectory_suite_20261128'
FAMILIES = ['shell_A', 'shell_B', 'belt_A', 'belt_B']
COMPONENTS = ['exact_equilibrium_command', 'exact_rolling_feedforward',
              'exact_support_command', 'exact_lqr_command',
              'exact_transition_command_delta', 'exact_heading_command',
              'exact_fade_command_delta', 'exact_clipping_command_delta']
SELECTION = {f'{route}_{phase}_N': ([35.4, 103.9] if route == 'eight' else [20.8, 22.4])
             for route in ['straight', 'eight'] for phase in ['m100', 'p030', 'p090']}


def binding(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1048576), b''):
            h.update(block)
    return {'bytes': path.stat().st_size, 'sha256': h.hexdigest()}


def write(path, value):
    with path.open('x') as f:
        json.dump(value, f, indent=2, allow_nan=False)
        f.write('\n')


def main():
    out = HERE / 'verification_stage01'
    out.mkdir(exist_ok=False)
    sealpath = BASE / 'campaign/outputs_sealed.json'
    seal = json.loads(sealpath.read_text())
    inputs = {str(sealpath.relative_to(ROOT)): binding(sealpath)}
    paths = {}
    for case in SELECTION:
        path = BASE / 'campaign/runs' / case / 'child/campaign/runs' / case / 'precision.npz'
        digest = binding(path)
        assert digest == seal['files'][str(path.relative_to(BASE))]
        paths[case] = path
        inputs[str(path.relative_to(ROOT))] = digest
    write(out / 'registered_before_arrays.json', {
        'iteration': 'I-92', 'utc': datetime.now(timezone.utc).isoformat(),
        'source': {str(Path(__file__).relative_to(ROOT)): binding(Path(__file__))},
        'inputs': inputs, 'selection': SELECTION,
        'purpose': 'Independent frame facts and exact command timing/ledger identities, no outcome gate or new physics.',
        'descriptive_contact_threshold_N': .1,
        'limits': 'Last-solve pressure at 5 ms sampling, not continuous interval force. No causal force partition.'})
    report = {'iteration': 'I-92', 'families': FAMILIES, 'cases': {}}
    for case, path in paths.items():
        with np.load(path, allow_pickle=False) as z:
            keys = ['time_s', 'exact_qpos', 'exact_qvel', 'exact_previous_applied',
                    'exact_applied', 'exact_requested', 'exact_input_bounds',
                    'exact_reference_velocity_m_s', 'exact_reference_xy',
                    'truth_patch_loads_N', 'exact_estimated_support_loads_N',
                    'truth_equivalent_point_m', 'exact_estimated_contact_point_m'] + COMPONENTS
            p = {key: z[key] for key in keys}
        t = p['time_s']
        prev = float(np.max(np.abs(p['exact_previous_applied'][1:] - p['exact_applied'][:-1])))
        ledger = float(np.max(np.abs(sum(p[key] for key in COMPONENTS) - p['exact_applied'])))
        clipped = np.clip(p['exact_requested'], -p['exact_input_bounds'], p['exact_input_bounds'])
        clip = float(np.max(np.abs(clipped - p['exact_applied'])))
        assert prev == 0 and ledger < 1e-12 and clip < 1e-12
        rows = []
        for target in SELECTION[case]:
            j = int(np.argmin(abs(t - target)))
            assert abs(t[j] - target) < 1e-8
            loads = p['truth_patch_loads_N'][j]
            est = p['exact_estimated_support_loads_N'][j]
            rows.append({
                'time_s': float(t[j]),
                'actual_loaded_families_over_0p1N': [name for name, load in zip(FAMILIES, loads) if load > .1],
                'truth_loads_N': loads.tolist(), 'estimated_loads_N': est.tolist(),
                'inferred_dominant': FAMILIES[int(np.argmax(est))],
                'xy_speed_m_s': float(np.linalg.norm(p['exact_qvel'][j, :2])),
                'desired_xy_speed_m_s': float(np.linalg.norm(p['exact_reference_velocity_m_s'][j])),
                'timed_error_mm': float(1000 * np.linalg.norm(p['exact_qpos'][j, :2] - p['exact_reference_xy'][j])),
                'preceding_applied': p['exact_previous_applied'][j].tolist(),
                'new_after_state_applied': p['exact_applied'][j].tolist(),
                'equivalent_point_error_mm': float(1000 * np.linalg.norm(p['truth_equivalent_point_m'][j] - p['exact_estimated_contact_point_m'][j]))})
        report['cases'][case] = {'previous_command_max_abs_error': prev,
                                'full_command_ledger_max_abs_error': ledger,
                                'clipping_formula_max_abs_error': clip,
                                'frames': rows}
    write(out / 'report.json', report)
    write(out / 'artifact_manifest.json', {'files': {p.name: binding(p) for p in sorted(out.iterdir()) if p.is_file()}})
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
