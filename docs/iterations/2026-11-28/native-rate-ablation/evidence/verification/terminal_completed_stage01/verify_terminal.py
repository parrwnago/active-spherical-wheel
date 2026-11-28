"""Independent descriptive terminal-hold check; no canonical gate changes."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import importlib.util
import json
import shutil
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
BASE = Path(__file__).resolve().parents[1]
MATH = ROOT/'results/recovery_assessment_20261128/verification/independent.py'


def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def save(path, value):
    with Path(path).open('x') as stream:
        json.dump(value, stream, indent=2, sort_keys=True, allow_nan=False); stream.write('\n')


def stats(a):
    return dict(minimum=float(np.min(a)), maximum=float(np.max(a)), maximum_abs=float(np.max(abs(a))),
                rms=float(np.sqrt(np.mean(a*a))), final=float(a[-1]))


def compare(a, b):
    if isinstance(b, dict):
        assert set(a) == set(b), set(a)^set(b)
        return sum(compare(a[k], b[k]) for k in b)
    if isinstance(b, list):
        assert len(a) == len(b)
        return sum(compare(x, y) for x, y in zip(a, b))
    if isinstance(b, (bool, str)) or b is None:
        assert a == b, (a, b); return 0
    assert abs(a-b) <= 1e-9, (a, b)
    return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('runs', 'canonical', 'output'): parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args(); out = args.output.resolve()
    frozen = BASE/'verification/terminal_frozen_before_arrays.json'
    frozen_doc = json.loads(frozen.read_text())
    for name, bound in frozen_doc['files'].items(): assert sha(ROOT/name) == bound['sha256'], name
    paths = [Path(__file__).resolve(), MATH, BASE/'evaluation/terminal_rules.json', frozen,
             args.canonical.resolve()/'report.json']
    raw_paths = {arm: args.runs.resolve()/arm/'native/child/campaign/runs/eight_m100_N/precision.npz' for arm in ('N', 'R')}
    paths += list(raw_paths.values())
    bindings = {str(p.relative_to(ROOT)): dict(bytes=p.stat().st_size, sha256=sha(p)) for p in paths}
    out.mkdir(parents=True, exist_ok=False)
    save(out/'registered_before_array_reads.json', dict(iteration='I-87 secondary terminal verification',
        utc=datetime.now(timezone.utc).isoformat(), files=bindings, no_gate_changes=True))
    shutil.copy2(Path(__file__), out/'verify_terminal.py')
    spec = importlib.util.spec_from_file_location('i87_terminal_independent_math', MATH)
    math = importlib.util.module_from_spec(spec); spec.loader.exec_module(math)
    rules = json.loads((BASE/'evaluation/terminal_rules.json').read_text())
    canonical = json.loads((args.canonical.resolve()/'report.json').read_text())
    leaves = 0
    for arm, path in raw_paths.items():
        with np.load(path, allow_pickle=False) as z:
            t = z['time_s']; keep = (t >= 131.-1e-9) & (t <= 133.+1e-9)
            assert keep.sum() == 401
            q, v, ref = z['exact_qpos'][keep], z['exact_qvel'][keep], z['exact_reference_quat'][keep]
            expected_ref = z['exact_reference_xy'][keep]
        np.testing.assert_allclose(expected_ref, np.tile(math.curve(np.array([1.]))[0], (401, 1)), rtol=0, atol=1e-12)
        att = math.attitude(q[:, 3:7], ref, v[:, 3:6])
        values = dict(goal_error_m=np.linalg.norm(q[:, :2]-expected_ref, axis=1),
            xy_speed_m_s=np.linalg.norm(v[:, :2], axis=1), native_up_error_deg=att['own_up_error_deg'],
            world_z_rate_rad_s=att['world_z_rate_rad_s'], absolute_tilt_deg=att['absolute_tilt_deg'])
        good = {key: abs(values[key]) <= threshold+rules['comparison_tolerance'] for key, threshold in rules['bands'].items()}
        joint = np.logical_and.reduce(list(good.values()))
        result = dict(complete=True, samples=401, window_s=[float(t[keep][0]), float(t[keep][-1])],
            metrics={key: stats(value) for key, value in values.items()},
            every_sample_each_band={key: bool(value.all()) for key, value in good.items()},
            strict_four_condition_settled=bool(joint.all()), strict_good_fraction=float(joint.mean()),
            absolute_tilt_guard_all_pass=bool(np.all(values['absolute_tilt_deg'] <= 15.+rules['comparison_tolerance'])))
        leaves += compare(result, canonical['arms'][arm])
        with np.load(args.canonical.resolve()/(arm+'_terminal_signals.npz'), allow_pickle=False) as z:
            np.testing.assert_array_equal(t[keep], z['time_s'])
            for name, value in values.items(): np.testing.assert_allclose(value, z[name], rtol=0, atol=1e-9)
            for name, value in good.items(): np.testing.assert_array_equal(value, z['good__'+name])
    assert all(sha(ROOT/name) == bound['sha256'] for name, bound in bindings.items())
    save(out/'report.json', dict(iteration='I-87 secondary terminal verification', passed=True,
        numeric_scalar_leaves=leaves, signal_arrays=20, no_new_physics=True, no_canonical_acceptance_change=True))
    save(out/'artifact_manifest.json', dict(files={p.name: dict(bytes=p.stat().st_size, sha256=sha(p)) for p in out.iterdir() if p.is_file()}))
    print(json.dumps(dict(passed=True, numeric_scalar_leaves=leaves)))


if __name__ == '__main__': main()
