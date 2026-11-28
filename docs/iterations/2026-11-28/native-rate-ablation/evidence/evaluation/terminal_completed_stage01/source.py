"""Separate prospective terminal-hold description; no I87 gate changes."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import importlib.util
import json
import shutil
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
CORE = ROOT/'results/recovery_assessment_20261128/evaluation/core.py'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def save(path, value):
    def clean(x):
        if isinstance(x, dict): return {k: clean(v) for k, v in x.items()}
        if isinstance(x, (list, tuple)): return [clean(v) for v in x]
        if isinstance(x, np.ndarray): return clean(x.tolist())
        if isinstance(x, np.generic): return clean(x.item())
        return x
    with Path(path).open('x') as stream:
        json.dump(clean(value), stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def stats(values):
    a = np.asarray(values, float)
    return dict(minimum=float(a.min()), maximum=float(a.max()),
        maximum_abs=float(abs(a).max()), rms=float(np.sqrt(np.mean(a*a))), final=float(a[-1]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('runs', 'seal', 'output'):
        parser.add_argument('--'+key, type=Path, required=True)
    args = parser.parse_args()
    rules_path = HERE/'terminal_rules.json'
    prospective = HERE/'terminal_registered_stage01/registration.json'
    registration = json.loads(prospective.read_text())
    for name, expected in registration['source_sha256'].items():
        assert sha(ROOT/name) == expected, name
    rules = json.loads(rules_path.read_text())
    out = args.output.resolve()
    if out.exists(): raise FileExistsError(out)
    paths = dict(source=Path(__file__).resolve(), rules=rules_path, core=CORE,
                 prospective=prospective, seal=args.seal.resolve())
    for arm in ('N', 'R'):
        paths[arm] = args.runs.resolve()/arm/'native/child/campaign/runs/eight_m100_N/precision.npz'
    bindings = {key: dict(path=str(path.relative_to(ROOT)), bytes=path.stat().st_size, sha256=sha(path))
                for key, path in paths.items()}
    seal = json.loads(paths['seal'].read_text())
    base = paths['seal'].parent.parent
    for arm in ('N', 'R'):
        expected = seal['files'][str(paths[arm].relative_to(base))]
        assert sha(paths[arm]) == expected['sha256'] and paths[arm].stat().st_size == expected['bytes']
    out.mkdir(parents=True)
    save(out/'registered_before_arrays.json', dict(iteration=rules['iteration'], utc=datetime.now(timezone.utc).isoformat(),
        files=bindings, canonical_acceptance_changed=False, scope=rules['scope']))
    for key in ('source', 'rules', 'core'):
        shutil.copy2(paths[key], out/(key+paths[key].suffix))
    spec = importlib.util.spec_from_file_location('i87_terminal_immutable_i83_core', CORE)
    core = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(core)
    reports = {}
    for arm in ('N', 'R'):
        with np.load(paths[arm], allow_pickle=False) as z:
            t = z['time_s'].copy()
            mask = (t >= rules['window_s'][0]-1e-9) & (t <= rules['window_s'][1]+1e-9)
            q, v, ref = z['exact_qpos'][mask], z['exact_qvel'][mask], z['exact_reference_quat'][mask]
            xy_ref = z['exact_reference_xy'][mask]
        if mask.sum() != rules['expected_samples']:
            reports[arm] = dict(complete=False, samples=int(mask.sum()), strict_four_condition_settled=False)
            continue
        assert np.all(abs(np.diff(t[mask])-rules['dt_s']) <= 1e-9)
        assert all(np.isfinite(x).all() for x in (q, v, ref, xy_ref))
        rotation = core.rotation(q[:, 3:7])
        up, desired_up = rotation[:, :, 2], core.rotation(ref)[:, :, 2]
        world_rate = np.einsum('nij,nj->ni', rotation, v[:, 3:6])
        values = dict(goal_error_m=np.linalg.norm(q[:, :2]-xy_ref, axis=1),
            xy_speed_m_s=np.linalg.norm(v[:, :2], axis=1),
            native_up_error_deg=np.degrees(np.arccos(np.clip(np.sum(up*desired_up, axis=1), -1., 1.))),
            world_z_rate_rad_s=world_rate[:, 2],
            absolute_tilt_deg=np.degrees(np.arccos(np.clip(up[:, 2], -1., 1.))))
        good = {key: abs(values[key]) <= bound+rules['comparison_tolerance'] for key, bound in rules['bands'].items()}
        joint_good = np.logical_and.reduce(list(good.values()))
        reports[arm] = dict(complete=True, samples=int(mask.sum()), window_s=[float(t[mask][0]), float(t[mask][-1])],
            metrics={key: stats(value) for key, value in values.items()},
            every_sample_each_band={key: bool(value.all()) for key, value in good.items()},
            strict_four_condition_settled=bool(joint_good.all()), strict_good_fraction=float(joint_good.mean()),
            absolute_tilt_guard_all_pass=bool(np.all(values['absolute_tilt_deg'] <= rules['absolute_tilt_guard_deg']+rules['comparison_tolerance'])))
        np.savez_compressed(out/(arm+'_terminal_signals.npz'), time_s=t[mask], **values,
                            **{'good__'+key: value for key, value in good.items()})
    save(out/'report.json', dict(iteration=rules['iteration'], rules=rules, arms=reports,
        canonical_acceptance_changed=False, no_new_physics=True, automatic_adoption=False))
    assert all(sha(paths[key]) == value['sha256'] for key, value in bindings.items())
    save(out/'artifact_manifest.json', dict(files={p.name: dict(bytes=p.stat().st_size, sha256=sha(p))
        for p in out.iterdir() if p.is_file()}))
    print(json.dumps({arm: report['strict_four_condition_settled'] for arm, report in reports.items()}))


if __name__ == '__main__':
    main()
