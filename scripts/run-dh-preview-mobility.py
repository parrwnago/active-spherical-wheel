"""MuJoCo mobility cases: native ``hardware`` vs the opt-in DH-preview controller (DHP-01).

Uses the unchanged ``run_offroad`` loop, ``mobility`` terrains/paths/pushes and
``mobility.evaluate`` gates, and the ``save_run`` layout. ``run_offroad``
constructs ``OffroadController`` itself; for the DH-preview arm that name is
rebound in a private copy of the function's globals to the path-bound
``DHPreviewOffroadController``. No repository module is modified, and the
default controller is unchanged.

Examples (MuJoCo environment, from the repository root):
  MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --output results/dh_preview/showcase
  MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --seeds 7 1 2 3 4 --output results/dh_preview/seeds
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import hashlib
import json
from pathlib import Path
import subprocess
import time
from types import FunctionType

from spherical_wheel import mobility
from spherical_wheel.dh_preview import RUN_PARAMS, bound_controller
from spherical_wheel.model import REPO_ROOT, load_config
from spherical_wheel.offroad_control import OffroadParams
from spherical_wheel.offroad_experiments import Workspace, run_offroad, save_run

ARMS = ('hardware', 'dh_preview')


def runner_with(controller_class):
    """``run_offroad`` with ``OffroadController`` replaced, without editing the module."""
    return FunctionType(run_offroad.__code__, dict(run_offroad.__globals__, OffroadController=controller_class),
                        run_offroad.__name__, run_offroad.__defaults__, run_offroad.__closure__)


def job_spec(case, seed, phase):
    kind, shape, duration, clockwise = mobility.CASES[case]
    terrain = mobility.terrain_for(kind, seed)
    audit = terrain.audit(mobility.BOUNDS, .12, samples=101)
    if not audit['single_contact_valid']:
        raise ValueError(f'{case} seed {seed}: terrain outside single-contact model validity: {audit}')
    path = mobility.MobilityPath(shape, duration, clockwise=clockwise)
    pushes = [(path.start_s+.35*path.duration_s, .1, [.5, 0., 0.]),
              (path.start_s+.65*path.duration_s, .1, [0., -.5, 0.])] if case == 'pushed_circle' else []
    return terrain, audit, path, pushes


def run_arm(arm, workspace, terrain, path, phase, pushes):
    if arm == 'hardware':
        return run_offroad(workspace, terrain, path, OffroadParams(mode='hardware'), phase=phase, pushes=pushes)
    return runner_with(bound_controller(path))(workspace, terrain, path, OffroadParams(**RUN_PARAMS),
                                               phase=phase, pushes=pushes)


def run_job(job):
    case, seed, phase, output, cache = job
    tag = f'{case}_s{seed}_p{phase:+.2f}'
    terrain, audit, path, pushes = job_spec(case, seed, phase)
    results = {}
    for arm in ARMS:
        run_dir = Path(output)/tag/arm
        if (run_dir/'summary.json').exists():
            results[arm] = json.loads((run_dir/'summary.json').read_text())
            continue
        workspace = Workspace(load_config(), Path(output)/'workspaces'/tag/arm, cache, plant_limit=1)
        log, summary = run_arm(arm, workspace, terrain, path, phase, pushes)
        summary = mobility.evaluate(log, summary, path)
        summary.update(arm=arm, seed=seed, start_phase_rad=phase, terrain_audit=audit, pushes=pushes)
        save_run(run_dir, log, summary, terrain)
        results[arm] = summary
    return dict(case=case, seed=seed, phase=phase, results=results)


def report(output, rows):
    lines = ['# DH-preview controller (DHP-01) vs native hardware: MuJoCo mobility cases', '',
             'Exact simulated state; the DH-preview arm also uses the known terrain map. Original gates.', '',
             '| case | seed | phase | arm | completed | passed | moving RMS mm | final error mm | failed gates |',
             '|---|---:|---:|---|---|---|---:|---:|---|']
    for row in sorted(rows, key=lambda r: (r['case'], r['seed'], r['phase'])):
        for arm in ARMS:
            s = row['results'][arm]
            gates = [k for k, v in s['mobility']['gates'].items() if not v]
            lines.append(f"| {row['case']} | {row['seed']} | {row['phase']:+.2f} | {arm} | {s['completed']} | "
                         f"{s['mobility']['passed']} | {1000*s['tracking']['rms_error_while_moving_m']:.1f} | "
                         f"{1000*s['tracking']['final_error_m']:.1f} | {', '.join(gates)} |")
    for arm in ARMS:
        summaries = [row['results'][arm] for row in rows]
        lines.append('')
        lines.append(f"{arm}: completed {sum(s['completed'] for s in summaries)}/{len(summaries)}, "
                     f"passed {sum(s['mobility']['passed'] for s in summaries)}/{len(summaries)}")
    (Path(output)/'REPORT.md').write_text('\n'.join(lines)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--cases', nargs='+', choices=list(mobility.CASES), default=list(mobility.CASES))
    parser.add_argument('--seeds', nargs='+', type=int, default=[7])
    parser.add_argument('--phases', nargs='+', type=float, default=[.3])
    parser.add_argument('--workers', type=int, default=3)
    parser.add_argument('--design-cache', type=Path, help='existing flat gain library (control_schedule.npz) to reuse')
    parser.add_argument('--output', type=Path, default=REPO_ROOT/'results'/'dh_preview'/'mobility')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    sources = {str(p.relative_to(REPO_ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
               for p in sorted((REPO_ROOT/'src'/'spherical_wheel'/'dh_preview').glob('*.py'))+[Path(__file__).resolve()]}
    manifest = dict(cases=args.cases, seeds=args.seeds, phases=args.phases, arms=ARMS, thresholds=mobility.TARGETS,
                    source_sha256=sources, git_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'],
                                                                              cwd=REPO_ROOT, text=True).strip())
    manifest_path = output/'manifest.json'
    if manifest_path.exists() and json.loads(manifest_path.read_text()) != json.loads(json.dumps(manifest)):
        raise ValueError('Output contains a different experiment. Choose a fresh --output directory.')
    manifest_path.write_text(json.dumps(manifest, indent=1))
    print('Preparing the flat-ground gain library...', flush=True)
    design = Workspace(load_config(), output/'design', args.design_cache)
    jobs = [(case, seed, phase, str(output), str(design.cache_path))
            for case in args.cases for seed in args.seeds for phase in args.phases]
    rows, errors, started = [], [], time.time()
    with ProcessPoolExecutor(max_workers=max(1, args.workers)) as pool:
        pending = {pool.submit(run_job, job): job for job in jobs}
        for future in as_completed(pending):
            try:
                row = future.result()
                rows.append(row)
                print(f"[{len(rows)}/{len(jobs)}] {row['case']} seed={row['seed']} phase={row['phase']:+.2f} "
                      f"passed={[row['results'][a]['mobility']['passed'] for a in ARMS]} "
                      f"elapsed={time.time()-started:.0f}s", flush=True)
            except Exception as exc:
                errors.append(f'{pending[future][:3]}: {type(exc).__name__}: {exc}')
                print(errors[-1], flush=True)
    report(output, rows)
    if errors:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
