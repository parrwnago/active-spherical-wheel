"""Roundoff-scale replicas of mobility jobs: how fragile is a pass, a fail or a stop?

The closed loop is chaotic. A difference at the level of floating-point
roundoff (for example multi-threaded BLAS) can turn a physical stop into a
completed run. Each replica therefore starts at phase ``0.30 + k*1e-9`` rad,
k = 1..K, and is otherwise identical to the job in run-dh-preview-mobility.py.
Counts over replicas estimate outcome rates; one run does not.

  MUJOCO_GL=egl python scripts/run-dh-preview-replicas.py --cases slick_figure8 --seeds 7 1 2 3 4 \\
      --replicas 4 --output results/dh_preview/replicas
"""
import os

for _variable in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_variable, '1')

import argparse  # noqa: E402
from concurrent.futures import ProcessPoolExecutor, as_completed  # noqa: E402
import importlib.util  # noqa: E402
import json  # noqa: E402
from pathlib import Path  # noqa: E402

from spherical_wheel import mobility  # noqa: E402
from spherical_wheel.model import REPO_ROOT, load_config  # noqa: E402
from spherical_wheel.offroad_experiments import Workspace  # noqa: E402

_spec = importlib.util.spec_from_file_location('run_dh_preview_mobility', Path(__file__).with_name('run-dh-preview-mobility.py'))
runner = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(runner)


def run(job):
    case, seed, k, arm, output, cache = job
    phase = .3+k*1e-9
    terrain, _, path, pushes = runner.job_spec(case, seed, phase)
    workspace = Workspace(load_config(), Path(output)/'workspaces'/f'{case}_s{seed}_k{k}'/arm, cache, plant_limit=1)
    log, summary = runner.run_arm(arm, workspace, terrain, path, phase, pushes)
    summary = mobility.evaluate(log, summary, path)
    return dict(case=case, seed=seed, k=k, arm=arm, completed=bool(summary['completed']), failure=summary['failure'],
                passed=bool(summary['mobility']['passed']), rms_mm=1000*summary['tracking']['rms_error_while_moving_m'],
                end_s=float(log['time_s'][-1]))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--cases', nargs='+', choices=list(mobility.CASES), required=True)
    parser.add_argument('--seeds', nargs='+', type=int, default=[7])
    parser.add_argument('--replicas', type=int, default=4)
    parser.add_argument('--arms', nargs='+', choices=runner.ARMS, default=list(runner.ARMS))
    parser.add_argument('--workers', type=int, default=3)
    parser.add_argument('--design-cache', type=Path, help='existing flat gain library (control_schedule.npz) to reuse')
    parser.add_argument('--output', type=Path, default=REPO_ROOT/'results'/'dh_preview'/'replicas')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    design = Workspace(load_config(), output/'design', args.design_cache)
    jobs = [(c, s, k, a, str(output), str(design.cache_path)) for c in args.cases for s in args.seeds
            for k in range(1, args.replicas+1) for a in args.arms]
    results = []
    with ProcessPoolExecutor(max_workers=max(1, args.workers)) as pool:
        for future in as_completed([pool.submit(run, job) for job in jobs]):
            results.append(future.result())
    results.sort(key=lambda x: (x['case'], x['seed'], x['k'], args.arms.index(x['arm'])))
    (output/'replicas.json').write_text(json.dumps(results, indent=1))
    lines = ['# Roundoff-scale replicas', '',
             f'Start phase 0.30 + k*1e-9 rad, k = 1..{args.replicas}; seeds {args.seeds}; original gates.', '',
             '| case | arm | replicas | physical stops | passed | stopped replicas (seed, k, time) |', '|---|---|---:|---:|---:|---|']
    for case in args.cases:
        for arm in args.arms:
            rows = [x for x in results if x['case'] == case and x['arm'] == arm]
            stops = [f"s{x['seed']} k{x['k']} {x['end_s']:.0f} s" for x in rows if not x['completed']]
            lines.append(f"| {case} | {arm} | {len(rows)} | {len(stops)} | {sum(x['passed'] for x in rows)} | "
                         f"{', '.join(stops) or 'none'} |")
    (output/'REPLICAS.md').write_text('\n'.join(lines)+'\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
