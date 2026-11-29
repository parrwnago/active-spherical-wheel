"""DHP-02 diagnostic only, not a controller: map-free DH preview with the normal partly or fully replaced by truth.

Everything else stays map-free: the state mirror, the native load/airborne
estimate and the lowest-point rim clearance.

  oracle_normal  the true ground normal replaces the estimate
  oracle_axial   only the component along the shell axis comes from the true normal

From the repository root, in the MuJoCo environment:
  python docs/iterations/2026-11-28/dh-preview-map-free/diagnostics/oracle_normal.py \\
      --design-cache <control_schedule.npz> --output results/dh_preview/oracle \\
      --jobs slick_figure8:7 slick_figure8:2 slick_figure8:3 slick_figure8:4 bank_circle:4
"""
import os

for _variable in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_variable, '1')

import argparse  # noqa: E402
from concurrent.futures import ProcessPoolExecutor  # noqa: E402
import importlib.util  # noqa: E402
import json  # noqa: E402
from pathlib import Path  # noqa: E402
import sys  # noqa: E402

REPO = Path(__file__).resolve().parents[5]
MODES = ('oracle_normal', 'oracle_axial')


def run(job):
    case, seed, mode, output, cache = job
    sys.path.insert(0, str(REPO/'src'))
    import numpy as np
    spec = importlib.util.spec_from_file_location('runner', REPO/'scripts/run-dh-preview-mobility.py')
    runner = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runner)
    from spherical_wheel import mobility
    from spherical_wheel.dh_preview import bound_controller, run_params
    import spherical_wheel.dh_preview.controller as controller_module
    from spherical_wheel.dh_preview.ground_estimate import NativeGroundEstimate as original_estimate
    from spherical_wheel.model import load_config
    from spherical_wheel.offroad_control import OffroadParams
    from spherical_wheel.offroad_experiments import Workspace
    terrain, _, path, pushes = runner.job_spec(case, seed, .3)
    workspace = Workspace(load_config(), Path(output)/f'{mode}_{case}_{seed}', cache, plant_limit=1)
    simulated = workspace.plant(terrain)  # the plant run_offroad will step; read for the oracle only

    # Always subclass the ORIGINAL estimate: a patch left by an earlier job in the
    # same process must not stack (each job also runs in its own process below).
    class Oracle(original_estimate):
        def update(self):
            estimate = super().update()
            true = np.asarray(simulated.ground['normal'], float)
            if mode == 'oracle_normal':
                self.normal = true.copy()
            else:
                joint = self.shadow.plant.model.joint('shell_A_joint').id
                axis = np.asarray(self.shadow.plant.data.xaxis[joint], float)
                mixed = self.normal+(float(true@axis)-float(self.normal@axis))*axis
                self.normal = mixed/np.linalg.norm(mixed)
            return estimate
    controller_module.NativeGroundEstimate = Oracle
    log, summary = runner.runner_with(bound_controller(path, ground='native_estimate'))(
        workspace, terrain, path, OffroadParams(**run_params('native_estimate')), phase=.3, pushes=pushes)
    summary = mobility.evaluate(log, summary, path)
    return dict(case=case, seed=seed, mode=mode, completed=bool(summary['completed']), failure=summary['failure'],
                passed=bool(summary['mobility']['passed']), end_s=float(log['time_s'][-1]),
                rms_mm=1000*summary['tracking']['rms_error_while_moving_m'],
                gates=[k for k, v in summary['mobility']['gates'].items() if not v])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--jobs', nargs='+', required=True, help='case:seed')
    parser.add_argument('--design-cache', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--workers', type=int, default=4)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    jobs = [(c, int(s), m, str(args.output), str(args.design_cache))
            for c, s in (j.split(':') for j in args.jobs) for m in MODES]
    with ProcessPoolExecutor(max_workers=max(1, args.workers), max_tasks_per_child=1) as pool:
        results = sorted(pool.map(run, jobs), key=lambda x: (x['case'], x['seed'], x['mode']))
    (args.output/'oracle_results.json').write_text(json.dumps(results, indent=1))
    for x in results:
        status = 'PASS' if x['passed'] else (f"STOP at {x['end_s']:.1f} s" if not x['completed'] else 'FAIL '+','.join(x['gates']))
        print(f"{x['case']} s{x['seed']} {x['mode']}: {status}, RMS {x['rms_mm']:.1f} mm")


if __name__ == '__main__':
    main()
