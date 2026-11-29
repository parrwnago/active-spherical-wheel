"""Gazebo ERC Mars yard: contact-aware native vs NRYD and combined-guidance arms.

Uses upstream's unchanged Mars routes, ``run_gazebo``/``run_offroad`` loop,
gates and report (``spherical_wheel.gazebo.mars``). Both arms use the
``terrain_aware`` settings of ``mars.CONTROLLERS``; the NRYD arm only swaps the
controller class for ``dh_preview.native_heading.RestYawDampingController``,
rebound in private copies of the runner functions. No repository module is
modified.

Run inside the asw-gz environment (GAZEBO.md), from the repository root:
  python scripts/run-nryd-mars.py --workers 8 --phases 0.3 0.9 2.2 -1 --output results/gazebo/mars_nryd_fresh

By default every job runs in a fresh process and Gazebo workspace (see run_fresh).
"""
import os

for _variable in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_variable, '1')

import argparse  # noqa: E402
from types import FunctionType  # noqa: E402

from spherical_wheel.dh_preview.combined_guidance import SOFT_CAPTURE, guided_rest_damped_controller  # noqa: E402
from spherical_wheel.dh_preview.native_heading import RestYawDampingController  # noqa: E402
from spherical_wheel.gazebo import experiments, mars  # noqa: E402
from spherical_wheel.model import REPO_ROOT  # noqa: E402
from spherical_wheel.offroad_experiments import run_offroad  # noqa: E402

NRYD = 'terrain_aware_nryd'
# Every extra arm: upstream's terrain_aware settings, only the controller class differs.
CLASSES = {NRYD: RestYawDampingController,
           'terrain_aware_g1_nryd': guided_rest_damped_controller('velocity'),
           'terrain_aware_g2_nryd': guided_rest_damped_controller('capture'),
           'terrain_aware_g2soft_nryd': guided_rest_damped_controller('capture', SOFT_CAPTURE)}
LABELS = {NRYD: 'contact-aware + rest-yaw damping (NRYD)',
          'terrain_aware_g1_nryd': 'contact-aware + combined velocity guidance + NRYD',
          'terrain_aware_g2_nryd': 'contact-aware + combined capture guidance + NRYD',
          'terrain_aware_g2soft_nryd': 'contact-aware + soft capture guidance + NRYD'}
for _name in CLASSES:
    mars.CONTROLLERS[_name] = dict(mars.CONTROLLERS['terrain_aware'])
    mars.LABELS[_name] = LABELS[_name]


def _rebind(function, **names):
    return FunctionType(function.__code__, dict(function.__globals__, **names), function.__name__,
                        function.__defaults__, function.__closure__)


_native_run_gazebo = experiments.run_gazebo
_arm_run_gazebo = {name: _rebind(experiments.run_gazebo, run_offroad=_rebind(run_offroad, OffroadController=cls))
                   for name, cls in CLASSES.items()}
_upstream_run_route = mars.run_route


def run_route(job):
    """Upstream ``run_route``; ``run_gazebo`` (imported there at call time) chosen per arm."""
    experiments.run_gazebo = _arm_run_gazebo.get(job['controller'], _native_run_gazebo)
    try:
        return _upstream_run_route(job)
    finally:
        experiments.run_gazebo = _native_run_gazebo
        if job.get('cleanup'):
            # Fresh mode: this process's generated Gazebo/MuJoCo workspace is
            # not evidence (a few hundred MB per job); the run directory is kept.
            import shutil
            from pathlib import Path
            shutil.rmtree(Path(job['workspace'])/f'worker_{os.getpid()}', ignore_errors=True)


mars.run_route = run_route  # run_routes submits the module-level name


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--routes', nargs='*', default=None)
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--phases', nargs='*', type=float, default=None)
    parser.add_argument('--output', default=str(REPO_ROOT/'results'/'gazebo'/'mars_nryd'))
    parser.add_argument('--arms', nargs='+', default=['terrain_aware', NRYD], choices=['terrain_aware', *CLASSES])
    parser.add_argument('--shared-workers', action='store_true',
                        help="upstream behaviour: each worker reuses one Gazebo workspace across jobs")
    args = parser.parse_args()
    if args.shared_workers:
        mars.run_routes(args.output, routes=args.routes, controllers=tuple(args.arms),
                        workers=args.workers, phases=args.phases)
    else:
        run_fresh(args.output, args.routes, args.workers, args.phases, args.arms)


def run_fresh(output, routes, workers, phases, arms):
    """Every job in a new process with a new Gazebo workspace.

    Upstream's run_routes reuses one workspace per worker, so a run depends on
    what that worker ran before (measured: the two arms already differed at
    0.34 s, while the same job in two fresh workers was bit-identical).
    """
    import json
    from concurrent.futures import ProcessPoolExecutor, as_completed
    from pathlib import Path
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    jobs = [{'route': name, 'controller': mode, 'output': str(output), 'workspace': str(output/'_workspaces'),
             'all_routes': list(mars.ROUTES), 'phase': phase, 'cleanup': True}
            for name in (routes or list(mars.ROUTES)) for mode in arms for phase in (phases or [None])]
    results = []
    with ProcessPoolExecutor(max_workers=workers, max_tasks_per_child=1) as pool:
        futures = {pool.submit(run_route, job): job for job in jobs}
        for future in as_completed(futures):
            job = futures[future]
            try:
                result = future.result()
            except Exception as error:
                result = {'route': job['route'], 'controller': job['controller'], 'error': repr(error)}
            results.append(result)
            print(job['route'], job['controller'], job['phase'],
                  result.get('error') or f"completed={result['completed']} passed={result['passed']}", flush=True)
            (output/'results.json').write_text(json.dumps(results, indent=2)+'\n')
    mars.write_mars_report(output)


if __name__ == '__main__':
    main()
