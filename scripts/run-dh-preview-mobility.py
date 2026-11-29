"""MuJoCo mobility cases: native ``hardware`` vs the opt-in DH-preview controller.

Arms:
  hardware             the native controller (default repository controller)
  dh_preview           DHP-01 with the declared terrain map
  dh_preview_estimate  DHP-02: the same controller with NO terrain map; it runs
                       on the hardware-mode StateMirror and uses the native
                       hardware-mode ground estimate (same information as native)
  sampling             the original combined controller with private MuJoCo
                       roll-outs ("Combined/sample"), roll-outs on the terrain map
  sampling_estimate    DHP-03: the same sampler with NO terrain map; live control
                       uses the native estimate and roll-outs hold the estimated
                       plane and friction (the estimate is fed back at every plan)
  sampling_estimate_fast  as sampling_estimate, but each plan is held 25 ms
                       (5 steps) instead of 100 ms: four times as many replans
  hardware_rest_damping   NRYD: native plus free-shell yaw-rate damping once the
                       path is at rest (dh_preview/native_heading.py)
  hardware_guided_velocity / hardware_guided_capture   native N tracking the combined
                       controller's task guidance (dh_preview/combined_guidance.py)
  guided_velocity_nryd / guided_capture_nryd / guided_capture_soft_nryd   guidance while
                       moving plus NRYD at rest (soft: 1 rad/s, 0.3 m/s^2 capture)
  hardware_heading_hold   native with upstream's own start-heading helper
                       enabled (heading_gain 0.2, damping 0.06, limit 0.15 N m)

Uses the unchanged ``run_offroad`` loop, ``mobility`` terrains/paths/pushes and
``mobility.evaluate`` gates, and the ``save_run`` layout. ``run_offroad``
constructs ``OffroadController`` itself; for the DH-preview arms that name is
rebound in a private copy of the function's globals to the path-bound
``DHPreviewOffroadController``. No repository module is modified, and the
default controller is unchanged.

Examples (MuJoCo environment, from the repository root):
  MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --output results/dh_preview/showcase
  MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --seeds 7 1 2 3 4 --output results/dh_preview/seeds
  MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --arms dh_preview_estimate --seeds 7 1 2 3 4 \\
      --output results/dh_preview/map_free

BLAS runs single-threaded, set below before numpy loads, as in the campaigns.
Multi-threaded OpenBLAS changes the DH controller's matrix roundoff
(differences start below 1e-6 N m at the second command), and the closed loop
then diverges, so runs stop being bit-reproducible.
"""
import os

for _variable in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_variable, '1')

import argparse  # noqa: E402  (after the BLAS thread setting)
from concurrent.futures import ProcessPoolExecutor, as_completed  # noqa: E402
import hashlib  # noqa: E402
import json  # noqa: E402
from pathlib import Path  # noqa: E402
import subprocess  # noqa: E402
import time  # noqa: E402
from types import FunctionType  # noqa: E402

from spherical_wheel import mobility  # noqa: E402
from spherical_wheel.dh_preview import bound_controller, run_params  # noqa: E402
from spherical_wheel.dh_preview.native_heading import RestYawDampingController  # noqa: E402
from spherical_wheel.dh_preview.combined_guidance import (SOFT_CAPTURE, guided_controller,  # noqa: E402
                                                         guided_rest_damped_controller)
from spherical_wheel.model import REPO_ROOT, load_config  # noqa: E402
from spherical_wheel.offroad_control import OffroadParams  # noqa: E402
from spherical_wheel.offroad_experiments import Workspace, run_offroad, save_run  # noqa: E402

ARMS = ('hardware', 'dh_preview', 'dh_preview_estimate', 'sampling', 'sampling_estimate', 'sampling_estimate_fast',
        'hardware_rest_damping', 'hardware_heading_hold', 'hardware_guided_velocity', 'hardware_guided_capture',
        'guided_velocity_nryd', 'guided_capture_nryd', 'guided_capture_soft_nryd')
DEFAULT_ARMS = ('hardware', 'dh_preview')
GROUND = {'dh_preview': 'map', 'dh_preview_estimate': 'native_estimate',
          'sampling': 'map', 'sampling_estimate': 'native_estimate', 'sampling_estimate_fast': 'native_estimate'}
POLICY = {'dh_preview': 'dh_preview', 'dh_preview_estimate': 'dh_preview',
          'sampling': 'sampling', 'sampling_estimate': 'sampling', 'sampling_estimate_fast': 'sampling'}
EXECUTE_STEPS = {'sampling_estimate_fast': 5}  # default 20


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
    if arm == 'hardware_rest_damping':
        return runner_with(RestYawDampingController)(workspace, terrain, path, OffroadParams(mode='hardware'),
                                                     phase=phase, pushes=pushes)
    if arm in ('hardware_guided_velocity', 'hardware_guided_capture'):
        return runner_with(guided_controller(arm.rsplit('_', 1)[1]))(workspace, terrain, path,
                                                                     OffroadParams(mode='hardware'),
                                                                     phase=phase, pushes=pushes)
    if arm in ('guided_velocity_nryd', 'guided_capture_nryd', 'guided_capture_soft_nryd'):
        guidance = 'velocity' if arm.startswith('guided_velocity') else 'capture'
        model = SOFT_CAPTURE if 'soft' in arm else None
        return runner_with(guided_rest_damped_controller(guidance, model))(workspace, terrain, path,
                                                                           OffroadParams(mode='hardware'),
                                                                           phase=phase, pushes=pushes)
    if arm == 'hardware_heading_hold':
        params = OffroadParams(mode='hardware', heading_gain=.2, heading_damping=.06, heading_torque_limit_Nm=.15)
        return run_offroad(workspace, terrain, path, params, phase=phase, pushes=pushes)
    ground = GROUND[arm]
    return runner_with(bound_controller(path, ground=ground, policy=POLICY[arm],
                                        execute_steps=EXECUTE_STEPS.get(arm, 20)))(workspace, terrain, path,
                                                              OffroadParams(**run_params(ground)),
                                                              phase=phase, pushes=pushes)


def run_job(job):
    case, seed, phase, output, cache, arms = job
    tag = f'{case}_s{seed}_p{phase:+.2f}'
    terrain, audit, path, pushes = job_spec(case, seed, phase)
    results = {}
    for arm in arms:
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


def report(output, rows, arms):
    lines = ['# DH-preview controller (DHP-01) vs native hardware: MuJoCo mobility cases', '',
             'Exact simulated state in every arm. dh_preview also reads the known terrain map; '
             'dh_preview_estimate and hardware use no map (native hardware-mode estimate). Original gates.', '',
             '| case | seed | phase | arm | completed | passed | moving RMS mm | final error mm | failed gates |',
             '|---|---:|---:|---|---|---|---:|---:|---|']
    for row in sorted(rows, key=lambda r: (r['case'], r['seed'], r['phase'])):
        for arm in arms:
            s = row['results'][arm]
            gates = [k for k, v in s['mobility']['gates'].items() if not v]
            lines.append(f"| {row['case']} | {row['seed']} | {row['phase']:+.2f} | {arm} | {s['completed']} | "
                         f"{s['mobility']['passed']} | {1000*s['tracking']['rms_error_while_moving_m']:.1f} | "
                         f"{1000*s['tracking']['final_error_m']:.1f} | {', '.join(gates)} |")
    for arm in arms:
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
    parser.add_argument('--arms', nargs='+', choices=ARMS, default=list(DEFAULT_ARMS))
    parser.add_argument('--workers', type=int, default=3)
    parser.add_argument('--design-cache', type=Path, help='existing flat gain library (control_schedule.npz) to reuse')
    parser.add_argument('--output', type=Path, default=REPO_ROOT/'results'/'dh_preview'/'mobility')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    sources = {str(p.relative_to(REPO_ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
               for p in sorted((REPO_ROOT/'src'/'spherical_wheel'/'dh_preview').glob('*.py'))+[Path(__file__).resolve()]}
    manifest = dict(cases=args.cases, seeds=args.seeds, phases=args.phases, arms=args.arms, thresholds=mobility.TARGETS,
                    source_sha256=sources, git_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'],
                                                                              cwd=REPO_ROOT, text=True).strip())
    manifest_path = output/'manifest.json'
    if manifest_path.exists() and json.loads(manifest_path.read_text()) != json.loads(json.dumps(manifest)):
        raise ValueError('Output contains a different experiment. Choose a fresh --output directory.')
    manifest_path.write_text(json.dumps(manifest, indent=1))
    print('Preparing the flat-ground gain library...', flush=True)
    design = Workspace(load_config(), output/'design', args.design_cache)
    jobs = [(case, seed, phase, str(output), str(design.cache_path), tuple(args.arms))
            for case in args.cases for seed in args.seeds for phase in args.phases]
    rows, errors, started = [], [], time.time()
    with ProcessPoolExecutor(max_workers=max(1, args.workers)) as pool:
        pending = {pool.submit(run_job, job): job for job in jobs}
        for future in as_completed(pending):
            try:
                row = future.result()
                rows.append(row)
                print(f"[{len(rows)}/{len(jobs)}] {row['case']} seed={row['seed']} phase={row['phase']:+.2f} "
                      f"passed={[row['results'][a]['mobility']['passed'] for a in args.arms]} "
                      f"elapsed={time.time()-started:.0f}s", flush=True)
            except Exception as exc:
                errors.append(f'{pending[future][:3]}: {type(exc).__name__}: {exc}')
                print(errors[-1], flush=True)
    report(output, rows, args.arms)
    if errors:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
