"""I109 direct Gazebo simple-fixture episode with explicit actual-input ledger.

The native model/controller and immutable I108 handoff law are unchanged. This
new terrain/route study does not claim equality with an old Mars rollout.
"""
from contextlib import ExitStack, contextmanager, nullcontext
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch
import argparse
import hashlib
import importlib.util
import json
import shutil
import sys
import time
import traceback

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
BASE = HERE.parent
I108 = ROOT/'results/belt_handoff_continuity_20261129'
HELPER = ROOT/'results/causal_replay_20261126/substep_trace.py'
SEED_CACHE = ROOT/'generated/offroad/flat/control_schedule.npz'
SEED_CACHE_SHA = '45ab9990aa3961d1202533acf51d5d8a9294eefe5a4c7e6cfde6aa0b3ac462c1'


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    sys.modules[name] = result
    spec.loader.exec_module(result)
    return result


old = module(I108/'runner/run_case.py', '_i109_immutable_i108_runner')
parent = module(old.OLD/'campaign_tools/run_case.py', '_i109_native_input_helpers')
capacity, safe, write = old.capacity, old.safe, old.write
JOBS = [dict(job_id=f'{terrain}_{variant}', terrain_id=terrain, variant=variant,
             physical_stop_s=32.5, phase_rad=-1., yaw_deg=0.,
             capture_s=[0., 32.5], native_job=f'{terrain}_N')
        for terrain in ('flat', 'ramp', 'bank') for variant in ('N', 'S0')]
SETTINGS = dict(iteration='I-109', jobs=JOBS, control_dt_s=.005, physics_dt_s=.001,
    duration_s=32.5, expected_rows=6501, planned_stop_s=22.5, goal_hold_s=10.,
    design_bounds=[1.5,.6,.6,.3,.3], operating_bounds=[1.5,.6,.6,.6,.6],
    parameters=dict(mode='hardware', rolling_allocation='least_squares',
                    track_contact_point=False),
    candidate='Immutable I108 matching/load/slew law; only enable index changed from4000 to0 (S0).',
    no_default_change=True, old_Mars_parity_claim=False,
    source_of_contacts='Exact body/encoder state, native momentum observer and inferred geometry online; truth for setup/evaluation only.')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def fixture_module():
    return module(BASE/'fixture/terrain_route.py', '_i109_fixture')


def job_for(job_id):
    choices = [x for x in JOBS if x['job_id'] == job_id]
    if len(choices) != 1:
        raise ValueError('One declared I109 fixture/variant is required')
    return choices[0]


def preflight(protocol_path, job_id):
    protocol = json.loads(Path(protocol_path).read_text())
    job = job_for(job_id)
    if protocol.get('iteration') != 'I-109' or protocol['runner_settings'] != SETTINGS:
        raise ValueError('Frozen I109 source/settings required')
    for group in ('source_sha256', 'input_sha256'):
        for name, expected in protocol[group].items():
            if sha(ROOT/name) != expected:
                raise ValueError('Frozen I109 source/input changed: '+name)
    if sha(SEED_CACHE) != SEED_CACHE_SHA:
        raise ValueError('Original fingerprinted flat gain bank changed')
    if SETTINGS['parameters'] != old.i91.SETTINGS['original_parameters']:
        raise ValueError('Exact original native controller parameter dictionary required')
    fixture = fixture_module()
    path = fixture.make_route()
    if path.spec() != protocol['route_spec'] or safe(fixture.world_options()) != protocol['world_options']:
        raise ValueError('Route/ground options changed')
    if fixture.make_terrain(job['terrain_id']).spec() != protocol['terrain_specs'][job['terrain_id']]:
        raise ValueError('Analytic fixture changed')
    if abs(path.start_s+path.duration_s-SETTINGS['planned_stop_s']) > 1e-12:
        raise ValueError('Planned stop clock changed')
    return protocol, job


def require_native(path, job, protocol_path):
    if path is None:
        raise ValueError('S0 requires its closed same-fixture native recording')
    path = Path(path)
    d = json.loads((path/'outcome.json').read_text())
    if not (d['job_id'] == job['native_job'] and d['variant'] == 'N' and
            d['recording_saved'] and d['integrity_passed'] and
            d['protocol_sha256'] == sha(protocol_path)):
        raise ValueError('Valid native recording with this exact fixture/protocol required')
    return d


def initial_pair_proof(native_path, candidate_path):
    """Only the same-fixture initial state is compared; S0 is active from0."""
    fields = ('exact_qpos', 'exact_qvel', 'exact_previous_applied',
              'exact_observer_generalized', 'exact_observer_interval_mean',
              'exact_observer_wrench')
    with np.load(native_path, allow_pickle=False) as a, np.load(candidate_path, allow_pickle=False) as b:
        checks = {name: (a[name][0].dtype == b[name][0].dtype and
                         a[name][0].shape == b[name][0].shape and
                         a[name][0].tobytes() == b[name][0].tobytes()) for name in fields}
    return dict(passed=all(checks.values()), initial_exact=checks,
                scope='Same-fixture physical/observer/prior-input initial row only. No old Mars/all79/pre20s parity claim.')


def inspect_precision(path):
    with np.load(path, allow_pickle=False) as z:
        p = {key: z[key].copy() for key in z.files}
    n = len(p['time_s'])
    assert 0 < n <= SETTINGS['expected_rows']
    for name in ('exact_qpos', 'exact_qvel', 'exact_requested', 'exact_applied',
                 'exact_previous_applied', 'exact_input_bounds'):
        assert len(p[name]) == n and np.all(np.isfinite(p[name])), name
    bounds = np.tile(SETTINGS['operating_bounds'], (n, 1))
    np.testing.assert_array_equal(p['exact_input_bounds'], bounds)
    np.testing.assert_array_equal(p['exact_applied'], np.clip(p['exact_requested'], -bounds, bounds))
    np.testing.assert_array_equal(p['exact_previous_applied'][1:], p['exact_applied'][:-1])
    np.testing.assert_array_equal(p['time_s'], p['truth_time_s'])
    np.testing.assert_allclose(p['time_s'], np.arange(n)*.005, atol=1e-8, rtol=0)
    assert np.all(p['no_truth_or_terrain_read_during_command'])
    assert np.all(p['native_feedback_boundary_verified'])
    assert np.all(p['declared_output_boundary_verified'])
    assert np.all(p['native_observer_update_count'] == 1)
    assert not np.any(p['exact_heading_command'])
    np.testing.assert_array_equal(p['command_held_after_row'], np.arange(n) < n-1)
    return dict(rows=n, fields=len(p), end_s=float(p['time_s'][-1]),
                physical_horizon_reached=n == SETTINGS['expected_rows'] and
                abs(p['time_s'][-1]-SETTINGS['duration_s']) < 1e-8)


def construct_tracked(plant_class, lifecycle, *args, **kwargs):
    """Keep the partial object reachable if a ground/setup check raises."""
    obj = plant_class.__new__(plant_class)
    lifecycle['physical'] = obj
    plant_class.__init__(obj, *args, **kwargs)
    return obj


@contextmanager
def episode_lifecycle(out):
    """Explicitly release Gazebo even on setup/episode/postprocessing failure."""
    state = {}; first_failure = None
    try:
        yield state
    except BaseException:
        first_failure = traceback.format_exc()
        write(out/'lifecycle_first_failure.json', dict(traceback=first_failure,
            physical_object_constructed=state.get('physical') is not None,
            controlled_episode_started=bool(state.get('episode_started',False))))
        raise
    finally:
        close_errors = []; closed = False
        trace = state.get('trace')
        if trace is not None:
            # The recorder intentionally holds a second reference to GazeboSim.
            # Its arrays have already been saved before this outer finally.
            trace.sim = None
        physical = state.get('physical')
        workspace = state.get('workspace')
        if physical is None and workspace is not None:
            current = getattr(workspace,'_current',None)
            if current is not None: physical = current[1]
        if physical is not None:
            try:
                physical.close(); closed = True
            except BaseException:
                close_errors.append(traceback.format_exc())
        if workspace is not None: workspace._current = None
        write(out/'lifecycle_receipt.json',dict(physical_close_called=physical is not None,
            physical_close_succeeded=closed,trace_simulator_reference_released=trace is not None,
            workspace_current_released=workspace is not None,
            first_failure_preserved=first_failure is not None,close_errors=close_errors,
            scope='Explicit cleanup only; no additional simulation step or controller call.'))
        if close_errors and first_failure is None:
            raise RuntimeError('Physical cleanup failed; see lifecycle receipt')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--protocol', type=Path, required=True)
    ap.add_argument('--job', choices=[x['job_id'] for x in JOBS], required=True)
    ap.add_argument('--output', type=Path)
    ap.add_argument('--native', type=Path)
    ap.add_argument('--preflight-only', action='store_true')
    ap.add_argument('--run', action='store_true')
    args = ap.parse_args()
    protocol_path = args.protocol.resolve()
    protocol, job = preflight(protocol_path, args.job)
    if args.preflight_only:
        print(json.dumps(dict(passed=True, physics_run=False, job=job))); return
    if not args.run or args.output is None:
        raise ValueError('Explicit --run and fresh --output required')
    if job['variant'] != 'N':
        require_native(args.native, job, protocol_path)
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=False)
    for name in protocol['source_sha256']:
        target = out/'source'/name; target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT/name, target)
    shutil.copy2(protocol_path, out/'protocol.json')
    write(out/'registered_before_physics.json', dict(iteration='I-109', job=job,
        utc=datetime.now(timezone.utc).isoformat(), protocol_sha256=sha(protocol_path),
        native_output_policy_unchanged=job['variant'] == 'N',
        setup_scope='World generation and fixed ground contact checks precede controlled episode; their receipts are separate.',
        old_Mars_parity_claim=False))
    from spherical_wheel.gazebo.experiments import GazeboWorkspace, run_gazebo
    from spherical_wheel.offroad_control import OffroadController, OffroadParams
    import spherical_wheel.offroad_experiments as experiments
    import spherical_wheel.gazebo.experiments as gx
    fixture = fixture_module(); terrain = fixture.make_terrain(job['terrain_id']); path = fixture.make_route()
    with episode_lifecycle(out) as lifecycle:
        workspace = GazeboWorkspace(directory=out/'workspace', seed_cache=SEED_CACHE, **fixture.world_options())
        if sha(workspace.cache_path) != SEED_CACHE_SHA or not workspace.design.metadata['cache_loaded']:
            raise AssertionError('Original fingerprinted gain bank must load without rebuilding')
        identity = parent.design_identity(workspace.design)
        write(out/'runtime_before_physics.json', dict(job=job, route=path.spec(), terrain=terrain.spec(),
            world_options=fixture.world_options(), gain_cache_sha256=sha(workspace.cache_path),
            gain_bank_numeric_sha256=identity, control_dt_s=.005, physics_dt_s=.001,
            capture_s=job['capture_s'], simulator=gx.GAZEBO_VERSIONS))
        lifecycle['workspace'] = workspace
        original_plant_class = gx.GazeboPlant
        with patch.object(gx,'GazeboPlant',lambda *a,**k:construct_tracked(original_plant_class,lifecycle,*a,**k)):
            physical = workspace.plant(terrain)
        mirror = workspace.mirror()
        mesh_contract = module(BASE/'fixture/mesh_contract.py', '_i109_setup_mesh_contract')
        mesh_receipt = mesh_contract.verify_generated_mesh(job['terrain_id'], physical.world_info)
        actual_mesh = Path(physical.world_info['mesh'])
        if sha(actual_mesh) != protocol['validated_mesh_sha256'][job['terrain_id']]:
            raise AssertionError('Physical terrain OBJ differs from its statically validated fixture')
        write(out/'ground_verification_before_episode.json', dict(ground_kind=physical.ground_kind,
            world_info=physical.world_info, ground_check=physical.ground_check,
            actual_mesh_sha256=sha(actual_mesh), matches_validated_physical_mesh=True,
            canonical_mesh_contract=mesh_receipt,
            scope='Fixed pre-episode setup collision/geometry checks, not controlled trajectory episodes.'))
        config_sha = capacity.apply_operating_cap(workspace, physical, mirror, .6)
        capacity.verify_operating_cap(workspace, physical, mirror, .6, config_sha)
        write(out/'capacity_before_controller.json', dict(design_bounds=workspace.design.designer.bounds,
            physical_bounds=physical.bounds, mirror_bounds=mirror.bounds, config_sha256=config_sha,
            gain_bank_numeric_sha256=identity))
        trace_module = module(HELPER, '_i109_immutable_substep_trace')
        trace = trace_module.SubstepTrace(physical, start_s=0., end_s=SETTINGS['duration_s'])
        lifecycle['trace'] = trace
        rows, truths = [], []; counts = dict(commands=0, estimator=0, observer=0, preview=0)
        adapter = None; feature_rows = []; begun = time.monotonic()
        native_command = OffroadController.command; native_measure = experiments.measure_contact

        def measured(plant):
            value = native_measure(plant); truths.append(parent.truth_row(plant, value)); return value

        def command(controller, xy, velocity, acceleration):
            nonlocal adapter
            assert controller.plant is mirror and mirror.ground is None and mirror.terrain is None
            assert mirror.data.ncon == 0 and controller.design is workspace.design
            np.testing.assert_array_equal(mirror.data.qpos, physical.data.qpos)
            np.testing.assert_array_equal(mirror.data.qvel, physical.data.qvel)
            np.testing.assert_array_equal(mirror.last_input, physical.last_input)
            assert mirror.data.time == physical.data.time
            if adapter is None and job['variant'] != 'N':
                impl = module(BASE/'feature/adapter.py', '_i109_candidate_adapter')
                adapter = impl.FeatureAdapter(controller)
            previous = mirror.last_input.copy(); nominal = controller.nominal_joints.copy()
            calls = dict(estimator=0, observer=0, preview=0)
            observed_methods = {name: getattr(obj, method) for name, obj, method in
                                [('estimator',controller.estimator,'update'),
                                 ('observer',controller.observer,'update'),
                                 ('preview',controller.synchronizer,'preview')]}
            def counted(name):
                def invoke(*a, **k):
                    calls[name] += 1; return observed_methods[name](*a, **k)
                return invoke
            with ExitStack() as guards:
                for name in parent.GUARDS: guards.enter_context(patch(name, parent.forbidden))
                guards.enter_context(patch.object(physical, 'contact_records', parent.forbidden))
                for name in ('height','heights_at','normal_at','closest_point','evaluate','_plane'):
                    if hasattr(terrain,name): guards.enter_context(patch.object(terrain,name,parent.forbidden))
                guards.enter_context(patch.object(controller.estimator,'update',counted('estimator')))
                guards.enter_context(patch.object(controller.observer,'update',counted('observer')))
                guards.enter_context(patch.object(controller.synchronizer,'preview',counted('preview')))
                with adapter.command_context(np.asarray(velocity)) if adapter else nullcontext():
                    applied, info = native_command(controller, xy, velocity, acceleration)
                if adapter: applied, info, feature = adapter.finish(applied, info)
                else: feature = dict(enabled=False, active=False)
                parent.assert_native_feedback(controller, info, xy, acceleration)
                temp = dict(feature=feature, applied_command=np.asarray(applied).copy(),
                            candidate_declared_boundary_verified=False, _adapter=adapter)
                if adapter: old.validate_candidate_boundary(controller, info, xy, acceleration, temp)
            assert calls == dict(estimator=1, observer=1, preview=1)
            requested = np.asarray(info['requested']).copy(); applied = np.asarray(applied).copy()
            np.testing.assert_array_equal(applied, np.clip(requested, -mirror.bounds, mirror.bounds))
            row = dict(time_s=float(mirror.data.time), exact_qpos=mirror.data.qpos.copy(),
                exact_qvel=mirror.data.qvel.copy(), exact_applied=applied,
                exact_previous_applied=previous, exact_requested=requested,
                exact_nominal_joints_before=nominal, exact_reference_xy=np.asarray(xy).copy(),
                exact_reference_velocity_m_s=np.asarray(velocity).copy(),
                exact_reference_acceleration_m_s2=np.asarray(acceleration).copy(),
                exact_observer_wrench=np.r_[controller.observer.wrench()],
                exact_observer_generalized=controller.observer.generalized.copy(),
                exact_observer_interval_mean=controller.observer.interval_mean.copy(),
                exact_estimated_normal=np.asarray(info['estimate']['normal']).copy(),
                exact_effective_phase_rad=float(info['effective_phase_rad']),
                exact_drive_fade=float(info['drive_fade']), native_observer_update_count=calls['observer'],
                native_feedback_boundary_verified=True, declared_output_boundary_verified=True,
                original_native_output_policy_unchanged=job['variant']=='N',
                mirror_previous_applied_matches_physical=True, no_truth_or_terrain_read_during_command=True,
                exact_heading_reference_rad=float(controller.heading_reference),
                exact_heading_error_rad=float(info['heading_error_rad']))
            row.update({'exact_'+key: np.asarray(info[key]).copy() for key in parent.INFO_FIELDS})
            rows.append(row)
            target = next((x for x in controller._sync['targets'] if x['name']=='belt_B'), None)
            feature_rows.append(dict(time_s=row['time_s'],variant=job['variant'],feature=feature,
                applied_command=applied.copy(), requested_command=requested.copy(),
                native_original_boundary_verified=True, candidate_declared_boundary_verified=bool(adapter),
                native_preview_B=target,
                raw_native_reference_quat=controller.reference_attitude(info['estimate']['normal'],acceleration).copy(),
                used_reference_qpos=np.asarray(info['reference_qpos']).copy(),
                used_reference_quat=np.asarray(info['reference_quat']).copy(),
                feedback_reference_qvel=np.asarray(info['feedback_reference_qvel']).copy()))
            for name in calls: counts[name] += calls[name]
            counts['commands'] += 1
            if len(rows)%400 == 0:
                print(json.dumps(dict(job=job['job_id'],time_s=row['time_s'],elapsed_s=time.monotonic()-begun)),flush=True)
            return applied, info

        log = summary = None
        try:
            lifecycle['episode_started'] = True
            with trace.instrument(), patch.object(OffroadController,'command',command), patch.object(experiments,'measure_contact',measured):
                log, summary = run_gazebo(workspace,terrain,path,OffroadParams(**SETTINGS['parameters']),
                    phase=job['phase_rad'],yaw_deg=job['yaw_deg'],duration_s=SETTINGS['duration_s'],
                    balanced_lean=True,settle_s=SETTINGS['goal_hold_s'],record_diagnostics=True)
        except BaseException:
            write(out/'runner_failure.json',dict(traceback=traceback.format_exc(),counts=counts)); raise
        finally:
            capture = trace.save(out/'substeps.npz'); write(out/'capture_receipt.json',capture)
            with (out/'feature_rows.jsonl').open('x') as f:
                for row in feature_rows: f.write(json.dumps(safe(row),sort_keys=True,allow_nan=False)+'\n')
        if not (len(rows)==len(truths)==len(log['time_s'])):
            raise AssertionError('Command/truth/log clocks disagree')
        precision = {key:np.asarray([row[key] for row in rows]) for key in rows[0]}
        precision.update({key:np.asarray([row[key] for row in truths]) for key in truths[0]})
        precision['command_held_after_row'] = np.arange(len(rows)) < len(rows)-1
        np.savez_compressed(out/'precision.npz',**precision)
        summary['simple_terrain_experiment'] = dict(iteration='I-109',job=job,
            native_output_policy_unchanged=job['variant']=='N', old_Mars_parity_claim=False,
            source_boundary=SETTINGS['source_of_contacts'], no_default_change=True)
        experiments.save_run(out,log,summary,terrain)
        integrity = inspect_precision(out/'precision.npz')
        assert counts == dict(commands=integrity['rows'],estimator=integrity['rows'],observer=integrity['rows'],preview=integrity['rows'])
        assert capture['metadata']['failed_holds']==0
        assert capture['substep_rows']==5*capture['metadata']['completed_holds']
        if integrity['physical_horizon_reached']: assert capture['substep_rows']==32500
        proof = None
        if job['variant'] != 'N':
            proof = initial_pair_proof(args.native/'precision.npz',out/'precision.npz')
            write(out/'initial_pair_receipt.json',proof)
            if not proof['passed']: raise AssertionError('Same-fixture N/S0 initial state/observer differs')
        capacity.verify_operating_cap(workspace,physical,mirror,.6,config_sha)
        if parent.design_identity(workspace.design) != identity:
            raise AssertionError('Original numerical gain bank changed')
        preflight(protocol_path,job['job_id'])
        write(out/'outcome.json',dict(iteration='I-109',job_id=job['job_id'],variant=job['variant'],job=job,
            recording_saved=True,integrity_passed=True,physical_horizon_reached=integrity['physical_horizon_reached'],
            actual_end_s=integrity['end_s'],precision_rows=integrity['rows'],precision_fields=integrity['fields'],
            physical_failure=summary.get('failure'),initial_pair_exact=proof['passed'] if proof else None,
            source_inputs_unchanged=True,native_output_policy_unchanged=job['variant']=='N',
            protocol_sha256=sha(protocol_path),completion_is_not_acceptance=True,no_default_change=True))
        write(out/'artifact_manifest.json',dict(files={str(p.relative_to(out)):dict(bytes=p.stat().st_size,sha256=sha(p))
            for p in sorted(out.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}))
        print(json.dumps(safe(dict(job=job['job_id'],recording_saved=True,integrity_passed=True,
            physical_horizon_reached=integrity['physical_horizon_reached'],rows=integrity['rows'],
            physical_failure=summary.get('failure')))),flush=True)


if __name__ == '__main__':
    main()
