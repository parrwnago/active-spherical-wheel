"""I114 independent route/state/input/integrity and fixed-gate verification."""
from pathlib import Path
import argparse, hashlib, json, sys
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'evaluation'))
sys.path.insert(0, str(HERE))
import common as io
from reference_math import Reference
from nearest import distances
ROOT, BASE = io.ROOT, io.BASE
REG = HERE / 'registered_stage01/registration.json'
math = io.module(ROOT / 'results/baseline_demonstration_suite_20261129/verification/math_checks.py', 'i114_independent_saved_math')

def register():
    io.snapshot(REG, io.registered_sources(), 'Independent closed-form per-leg nativePolyline cruise law, explicit outgoingleg tangent atstationarycorners/finalheldlastdirection; no importedfixture referencearithmetic. Exactwaypointsegmentdistance with independently certifiedKDcandidateballs/cross-endclamp arithmetic. Quaternion-vector/worldangularnorm, original12gates/fullplannedcoverage. Metadata .3templates/originalfingerprint versus.6live checked separately.',inputs=io.consumer_inputs())

def signals(p, d):
    t, q, v = p['time_s'], p['exact_qpos'], p['exact_qvel']
    ref = Reference(d['route_spec'])
    result = ref.at(t)
    line = np.asarray(d['route_spec']['waypoints'],float)
    error = q[:, :2]-result['reference_xy']
    tangent = result['reference_tangent']
    up = math.rotate(q[:, 3:7], [0., 0., 1.])
    target = math.rotate(p['exact_reference_quat'], [0., 0., 1.])
    angular = math.rotate(q[:, 3:7], v[:, 3:6])
    acc = np.full(len(t), np.nan)
    if len(t) > 10:
        acc[10:] = np.sqrt(np.sum((v[10:, :3]-v[:-10, :3])**2, axis=1))/.05
    own = math.angle_degrees(up, target)
    cross = error[:, 1]*tangent[:, 0]-error[:, 0]*tangent[:, 1]
    along = np.sum(error*tangent, axis=1)
    goal = ref.at(np.array([d['moving_end_s']]))['reference_xy'][0]
    result.update(time_s=t, xy=q[:, :2], path_xy=line, timed_error_m=np.sqrt(np.sum(error*error, axis=1)),
                  geometric_error_m=distances(q[:, :2], line),
                  goal_distance_m=np.sqrt(np.sum((q[:, :2]-goal)**2, axis=1)),
                  xy_speed_m_s=np.hypot(v[:, 0], v[:, 1]),
                  timed_velocity_residual_m_s=np.sqrt(np.sum((v[:, :2]-result['reference_velocity_m_s'])**2, axis=1)),
                  native_up_error_deg=own, saved_N_up_error_deg=own,
                  absolute_tilt_deg=math.angle_degrees(up, np.broadcast_to([0., 0., 1.], up.shape)),
                  total_angular_speed_rad_s=np.sqrt(np.sum(angular*angular, axis=1)),
                  world_z_speed_abs_rad_s=abs(angular[:, 2]), acceleration_50ms_3d_m_s2=acc,
                  signed_cross_m=cross, signed_along_clock_m=along, abs_signed_cross_m=abs(cross), abs_signed_along_clock_m=abs(along))
    return result

def metadata(case, p, held, s, d):
    read = lambda name: json.loads((case / name).read_text())
    outcome, runtime, capacity = read('outcome.json'), read('runtime_before_physics.json'), read('capacity_before_controller.json')
    ground, life = read('ground_verification_before_episode.json'), read('lifecycle_receipt.json')
    observed = json.loads((case.parent / 'processes' / case.name / 'observed_exit.json').read_text())
    t, n = p['time_s'], len(p['time_s'])
    exact = lambda a, b: np.asarray(a).shape == np.asarray(b).shape and np.asarray(a).dtype == np.asarray(b).dtype and np.asarray(a).tobytes() == np.asarray(b).tobytes()
    bounds = np.broadcast_to(d['actuation']['operating'], (n, 5))
    fields = io.arrays(ROOT / 'results/baseline_demonstration_suite_20261129/campaign/mars_straight_N/precision.npz')
    checks = dict(original50field_names=set(p) == set(fields) and len(p) == 50,
                  actual_observed_exit_zero=observed['actual_observed_exit_code'] == 0,
                  closed_native_outcome=outcome['iteration'] == 'I-114' and all(outcome.get(k) for k in ['recording_saved', 'integrity_passed', 'source_inputs_unchanged', 'native_output_policy_unchanged', 'completion_is_not_acceptance', 'no_default_change']),
                  declared_case=outcome['job_id'] == case.name == 'mars_long_N',
                  unit_quaternion=bool(np.all(abs(np.linalg.norm(p['exact_qpos'][:, 3:7], axis=1)-1) < 1e-6)),
                  finite_state_inputs=all(np.isfinite(p[key]).all() for key in ['time_s','exact_qpos','exact_qvel','exact_requested','exact_applied','exact_previous_applied','exact_observer_generalized','exact_observer_interval_mean','exact_observer_wrench']),
                  contiguous_clock=bool(abs(t[0]) < 1e-8 and np.all(abs(np.diff(t)-.005) < 1e-8) and t[-1] <= d['end_s']+1e-8),
                  input_bounds=exact(p['exact_input_bounds'], bounds),
                  actual_clip=exact(p['exact_applied'], np.clip(p['exact_requested'], -bounds, bounds)),
                  previous_input=exact(p['exact_previous_applied'][1:], p['exact_applied'][:-1]),
                  terminal_unheld=exact(p['command_held_after_row'], np.arange(n) < n-1),
                  truth_clock=exact(t, p['truth_time_s']),
                  actual_held_input=exact(held['actual_applied'], p['exact_applied'][:-1]) and len(held['start_time_s']) == n-1 and np.allclose(held['start_time_s'], t[:-1], atol=1e-8, rtol=0) and np.allclose(held['end_time_s'], t[1:], atol=1e-8, rtol=0),
                  lifecycle_closed=life['physical_close_called'] and life['physical_close_succeeded'] and life['workspace_current_released'] and not life['close_errors'],
                  one_observer_update=bool(np.all(p['native_observer_update_count'] == 1)),
                  free_heading=not np.any(p['exact_heading_command']),
                  design_operating_limits_distinct=capacity['design_bounds'] == d['actuation']['design'] and capacity['physical_bounds'] == capacity['mirror_bounds'] == d['actuation']['operating'],
                  original_gain_cache=io.bind(case / 'workspace/flat/control_schedule.npz')['sha256'] == runtime['gain_cache_sha256'] == d['gain_cache_sha256'],
                  gain_numeric_identity=runtime['gain_bank_numeric_sha256'] == capacity['gain_bank_numeric_sha256'] == d['gain_bank_numeric_sha256'],
                  native_mars_geometry=ground['geometry_contract'].get('passed') is True and ground['world_info']['ground'] == 'marsyard2021' and ground['world_info']['features'] == ['lava','rocks_big','rocks_medium'])
    protocol = read('protocol.json')
    checks['protocol_hash'] = outcome['protocol_sha256'] == io.bind(case / 'protocol.json')['sha256']
    checks['native_parameters'] = protocol['runner_settings']['parameters'] == {'mode': 'hardware', 'rolling_allocation': 'least_squares', 'track_contact_point': False}
    checks['record_schema_receipt'] = outcome['precision_rows'] == n and outcome['precision_fields'] == 50
    for name in ['flat', 'mirror', 'gazebo/mirror']:
        config = read('workspace/' + name + '/model_config.json')
        fingerprint = hashlib.sha256(json.dumps(config, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()
        checks['original_template_' + name.replace('/', '_')] = config['actuation']['belt_speed_limit_m_s'] == .3 and config['actuation']['torque_limits_Nm'] == [1.5,.6,.6] and fingerprint == capacity['config_sha256']
    mesh = Path(ground['world_info']['dem_mesh'])
    checks['physical_dem_hash'] = io.bind(mesh)['sha256'] == d['physical_dem_sha256']
    for flag in ['native_feedback_boundary_verified','declared_output_boundary_verified','original_native_output_policy_unchanged','no_truth_or_terrain_read_during_command','mirror_previous_applied_matches_physical']:
        checks[flag] = bool(np.all(p[flag]))
    for raw, expected in [('exact_reference_xy','reference_xy'),('exact_reference_velocity_m_s','reference_velocity_m_s'),('exact_reference_acceleration_m_s2','reference_acceleration_m_s2')]:
        checks['independent_' + raw] = bool(np.allclose(p[raw], s[expected], atol=1e-9, rtol=0))
    lqr = -np.einsum('nij,nj->ni', p['exact_feedback_gain'], p['exact_error'])
    command = sum(p['exact_' + name] for name in ['equilibrium_command','rolling_feedforward','support_command','lqr_command','transition_command_delta','heading_command','fade_command_delta'])
    checks['native_lqr_ledger'] = bool(np.allclose(lqr, p['exact_lqr_command'], atol=1e-11, rtol=0))
    checks['total_command_ledger'] = bool(np.allclose(command, p['exact_requested'], atol=1e-11, rtol=0))
    checks['clip_delta'] = bool(np.allclose(p['exact_requested']+p['exact_clipping_command_delta'], p['exact_applied'], atol=1e-11, rtol=0))
    checks['full_body_world_angular_norm'] = bool(np.allclose(s['total_angular_speed_rad_s'], np.linalg.norm(p['exact_qvel'][:, 3:6], axis=1), atol=1e-12, rtol=0))
    return checks

def run(a):
    io.verify(REG)
    d = json.loads((BASE / 'evaluation/definitions.json').read_text())
    case, out = a.case.resolve(), a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    paths = io.input_files(case) + [ROOT / 'results/baseline_demonstration_suite_20261129/campaign/mars_straight_N/precision.npz']
    inputs = {str(path.relative_to(ROOT)): io.bind(path) for path in paths}
    io.save(out / 'registered_before_arrays.json', dict(iteration='I-114', own_registration=io.bind(REG), inputs=inputs, scope='Post-record read binding, not prephysical outcome registration. No new physics; every partial/failure retained.'))
    p, held = io.arrays(case / 'precision.npz'), io.arrays(case / 'held_inputs.npz')
    s = signals(p, d)
    summary = json.loads((case / 'summary.json').read_text())
    # The proven independent gate reducer uses these route-clock fields.
    dd = dict(d, moving_duration_s={'long': d['moving_end_s']-d['start_s']}, end_s={'long': d['end_s']})
    report = math.summarize(p, s, summary, 'long', dd)
    checks = metadata(case, p, held, s, d)
    report.update(iteration='I-114', case_id=case.name, integrity=checks, evidence_valid=all(checks.values()), definitions=d,
                  no_controller_change=True, no_new_physics=True, independent_route_construction='Independent closed-form per-leg cruise, native stop-at-corner timing, exact originalwaypointsegments; no fixture/native reference import.')
    if not report['evidence_valid']:
        report['decision'] = 'INVALID_EVIDENCE'
    io.save(out / 'report.json', report)
    np.savez_compressed(out / 'signals.npz', **s)
    io.verify(REG)
    for name, expected in inputs.items():
        assert io.bind(ROOT / name) == expected, name
    io.save(out / 'artifact_manifest.json', {path.name: io.bind(path) for path in out.iterdir() if path.is_file()})
    print(json.dumps(dict(integrity=all(checks.values()), complete=report['complete_no_physical_failure'], passed=report['performance_passed'], failed=[key for key, value in checks.items() if not value])))

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--register', action='store_true')
    parser.add_argument('--case', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    register() if args.register else run(args)
