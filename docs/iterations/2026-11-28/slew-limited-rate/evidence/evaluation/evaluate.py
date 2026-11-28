"""Fixed I88 slew-limited-rate comparison; I83 recovery arithmetic stays unchanged."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import copy
import hashlib
import importlib.util
import json
import shutil
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
I83 = ROOT/'results/recovery_assessment_20261128/evaluation'


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def safe(value):
    if isinstance(value, dict): return {str(k): safe(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)): return [safe(v) for v in value]
    if isinstance(value, np.ndarray): return safe(value.tolist())
    if isinstance(value, np.generic): return safe(value.item())
    return value


def save(path, value):
    with Path(path).open('x') as stream:
        json.dump(safe(value), stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def assessment_raw(raw, native_rule_quat):
    keys = ['time_s', 'exact_qpos', 'exact_qvel', 'exact_reference_quat',
        'exact_reference_xy', 'exact_reference_velocity_m_s', 'exact_requested',
        'exact_applied', 'exact_previous_applied', 'exact_input_bounds', 'command_held_after_row']
    result = {key: raw[key] for key in keys}
    result['exact_reference_quat'] = native_rule_quat
    return result


def persistent_recovery(ledger):
    entry, tail = ledger['primary']['entry_s'], ledger['last_good_tail']
    return bool(entry is not None and tail['sustained_through_end'] and
        tail['start_s'] is not None and abs(tail['start_s']-entry) <= 1e-9 and
        ledger['primary']['first_later_bad_state_s'] is None)


def section_masks(clock_u, moving, boundaries):
    """Disjoint nominal quarters; do not select turns from actual outcomes."""
    u = np.asarray(clock_u)
    return [moving & (u >= lo) & ((u < hi) if i < len(boundaries)-2 else (u <= hi))
            for i, (lo, hi) in enumerate(zip(boundaries[:-1], boundaries[1:]))]


def decide(native, candidate, hard, nonnull, definitions):
    checks = [dict(name=k, actual=bool(v), limit=True, passed=bool(v)) for k, v in hard.items()]
    def add(name, actual, limit, passed):
        checks.append(dict(name=name, actual=actual, limit=limit, passed=bool(passed)))
    n, c = native.get('entry_s'), candidate.get('entry_s')
    latest = None if n is None else n-definitions['primary']['minimum_entry_improvement_s']
    add('primary_two_second_entry', c, latest, c is not None and latest is not None and c <= latest+1e-9)
    add('primary_uninterrupted_good_through_133', candidate.get('persistent', False), True, candidate.get('persistent', False))
    minimum = definitions['primary']['minimum_active_normalized_applied_change']
    add('nonnull_active_applied_change', nonnull, minimum, nonnull >= minimum)
    for key, (ratio, offset) in definitions['nonregression'].items():
        a, b = native.get(key), candidate.get(key)
        limit = None if a is None else ratio*a+offset
        add('nonregression_'+key, b, limit, b is not None and limit is not None and np.isfinite(b) and b <= limit+1e-12)
    a, b = native.get('terminal_world_z_abs_peak_rad_s'), candidate.get('terminal_world_z_abs_peak_rad_s')
    rule = definitions['terminal']['spin_gate']
    limit = None if a is None else a+max(rule['offset_rad_s'], rule['relative_extra']*a)
    add('terminal_world_z_spin_nonregression', b, limit,
        b is not None and limit is not None and np.isfinite(b) and b <= limit+1e-12)
    for i in range(len(definitions['turn_sections']['nominal_u_boundaries'])-1):
        nsec = native.get('sections', [{}]*4)[i]
        csec = candidate.get('sections', [{}]*4)[i]
        for key, rule in definitions['turn_sections']['gates'].items():
            a, b = nsec.get(key), csec.get(key)
            if a is None:
                limit = None
            elif 'relative_extra' in rule:
                limit = a+max(rule['offset'], rule['relative_extra']*a)
            else:
                limit = rule['ratio']*a+rule['offset']
            add('section'+str(i)+'_'+key, b, limit,
                b is not None and limit is not None and np.isfinite(b) and b <= limit+1e-12)
    for i in range(5):
        a, b = native.get('clipping_each_s', [None]*5)[i], candidate.get('clipping_each_s', [None]*5)[i]
        limit = None if a is None else a+definitions['clipping']['each_channel_extra_seconds_max']
        add('clipping_channel'+str(i), b, limit, b is not None and limit is not None and b <= limit+1e-12)
    a, b = native.get('clipping_any_s'), candidate.get('clipping_any_s')
    limit = None if a is None else a+definitions['clipping']['any_channel_extra_seconds_max']
    add('clipping_any', b, limit, b is not None and limit is not None and b <= limit+1e-12)
    passed = all(row['passed'] for row in checks)
    return dict(status='ACCEPT_SINGLE_CASE_ONLY' if passed else 'STOP_CANDIDATE',
        passed=passed, checks=checks, automatic_adoption=False, no_tuning_or_retry=True)


def window(t, limits):
    return (t >= limits[0]-1e-9) & (t <= limits[1]+1e-9)


def terminal_summary(raw, signals, definitions):
    """Prospective131–133s statistics; full settling remains separate."""
    rules = definitions['terminal']
    selected = window(signals['time_s'], rules['window_s'])
    count = int(selected.sum())
    if count != rules['expected_samples']:
        return dict(complete=False, samples=count, strict_four_condition_settled=False), {}
    t = signals['time_s'][selected]
    if not np.all(abs(np.diff(t)-definitions['dt_s']) <= 1e-9):
        raise AssertionError('Terminal samples need the complete native5ms grid')
    values = dict(goal_error_m=np.linalg.norm(raw['exact_qpos'][selected, :2]-raw['exact_reference_xy'][selected], axis=1),
        xy_speed_m_s=signals['xy_speed_m_s'][selected], native_up_error_deg=signals['own_up_error_deg'][selected],
        world_z_rate_rad_s=signals['world_z_rate_rad_s'][selected], absolute_tilt_deg=signals['absolute_tilt_deg'][selected])
    if not all(np.isfinite(x).all() for x in values.values()):
        raise AssertionError('Terminal state signals must be finite')
    bands = {key: abs(values[key]) <= limit+rules['comparison_tolerance'] for key, limit in rules['bands'].items()}
    good = np.logical_and.reduce(list(bands.values()))
    report = dict(complete=True, samples=count, window_s=[float(t[0]), float(t[-1])],
        metrics={key: dict(maximum_abs=float(abs(x).max()), rms=float(np.sqrt(np.mean(x*x))), final=float(x[-1]))
                 for key, x in values.items()}, every_sample_each_band={key: bool(x.all()) for key, x in bands.items()},
        strict_four_condition_settled=bool(good.all()), strict_good_fraction=float(good.mean()),
        absolute_tilt_guard_all_pass=bool(np.all(values['absolute_tilt_deg'] <= rules['absolute_tilt_guard_deg']+rules['comparison_tolerance'])))
    scalars = dict(terminal_world_z_abs_peak_rad_s=report['metrics']['world_z_rate_rad_s']['maximum_abs'],
        terminal_world_z_rms_rad_s=report['metrics']['world_z_rate_rad_s']['rms'],
        terminal_xy_speed_peak_m_s=report['metrics']['xy_speed_m_s']['maximum_abs'],
        terminal_native_up_peak_deg=report['metrics']['native_up_error_deg']['maximum_abs'],
        terminal_goal_peak_m=report['metrics']['goal_error_m']['maximum_abs'])
    return report, scalars


def metrics(raw, definitions, recovery_defs, old):
    assessed, signals = old.assess(assessment_raw(raw, raw['exact_reference_quat']), recovery_defs)
    t = signals['time_s']
    moving = (t >= 3.-1e-9) & (t < 123.-1e-9)
    focus, release = window(t, definitions['focus_s']), window(t, definitions['release_s'])
    acceleration = np.full(len(t), np.nan)
    acceleration[10:] = np.linalg.norm((raw['exact_qvel'][10:, :3]-raw['exact_qvel'][:-10, :3])/.05, axis=1)
    signals['acceleration_50ms_m_s2'] = acceleration
    signals['native_rule_up_error_deg'] = signals['own_up_error_deg']
    p = assessed['recovery']['path_motion']
    result = dict(entry_s=p['primary']['entry_s'], confirmation_s=p['primary']['confirmation_s'],
        persistent=persistent_recovery(p),
        moving_timed_rms_m=float(np.sqrt(np.mean(signals['timed_position_error_m'][moving]**2))),
        moving_global_rms_m=float(np.sqrt(np.mean(signals['global_distance_m'][moving]**2))),
        moving_global_peak_m=float(signals['global_distance_m'][moving].max()),
        full_timed_peak_m=float(signals['timed_position_error_m'].max()),
        final_goal_m=assessed['whole_route']['final_goal_error_m'],
        native_rule_up_peak_deg=float(signals['own_up_error_deg'].max()),
        native_rule_up_rms_deg=float(np.sqrt(np.mean(signals['own_up_error_deg']**2))),
        absolute_tilt_peak_deg=float(signals['absolute_tilt_deg'].max()),
        xy_speed_peak_m_s=float(signals['xy_speed_m_s'].max()),
        world_z_abs_peak_rad_s=float(abs(signals['world_z_rate_rad_s']).max()),
        acceleration_50ms_peak_m_s2=float(np.nanmax(acceleration)),
        original_scale_command_step_peak=assessed['commands']['full']['original_030']['applied_steps']['maximum'],
        clipping_each_s=assessed['commands']['full']['own']['requested_clipped_each_seconds'],
        clipping_any_s=assessed['commands']['full']['own']['requested_clipped_any_seconds'])
    for prefix, mask in [('focus', focus), ('release', release)]:
        result[prefix+'_path_peak_m'] = float(signals['intended_distance_m'][mask].max())
        result[prefix+'_spatial_velocity_peak_m_s'] = float(signals['spatial_velocity_error_m_s'][mask].max())
        result[prefix+'_spatial_velocity_rms_m_s'] = float(np.sqrt(np.mean(signals['spatial_velocity_error_m_s'][mask]**2)))
        result[prefix+'_native_rule_up_peak_deg'] = float(signals['own_up_error_deg'][mask].max())
        result[prefix+'_absolute_tilt_peak_deg'] = float(signals['absolute_tilt_deg'][mask].max())
        result[prefix+'_world_z_abs_peak_rad_s'] = float(abs(signals['world_z_rate_rad_s'][mask]).max())
        result[prefix+'_acceleration_50ms_peak_m_s2'] = float(np.nanmax(acceleration[mask]))
    boundaries = definitions['turn_sections']['nominal_u_boundaries']
    result['sections'] = []
    for i, mask in enumerate(section_masks(signals['clock_u'], moving, boundaries)):
        result['sections'].append(dict(nominal_u_interval=boundaries[i:i+2], samples=int(mask.sum()),
            clock_s=[float(t[mask][0]), float(t[mask][-1])],
            global_path_peak_m=float(signals['global_distance_m'][mask].max()),
            native_rule_up_peak_deg=float(signals['own_up_error_deg'][mask].max()),
            world_z_abs_peak_rad_s=float(abs(signals['world_z_rate_rad_s'][mask]).max()),
            acceleration_50ms_peak_m_s2=float(np.nanmax(acceleration[mask]))))
    local_defs = copy.deepcopy(recovery_defs)
    local_defs['event_anchor_s'] = definitions['local_recovery']['anchor_s']
    local_defs['departure_search_end_s'] = definitions['release_s'][1]
    secondary = dict(focus=old.window_report(signals, focus, recovery_defs),
        postrelease=old.window_report(signals, release, recovery_defs),
        local_recovery={key: old.core.recovery(t, signals['good__'+key], local_defs)
                        for key in ('path_motion', 'path_full')},
        local_recovery_scope='Secondary105.53anchor; unchanged bands and inside-anchor departure classification through108. Not primary or a new acceptance criterion.',
        turning_scope=definitions['turn_sections']['scope'])
    secondary['terminal'], terminal = terminal_summary(raw, signals, definitions)
    result.update(terminal)
    return result, assessed, signals, secondary


def policy_checks(raw, sidecar, arm, definitions, rotation):
    t = raw['time_s']
    names = ['time_s', 'native_reference_quat', 'changed_reference_quat', 'rate_world_rad_s',
             'rate_body_rad_s', 'feedback_reference_qvel', 'native_feedback_reference_qvel', 'window_weight']
    if any(name not in sidecar for name in names):
        return {arm+'_policy_schema': False}
    lo, hi = definitions['active_window_s']
    outside = (t < lo-1e-9) | (t > hi+1e-9)
    angle_same = all(sidecar[key].shape == raw['exact_reference_quat'].shape and
                     sidecar[key].tobytes() == raw['exact_reference_quat'].tobytes()
                     for key in ('native_reference_quat', 'changed_reference_quat'))
    feedback, native = sidecar['feedback_reference_qvel'], sidecar['native_feedback_reference_qvel']
    other = [0, 1, 2, 6, 7, 8]
    body = np.einsum('nji,nj->ni', rotation(raw['exact_qpos'][:, 3:7]), sidecar['rate_world_rad_s'])
    bounded = np.linalg.norm(sidecar['rate_world_rad_s'], axis=1) <= np.radians(definitions['policy']['raw_rate_cap_deg_s'])+1e-12
    world = sidecar['rate_world_rad_s']
    slew = np.linalg.norm(np.diff(world, axis=0), axis=1)/np.diff(t)
    slew_limit = np.radians(definitions['policy']['final_world_rate_slew_deg_s2'])
    slew_tolerance = definitions['policy']['slew_comparison_tolerance_rad_s2']
    endpoint_outside = (t <= lo+1e-9) | (t >= hi-1e-9)
    return {arm+'_policy_schema': bool(np.array_equal(t, sidecar['time_s']) and np.isfinite(feedback).all()),
        arm+'_native_angles_unmodified': bool(angle_same),
        arm+'_feedback_export_matches_actual': bool(np.array_equal(feedback, raw['exact_feedback_reference_qvel'])),
        arm+'_nonangular_reference_unmodified': bool(np.array_equal(feedback[:, other], native[:, other])),
        arm+'_angular_reference_matches_rate': bool(np.array_equal(feedback[:, 3:6], sidecar['rate_body_rad_s'])),
        arm+'_rate_body_frame': bool(np.allclose(body, sidecar['rate_body_rad_s'], rtol=0, atol=1e-12)),
        arm+'_bounded_rate': bool(np.all(bounded)),
        arm+'_inactive_rate_zero': bool(not np.any(sidecar['rate_body_rad_s'][endpoint_outside]) and not np.any(world[endpoint_outside])),
        arm+'_world_rate_slew_bounded': bool(np.isfinite(slew).all() and np.all(slew <= slew_limit+slew_tolerance)),
        arm+'_native_rate_zero': bool(arm != 'N' or not np.any(sidecar['rate_body_rad_s']))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('runs', 'registration', 'seal', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    if out.exists(): raise FileExistsError(out)
    definitions = json.loads((HERE/'definitions.json').read_text())
    recovery_path = ROOT/definitions['recovery_definitions']
    recovery_defs = json.loads(recovery_path.read_text())
    paths = dict(source=Path(__file__).resolve(), definitions=HERE/'definitions.json', tests=HERE/'test_evaluation.py',
        registration=args.registration.resolve(), seal=args.seal.resolve(), i83_core=I83/'core.py',
        i83_wrapper=I83/'evaluate.py', i83_definitions=recovery_path,
        old_native=ROOT/'results/current_belt_capacity_20261128/campaign/runs/B060/child/campaign/runs/eight_m100_N/precision.npz')
    for key in ('report', 'signals', 'policy', 'evaluation_manifest', 'physical_seal'):
        paths['historical_'+key] = ROOT/definitions['historical'][key]
    for arm in definitions['arms']:
        paths[arm+'_precision'] = args.runs.resolve()/arm/'native/child/campaign/runs/eight_m100_N/precision.npz'
        paths[arm+'_outcome'] = args.runs.resolve()/arm/'outcome.json'
        paths[arm+'_policy'] = args.runs.resolve()/arm/'policy.npz'
    bindings = {key: dict(path=str(p.relative_to(ROOT)), bytes=p.stat().st_size, sha256=sha(p)) for key, p in paths.items()}
    registration = json.loads(paths['registration'].read_text())
    for name, expected in registration['source_sha256'].items():
        if name in {str(p.relative_to(ROOT)) for p in (paths['source'], paths['definitions'], paths['tests'], paths['i83_core'], paths['i83_wrapper'], recovery_path)}:
            assert sha(ROOT/name) == expected, name
    seal = json.loads(paths['seal'].read_text())
    base = args.seal.resolve().parent.parent
    for arm in definitions['arms']:
        for suffix in ('precision', 'policy', 'outcome'):
            p = paths[arm+'_'+suffix]
            expected = seal['files'][str(p.relative_to(base))]
            assert sha(p) == expected['sha256'] and p.stat().st_size == expected['bytes'], p
    historical_manifest = json.loads(paths['historical_evaluation_manifest'].read_text())['files']
    for key in ('report', 'signals'):
        p = paths['historical_'+key]
        value = historical_manifest[p.name]
        assert sha(p) == value['sha256'] and p.stat().st_size == value['bytes'], p
    historical_seal = json.loads(paths['historical_physical_seal'].read_text())
    hist_base = paths['historical_physical_seal'].parent.parent
    p = paths['historical_policy']
    value = historical_seal['files'][str(p.relative_to(hist_base))]
    assert sha(p) == value['sha256'] and p.stat().st_size == value['bytes'], p
    out.mkdir(parents=True)
    (out/'source').mkdir()
    for key in ('source', 'definitions', 'tests', 'i83_core', 'i83_wrapper', 'i83_definitions'):
        shutil.copyfile(paths[key], out/'source'/key)
    save(out/'registered_before_arrays.json', dict(iteration='I-88', utc=datetime.now(timezone.utc).isoformat(), files=bindings, scope=definitions['scope']))
    old = module(I83/'evaluate.py', 'i88_immutable_i83_evaluator')
    def read(path):
        with np.load(path, allow_pickle=False) as z: return {key: z[key].copy() for key in z.files}
    expected = read(paths['old_native'])
    raw = {arm: read(paths[arm+'_precision']) for arm in definitions['arms']}
    policies = {arm: read(paths[arm+'_policy']) for arm in definitions['arms']}
    historical_signals = read(paths['historical_signals'])
    historical_policy = read(paths['historical_policy'])
    historical_report = json.loads(paths['historical_report'].read_text())
    hard = dict(native_all79_bit_exact=len(expected) == 79 and set(raw['N']) == set(expected) and all(
        raw['N'][key].dtype == value.dtype and raw['N'][key].shape == value.shape and raw['N'][key].tobytes() == value.tobytes()
        for key, value in expected.items()))
    summaries, cases, signals, secondary = {}, {}, {}, {}
    for arm, recorded in raw.items():
        t = recorded['time_s']
        outcome = json.loads(paths[arm+'_outcome'].read_text())
        complete = len(t) == definitions['expected_rows'] and abs(t[0]) <= 1e-9 and abs(t[-1]-133.) <= 1e-9 and np.all(abs(np.diff(t)-.005) <= 1e-9)
        hard[arm+'_complete_finite'] = bool(complete and outcome.get('physical_failure') is None and
            np.isfinite(recorded['exact_qpos']).all() and np.isfinite(recorded['exact_qvel']).all())
        held, bounds = recorded['command_held_after_row'].astype(bool), recorded['exact_input_bounds']
        hard[arm+'_input_identity'] = bool(np.array_equal(held, np.arange(len(t)) < len(t)-1) and
            np.array_equal(recorded['exact_previous_applied'][1:], recorded['exact_applied'][:-1]) and
            np.array_equal(recorded['exact_applied'][held], np.clip(recorded['exact_requested'][held], -bounds[held], bounds[held])) and
            np.all(bounds == definitions['operating_bounds']))
        hard[arm+'_heading_off'] = bool(not np.any(recorded['exact_heading_command']))
        hard.update(policy_checks(recorded, policies[arm], arm, definitions, old.core.rotation))
        if complete:
            summaries[arm], cases[arm], signals[arm], secondary[arm] = metrics(recorded, definitions, recovery_defs, old)
            hard[arm+'_terminal_metrics_complete'] = bool(secondary[arm]['terminal']['complete'])
            np.savez_compressed(out/(arm+'_signals.npz'), **signals[arm])
        else:
            summaries[arm], cases[arm], secondary[arm] = {}, dict(partial_recording=True, actual_end_s=float(t[-1])), {}
            hard[arm+'_terminal_metrics_complete'] = False
    prefix = raw['N']['time_s'] <= definitions['active_window_s'][0]+1e-9
    prefix_count = int(prefix.sum())
    candidate = raw['S']
    hard['candidate_exact_prefix_all79'] = bool(len(candidate['time_s']) >= prefix_count and all(
        candidate[key].dtype == raw['N'][key].dtype and candidate[key][:prefix_count].tobytes() == raw['N'][key][:prefix_count].tobytes()
        for key in expected))
    equal_length = len(candidate['time_s']) == len(raw['N']['time_s'])
    changed = np.flatnonzero(np.any(candidate['exact_applied'] != raw['N']['exact_applied'], axis=1)) if equal_length else []
    first_changed = int(changed[0]) if len(changed) else len(raw['N']['time_s'])-1
    state_keys = ['exact_qpos', 'exact_qvel', 'exact_observer_wrench', 'exact_observer_generalized',
        'exact_observer_interval_mean', 'exact_previous_applied', 'exact_estimated_normal',
        'exact_estimated_support_loads_N', 'exact_estimated_contact_point_m'] + [key for key in expected if key.startswith('truth_')]
    hard['candidate_measurement_history_through_first_applied_change'] = bool(equal_length and all(
        candidate[key][:first_changed+1].tobytes() == raw['N'][key][:first_changed+1].tobytes() for key in state_keys))
    active = window(raw['N']['time_s'], definitions['active_window_s'])
    delta = np.linalg.norm((candidate['exact_applied']-raw['N']['exact_applied'])/np.asarray(definitions['operating_bounds']), axis=1) if equal_length else np.zeros(len(active))
    nonnull = float(delta[active].max()) if active.any() else 0.
    decision = decide(summaries['N'], summaries['S'], hard, nonnull, definitions)
    save(out/'report.json', dict(iteration='I-88', definitions=definitions, decision=decision, hard_checks=hard,
        metrics=summaries, cases=cases, secondary=secondary,
        historical=dict(iteration='I-87', arm='R', scope=definitions['historical']['scope'],
            metrics=historical_report['metrics']['R'], original_decision=historical_report['decision']['status'],
            historical_decision_unchanged=True, no_new_third_physical_run=True),
        rate_diagnostics={arm: dict(final_world_rate_peak_rad_s=float(np.linalg.norm(policy['rate_world_rad_s'], axis=1).max()),
            final_world_slew_peak_rad_s2=float((np.linalg.norm(np.diff(policy['rate_world_rad_s'], axis=0), axis=1)/np.diff(policy['time_s'])).max()),
            final_current_up_spin_peak_rad_s=float(abs(np.sum(policy['rate_world_rad_s']*policy['desired_up_world'], axis=1)).max()))
            for arm, policy in policies.items()},
        active_applied_normalized_difference_peak=nonnull,
        first_changed_applied_time_s=None if not len(changed) else float(raw['N']['time_s'][first_changed]),
        native_target_angle_rule_unchanged=True, same_clock_N_attitude_not_used=True,
        no_new_physics=True, no_automatic_adoption=True, no_broader_route_claim=True))
    plot(signals, policies, decision, definitions, out, historical_signals, historical_policy)
    assert all(sha(paths[key]) == value['sha256'] for key, value in bindings.items())
    save(out/'artifact_manifest.json', dict(iteration='I-88', files={str(p.relative_to(out)):
        dict(bytes=p.stat().st_size, sha256=sha(p)) for p in sorted(out.rglob('*')) if p.is_file()}))
    print(json.dumps(dict(status=decision['status'], checks=len(decision['checks']),
        failed=[row['name'] for row in decision['checks'] if not row['passed']])), flush=True)


def plot(signals, policies, decision, definitions, out, historical_signals, historical_policy):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    figures = []
    for limits, suffix in [([100.5, 133.], 'comparison'), ([104.9, 108.], 'local_response')]:
        fig, axes = plt.subplots(6, 1, figsize=(12, 14), sharex=True)
        curves = [('R historical I-87', historical_signals, historical_policy, '--', '0.55')]
        curves += [(arm+' fresh I-88', s, policies[arm], '-', {'N':'C0', 'S':'C2'}[arm]) for arm, s in signals.items()]
        for arm, s, policy, style, color in curves:
            mask = window(s['time_s'], limits)
            t = s['time_s'][mask]
            for ax, key, scale in zip(axes[:4], ['intended_distance_m', 'spatial_velocity_error_m_s',
                'native_rule_up_error_deg', 'world_z_rate_rad_s'], [1000, 1000, 1., 180/np.pi]):
                ax.plot(t, scale*abs(s[key][mask]), label=arm, ls=style, c=color)
            axes[4].plot(t, np.degrees(np.linalg.norm(policy['rate_world_rad_s'][mask], axis=1)), label=arm, ls=style, c=color)
            slew = np.r_[0., np.linalg.norm(np.diff(policy['rate_world_rad_s'], axis=0), axis=1)/np.diff(policy['time_s'])]
            axes[5].plot(t, np.degrees(slew[mask]), label=arm, ls=style, c=color)
        for ax, bound, label in zip(axes, [20., 20., 2., .05*180/np.pi, 60., 150.],
            ['Intended path distance (mm)', 'Spatial velocity residual (mm/s)', 'Native desired-up error (deg)',
             'Absolute world-z spin (deg/s)', 'Final angular-rate norm (deg/s)', 'Final world-rate slew (deg/s²)']):
            ax.axhline(bound, ls='--', c='gray')
            ax.axvspan(*definitions['active_window_s'], alpha=.07)
            ax.set_ylabel(label)
            ax.grid(alpha=.2)
            ax.legend()
        axes[-1].set_xlabel('Recorded physical time (s)')
        fig.suptitle('I-88 slew-limited RATE ablation: '+decision['status']+'\nFresh N/S: same0.60m/s caps, native angle unchanged. Dashed R: historical rejected I-87, not a new run.')
        fig.tight_layout(rect=(0, 0, 1, .94))
        fig.savefig(out/(suffix+'.png'), dpi=140)
        figures.append(fig)
    with PdfPages(out/'comparison.pdf') as pdf:
        for fig in figures: pdf.savefig(fig)
    for fig in figures: plt.close(fig)


if __name__ == '__main__':
    main()
