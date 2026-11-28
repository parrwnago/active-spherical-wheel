"""Independent I89 recorded-state force, prefix and holding-only audit.

MuJoCo supplies kinematics only. No controller, observer, contact estimator
or dynamics step is executed. Force*dt is sampled quadrature, not an exact
export of internal solver impulse.
"""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import importlib.util
import json
import shutil
import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parents[3]
BASE = Path(__file__).resolve().parents[1]
LEGACY = ROOT/'results/baseline_recovery_trace_20261128/verification/verify_trace.py'
MATH = ROOT/'results/recovery_assessment_20261128/verification/independent.py'
RD = ROOT/'results/recovery_assessment_20261128/protocol/definitions.json'
OLD = ROOT/'results/current_belt_capacity_20261128/campaign/runs/B060/child/campaign/runs/eight_m100_N/precision.npz'
OLD_TRACE = ROOT/'results/baseline_recovery_trace_20261128/campaign/native106p5_stage01/substeps.npz'
MODEL = ROOT/'results/current_belt_capacity_20261128/campaign/runs/B060/child/campaign/_workspaces/eight_m100_N/mirror/model.xml'
CONFIG = MODEL.parent/'model_config.json'
ARMS = ('N', 'H')
START_TICK, END_TICK = 21107, 21127
WINDOWS = dict(kick=(105.520, 105.530), active=(105.535, 105.635),
               release=(105.635, 106.), tail=(106., 106.3),
               focus=(105.4, 106.1), whole_trace=(105., 106.3))
TOL = 1e-9
TAG_FAMILY = np.array([0, 1, 2, 3, 0, 1, -1])


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def clean(v):
    if isinstance(v, dict): return {str(k): clean(x) for k, x in v.items()}
    if isinstance(v, (tuple, list)): return [clean(x) for x in v]
    if isinstance(v, np.ndarray): return clean(v.tolist())
    if isinstance(v, np.generic): return clean(v.item())
    if isinstance(v, float) and not np.isfinite(v): return None
    return v


def save(p, value):
    with Path(p).open('x') as f:
        json.dump(clean(value), f, indent=2, sort_keys=True, allow_nan=False); f.write('\n')


def arrays(p):
    with np.load(p, allow_pickle=False) as z: return {k: z[k].copy() for k in z.files}


def module(p, name):
    spec = importlib.util.spec_from_file_location(name, p)
    value = importlib.util.module_from_spec(spec); spec.loader.exec_module(value); return value


def exact(a, b): return a.dtype == b.dtype and a.shape == b.shape and a.tobytes() == b.tobytes()


def holding_rows(ticks, native, arm):
    """Only the20 emitted support contributions are held; endpoint is native."""
    ticks = np.asarray(ticks)
    active = (ticks >= START_TICK) & (ticks < END_TICK)
    entry = np.flatnonzero(ticks == START_TICK)
    assert len(entry) == 1 and arm in ARMS
    used = np.asarray(native).copy()
    if arm == 'H': used[active] = native[entry[0]]
    return used, active


def window_ids(t, lo, hi):
    """Completed solves (lo,hi]; endpoint command acts after the endpoint state."""
    return np.flatnonzero((np.asarray(t) > lo+1e-9) & (np.asarray(t) <= hi+1e-9))


def row_at(t, wanted):
    i = int(np.argmin(abs(np.asarray(t)-wanted)))
    assert abs(float(t[i])-wanted) <= 1e-8, (wanted, t[i])
    return i


def support_formula(q, normal, loads, mass, radius, legacy):
    body = legacy.rotation(q[3:7]); angle = float(q[7])
    carrier = body@np.array([[np.cos(angle), 0., np.sin(angle)], [0., 1., 0.], [-np.sin(angle), 0., np.cos(angle)]])
    lever = mass*9.81*radius
    result = np.zeros(5)
    result[0] = lever*np.cross(body[:, 1], normal)[2]
    if np.sum(loads) > 1e-6:
        shell = lever*np.cross(carrier[:, 0], normal)[2]
        result[1:3] = shell*np.asarray(loads[:2])/np.sum(loads)
    return result


def force_reduce(rows, root):
    rows = np.asarray(rows, float).reshape(-1, 16)
    tags = rows[:, 0].astype(int)
    assert np.array_equal(tags, rows[:, 0]) and np.all((tags >= 0) & (tags <= 6))
    force = rows[:, 7:10]; normal = np.einsum('ni,ni->n', rows[:, 4:7], force)
    admitted = rows[:, 12] >= .5
    native = admitted & ((rows[:, 10] > 0.) | (normal > 0.))
    positive = admitted & (normal > 1e-9); family = TAG_FAMILY[tags]
    return dict(force_all=force.sum(axis=0), force_admitted=force[admitted].sum(axis=0),
        force_native=force[native].sum(axis=0), force_rejected=force[~admitted].sum(axis=0),
        force_family=np.array([force[family == k].sum(axis=0) for k in range(4)]),
        force_body=force[tags == 6].sum(axis=0),
        moment_all=np.cross(rows[:, 1:4]-root, force).sum(axis=0),
        pressure_family=np.array([normal[positive & (family == k)].sum() for k in range(4)]),
        pressure_normal_sum=(normal[positive, None]*rows[positive, 4:7]).sum(axis=0))


def holding_audit(p, h, arm, mass, radius, legacy):
    t = p['time_s']; ticks = np.rint(t/.005).astype(int)
    assert np.max(abs(ticks*.005-t)) < 1e-8
    active = (ticks >= START_TICK) & (ticks < END_TICK)
    entry, endpoint = row_at(t, 105.535), row_at(t, 105.635)
    assert active.sum() == 20 and ticks[entry] == START_TICK and not active[endpoint]
    for a, b in [('time_s', 'time_s'), ('raw_qpos', 'exact_qpos'), ('raw_qvel', 'exact_qvel'),
                 ('applied', 'exact_applied'), ('requested', 'exact_requested'),
                 ('used_support_command', 'exact_support_command'),
                 ('native_reference_quat', 'exact_reference_quat'),
                 ('native_reference_qvel', 'exact_reference_qvel'),
                 ('feedback_reference_qvel', 'exact_feedback_reference_qvel'),
                 ('estimated_normal', 'exact_estimated_normal'), ('feedback_gain', 'exact_feedback_gain'), ('error', 'exact_error')]:
        assert exact(h[a], p[b]), (arm, a, b)
    assert h['arguments_unchanged'].all()
    expected_native = np.array([support_formula(q, normal, load, mass, radius, legacy)
        for q, normal, load in zip(p['exact_qpos'], h['support_input_normal'], h['support_input_loads_N'])])
    formula_error = float(np.max(abs(expected_native-h['native_support_command'])))
    assert formula_error < 1e-10, (arm, formula_error)
    anchor = h['native_support_command'][entry]
    assert np.linalg.norm(anchor[:3]) > .01
    expected, _ = holding_rows(ticks, h['native_support_command'], arm)
    assert exact(expected, h['used_support_command']), arm
    np.testing.assert_allclose(h['holding_delta'], expected-h['native_support_command'], rtol=0, atol=1e-14)
    assert not h['holding_delta'][~active].any()
    assert exact(h['used_support_command'][entry], h['native_support_command'][entry])
    assert exact(h['used_support_command'][endpoint], h['native_support_command'][endpoint])
    assert np.array_equal(h['anchor_support_command'][entry:], np.tile(anchor, (len(t)-entry, 1)))
    assert not h['anchor_support_command'][:entry].any()
    assert np.array_equal(h['hold_active'], active if arm == 'H' else np.zeros(len(t), bool))
    assert np.array_equal(h['logical_tick'], ticks)
    assert np.array_equal(np.flatnonzero(h['anchor_captured']), [entry])
    # This experiment adds no angular-rate reference and leaves rolling references native.
    assert not p['exact_reference_qvel'][:, 3:6].any()
    assert not p['exact_feedback_reference_qvel'][:, 3:6].any()
    ledger = sum(p[k] for k in ('exact_equilibrium_command', 'exact_rolling_feedforward', 'exact_support_command',
        'exact_lqr_command', 'exact_transition_command_delta', 'exact_heading_command', 'exact_fade_command_delta'))
    request_error = float(np.max(abs(ledger-p['exact_requested'])))
    lqr_error = float(np.max(abs(-np.einsum('nij,nj->ni', p['exact_feedback_gain'], p['exact_error'])-p['exact_lqr_command'])))
    assert max(request_error, lqr_error) < 1e-10
    assert exact(p['exact_applied'], np.clip(p['exact_requested'], -p['exact_input_bounds'], p['exact_input_bounds']))
    return dict(native_support_formula_max_error=formula_error, actual_support_matches_policy=True,
        entry_no_step=True, native_release=True, original_target_and_velocity_references=True,
        active_command_rows=int(active.sum()), anchor_support_command=anchor,
        request_ledger_max_error=request_error, lqr_ledger_max_error=lqr_error,
        support_term_stage='Actual pre-synchronization contribution; later transition blend, heading, fade and total clipping remain live. The final physical motor component is not separately held.',
        downstream_transition_delta_max_abs=np.max(abs(p['exact_transition_command_delta']), axis=0),
        downstream_fade_delta_max_abs=np.max(abs(p['exact_fade_command_delta']), axis=0),
        downstream_clipping_delta_max_abs=np.max(abs(p['exact_clipping_command_delta']), axis=0))


def reduce(p, s, model, legacy):
    legacy.check_holds(p, s)
    data = mujoco.MjData(model); mass = float(model.body_mass.sum()); gravity = model.opt.gravity.copy()
    a = {key: [] for key in ('COM_position_before', 'COM_position_after', 'COM_velocity_before', 'COM_velocity_after',
        'root_velocity_before', 'root_velocity_after', 'root_position_after', 'force_all', 'force_admitted', 'force_native',
        'force_rejected', 'force_family', 'force_body', 'moment_all', 'pressure_family', 'pressure_normal_sum')}
    qerr = verr = 0.
    for j in range(len(s['time_s'])):
        pre, post = s['bridge_state_before'][j], s['bridge_state'][j]
        pb, cb = legacy.com(model, data, pre); pa, ca = legacy.com(model, data, post)
        qb, vb = legacy.qv(pre); qa, va = legacy.qv(post)
        values = dict(COM_position_before=pb, COM_position_after=pa, COM_velocity_before=cb, COM_velocity_after=ca,
                      root_velocity_before=vb[:3], root_velocity_after=va[:3], root_position_after=qa[:3])
        values.update(force_reduce(s['contact_rows'][s['contact_offsets'][j]:s['contact_offsets'][j+1]], qb[:3]))
        for key in a: a[key].append(values[key])
        if s['substep_index'][j] == 5:
            row = int(s['hold_index'][j]+1)
            qerr = max(qerr, float(np.max(abs(qa-p['exact_qpos'][row]))))
            verr = max(verr, float(np.max(abs(va-p['exact_qvel'][row]))))
    assert max(qerr, verr) < 1e-12
    a = {k: np.array(v) for k, v in a.items()}
    a['time_s'] = s['time_s'].copy(); a['held_input'] = s['held_input'].copy()
    for mode in ('all', 'admitted', 'native'):
        net = a['force_'+mode]+mass*gravity+s['disturbance_world'][:, :3]
        required = mass*(a['COM_velocity_after']-a['COM_velocity_before'])/.001
        a['net_'+mode], a['COM_required_force'], a['residual_'+mode] = net, required, net-required
    a['root_acceleration'] = (a['root_velocity_after']-a['root_velocity_before'])/.001
    h = dict(time_s=a['time_s'][4::5], hold_index=s['hold_index'][::5], row_index=s['hold_index'][::5]+1)
    for key in ('force_all', 'force_admitted', 'force_native', 'force_rejected', 'force_family', 'force_body',
                'moment_all', 'pressure_family', 'pressure_normal_sum', 'net_all', 'net_admitted', 'net_native',
                'COM_required_force', 'residual_all', 'residual_admitted', 'residual_native'):
        v = a[key]; h[key] = v.reshape(260, 5, *v.shape[1:]).mean(axis=1)
    for key in ('COM_velocity_before', 'root_velocity_before'): h[key] = a[key][::5]
    for key in ('COM_velocity_after', 'root_velocity_after'): h[key] = a[key][4::5]
    h['held_input'] = s['held_input'][::5]
    h['last_pressure_family'] = a['pressure_family'][4::5]
    windows = {}
    for name, (lo, hi) in WINDOWS.items():
        ids = window_ids(a['time_s'], lo, hi)
        rootdv = a['root_velocity_after'][ids[-1]]-a['root_velocity_before'][ids[0]]
        comdv = a['COM_velocity_after'][ids[-1]]-a['COM_velocity_before'][ids[0]]
        windows[name] = dict(root_velocity_change_m_s=rootdv, COM_velocity_change_m_s=comdv,
            root_relative_to_COM_velocity_change_contribution_m_s=rootdv-comdv,
            contact_sampled_impulse_Ns=a['force_all'][ids].sum(axis=0)*.001,
            net_sampled_impulse_Ns=a['net_all'][ids].sum(axis=0)*.001,
            actual_COM_momentum_change_Ns=mass*comdv)
    return a, h, windows, dict(mass_kg=mass, gravity_m_s2=gravity, qpos_endpoint_error=qerr, qvel_endpoint_error=verr,
        force_closure_1ms_norm_rms_N=float(np.sqrt(np.mean(np.sum(a['residual_all']**2, axis=1)))),
        force_closure_5ms_norm_rms_N=float(np.sqrt(np.mean(np.sum(h['residual_all']**2, axis=1)))))


def trace_prefix(n, h, end):
    ids = np.flatnonzero(n['time_s'] <= end+1e-9); count = len(ids)
    keys = ('time_s', 'control_start_time_s', 'control_end_time_s', 'hold_index', 'substep_index',
            'bridge_state_before', 'bridge_state', 'held_input', 'disturbance_world', 'friction', 'hold_completed')
    for key in keys: assert exact(n[key][:count], h[key][:count]), key
    assert exact(n['contact_offsets'][:count+1], h['contact_offsets'][:count+1])
    boundary = int(n['contact_offsets'][count])
    assert exact(n['contact_rows'][:boundary], h['contact_rows'][:boundary])
    return dict(end_s=end, completed_substeps=count, contact_rows=boundary, exact=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--runs', type=Path, required=True); ap.add_argument('--canonical', type=Path, required=True)
    ap.add_argument('--seal', type=Path, required=True); ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args(); out = args.output.resolve(); out.mkdir(parents=True, exist_ok=False)
    seal = json.loads(args.seal.read_text()); assert seal['iteration'] == 'I-89'
    for name, b in seal['files'].items():
        p = BASE/name; assert p.stat().st_size == b['bytes'] and sha(p) == b['sha256'], name
    cases = {arm: args.runs.resolve()/arm for arm in ARMS}
    paths = [Path(__file__).resolve(), Path(__file__).with_name('test_verify.py'), LEGACY, MATH, RD, OLD, OLD_TRACE, MODEL, CONFIG, args.seal.resolve()]
    for arm, case in cases.items():
        paths += [case/'child/campaign/runs/eight_m100_N/precision.npz', case/'substeps.npz', case/'holding.npz',
                  case/'diagnostic_metadata.json', case/'holding_receipt.json', args.canonical.resolve()/(arm+'_substeps.npz'),
                  args.canonical.resolve()/(arm+'_intervals.npz'), args.canonical.resolve()/(arm+'_control.npz')]
    bindings = {str(p.relative_to(ROOT)): dict(bytes=p.stat().st_size, sha256=sha(p)) for p in sorted(set(paths))}
    shutil.copyfile(Path(__file__), out/'verify.py')
    save(out/'registered_before_arrays.json', dict(iteration='I-89', utc=datetime.now(timezone.utc).isoformat(),
        source_and_inputs=bindings, windows_s=WINDOWS, primary_endpoint_s=105.635,
        scope='Independent saved-state kinematics/force and holding-only diagnostic; no new physics, acceptance or causal cure claim.',
        command_timing='Endpoint105.635 state is before the release command acts. Sharedkick and first-difference prefixes are checked.',
        numeric_agreement_tolerance=TOL))
    legacy, math = module(LEGACY, '_i89_independent_i86'), module(MATH, '_i89_independent_i83')
    model = mujoco.MjModel.from_xml_path(str(MODEL)); mass = float(model.body_mass.sum())
    radius = float(json.loads(CONFIG.read_text())['geometry']['sphere_radius_m'])
    old, old_trace = arrays(OLD), arrays(OLD_TRACE)
    p, trace, sidecar, report, comparisons = {}, {}, {}, {}, []
    def check(label, x, y):
        x, y = np.asarray(x), np.asarray(y); assert x.shape == y.shape, (label, x.shape, y.shape)
        err = float(np.max(x != y)) if x.dtype == bool else float(np.max(abs(x-y))) if x.size else 0.
        assert err <= TOL, (label, err)
        comparisons.append(dict(label=label, shape=list(x.shape), max_abs_error=err))
    for arm, case in cases.items():
        p[arm] = arrays(case/'child/campaign/runs/eight_m100_N/precision.npz')
        trace[arm], sidecar[arm] = arrays(case/'substeps.npz'), arrays(case/'holding.npz')
        assert len(p[arm]) == 79 and len(p[arm]['time_s']) == 21301
        np.testing.assert_allclose(p[arm]['time_s'], np.arange(21301)*.005, rtol=0, atol=1e-8)
        assert abs(p[arm]['time_s'][-1]-106.5) < 1e-8
        metadata = json.loads((case/'diagnostic_metadata.json').read_text())
        receipt = json.loads((case/'holding_receipt.json').read_text())
        assert metadata['command_preview_counts'] == dict(commands=21301, previews=21301, observer_updates=21301)
        assert receipt['command_calls'] == receipt['support_calls'] == receipt['feedback_calls'] == receipt['rows'] == 21301
        assert receipt['active_command_rows'] == (20 if arm == 'H' else 0)
        assert np.all(p[arm]['native_observer_update_count'] == 1)
        for name in ('native_feedback_boundary_verified', 'mirror_previous_applied_matches_physical', 'no_truth_or_terrain_read_during_command'):
            assert p[arm][name].all(), (arm, name)
        policy = holding_audit(p[arm], sidecar[arm], arm, mass, radius, legacy)
        a, h, windows, metadata = reduce(p[arm], trace[arm], model, legacy)
        ctl = {k: v[(p[arm]['time_s'] >= 105.-1e-9) & (p[arm]['time_s'] <= 106.3+1e-9)] for k, v in p[arm].items()}
        signals = math.raw_signals(ctl, json.loads(RD.read_text()))
        primary_a = arrays(args.canonical/(arm+'_substeps.npz')); primary_h = arrays(args.canonical/(arm+'_intervals.npz'))
        primary_c = arrays(args.canonical/(arm+'_control.npz'))
        for key in a:
            if key in primary_a: check(arm+':substep:'+key, a[key], primary_a[key])
        for key in h:
            if key in primary_h: check(arm+':interval:'+key, h[key], primary_h[key])
        for key, value in signals.items():
            target = 'derived__'+key
            if target in primary_c: check(arm+':control:'+key, value, primary_c[target])
        endpoints = {}
        for endpoint in (105.535, 105.635, 106., 106.3):
            i = row_at(p[arm]['time_s'], endpoint); j = row_at(trace[arm]['time_s'], endpoint)
            k = row_at(signals['time_s'], endpoint)
            endpoints[str(endpoint)] = dict(root_velocity_m_s=p[arm]['exact_qvel'][i, :3],
                COM_velocity_m_s=a['COM_velocity_after'][j], spatial_velocity_error_m_s=signals['spatial_velocity_error_m_s'][k],
                path_distance_m=signals['intended_distance_m'][k], native_up_error_deg=signals['own_up_error_deg'][k],
                new_command_acts_after_this_state=p[arm]['exact_applied'][i])
        report[arm] = dict(policy=policy, metadata=metadata, windows=windows, endpoints=endpoints,
            physical_horizon_s=float(p[arm]['time_s'][-1]),
            runner_metadata_qualification='diagnostic_metadata parity_validation_pending is a retained prevalidation flag; this independent audit and final root/runner parity receipts carry validation authority.')
        np.savez_compressed(out/(arm+'_substeps.npz'), **a)
        np.savez_compressed(out/(arm+'_intervals.npz'), **h)
        np.savez_compressed(out/(arm+'_control.npz'), **signals)
    n = len(p['N']['time_s'])
    for key in old:
        expected = old[key][:n].copy()
        if key == 'command_held_after_row': expected[-1] = False
        assert exact(p['N'][key], expected), key
    assert set(old_trace) == set(trace['N'])
    for key in old_trace:
        if key != 'metadata_json': assert exact(old_trace[key], trace['N'][key]), key
    before = p['N']['time_s'] <= 105.535+1e-9
    for key in p['N']: assert exact(p['N'][key][before], p['H'][key][before]), key
    different = np.flatnonzero(np.any(np.ascontiguousarray(p['N']['exact_applied']).view(np.uint8).reshape(n, -1) !=
                                     np.ascontiguousarray(p['H']['exact_applied']).view(np.uint8).reshape(n, -1), axis=1))
    assert len(different) and p['N']['time_s'][different[0]] > 105.535-1e-9
    first = int(different[0]); end = float(p['N']['time_s'][first])
    for key in ('exact_qpos', 'exact_qvel', 'exact_observer_wrench', 'exact_observer_generalized', 'exact_observer_interval_mean', 'exact_previous_applied'):
        assert exact(p['N'][key][:first+1], p['H'][key][:first+1]), key
    common = trace_prefix(trace['N'], trace['H'], end)
    kick = trace_prefix(trace['N'], trace['H'], 105.530)
    for relative, b in bindings.items(): assert sha(ROOT/relative) == b['sha256'], relative
    save(out/'report.json', dict(iteration='I-89', passed=True, no_new_physics=True,
        native_all79_prefix_exact=True, native_all_I86_raw_substep_arrays_exact=True,
        I86_caller_metadata_json_excluded=True,
        common_kick=kick, first_changed_applied_time_s=end, common_trace_through_first_changed_start=common,
        comparisons=comparisons, array_comparisons=len(comparisons),
        numeric_values=sum(int(np.prod(x['shape'])) if x['shape'] else 1 for x in comparisons),
        maximum_numeric_error=max(x['max_abs_error'] for x in comparisons), cases=report,
        qualification='Same-prefix holding-branch diagnostic, not an accepted fix. Holding-only contribution does not establish the static formula is wrong; release is separate.'))
    save(out/'artifact_manifest.json', dict(files={str(p.relative_to(out)): dict(bytes=p.stat().st_size, sha256=sha(p))
        for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(dict(passed=True, comparisons=len(comparisons), first_changed_applied_s=end)))


if __name__ == '__main__': main()
