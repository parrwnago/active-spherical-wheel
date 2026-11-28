"""Independent I88 saved-state, final-world-rate slew and recovery audit.

Imports no live controller or primary scorer. Recovery arithmetic is the
independently implemented, immutable I83 verification module.
"""
from datetime import datetime, timezone
from pathlib import Path
import argparse
import copy
import hashlib
import importlib.util
import json
import shutil
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
BASE = Path(__file__).resolve().parents[1]
MATH = ROOT/'results/recovery_assessment_20261128/verification/independent.py'
RD = ROOT/'results/recovery_assessment_20261128/protocol/definitions.json'
OLD = ROOT/'results/current_belt_capacity_20261128/campaign/runs/B060/child/campaign/runs/eight_m100_N/precision.npz'
CAP = np.pi/3.
SLEW = np.radians(150.)
DT = .005
START_TICK, END_TICK = 21080, 21260
BOUNDS = np.array([1.5, .6, .6, .6, .6])


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def safe(value):
    if isinstance(value, dict): return {str(k): safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)): return [safe(v) for v in value]
    if isinstance(value, np.ndarray): return safe(value.tolist())
    if isinstance(value, np.generic): return safe(value.item())
    return value


def write(path, value):
    with Path(path).open('x') as stream:
        json.dump(safe(value), stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def equal(a, b):
    return a.dtype == b.dtype and a.shape == b.shape and a.tobytes() == b.tobytes()


def compare(a, b, path=''):
    if isinstance(b, dict):
        assert set(a) == set(b), (path, set(a)^set(b))
        return sum(compare(a[k], b[k], path+'/'+k) for k in b)
    if isinstance(b, list):
        assert len(a) == len(b), path
        return sum(compare(x, y, path+'/'+str(i)) for i, (x, y) in enumerate(zip(a, b)))
    if b is None or isinstance(b, (bool, str)):
        assert a == b, (path, a, b)
        return 0
    assert abs(a-b) <= 1e-9, (path, a, b)
    return 1


def rotation(q):
    q = np.asarray(q, float)
    q = q/np.linalg.norm(q, axis=-1, keepdims=True)
    w, x, y, z = q.T
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]]).transpose(2, 0, 1)


def ramp_weight(t):
    t = np.asarray(t, float)
    entry = np.clip((t-105.4)/.1, 0., 1.)
    leave = np.clip((106.3-t)/.1, 0., 1.)
    smooth = lambda x: x*x*x*(10.+x*(-15.+6.*x))
    value = smooth(entry)*smooth(leave)
    return np.where((t <= 105.4+1e-9) | (t >= 106.3-1e-9), 0., value)


def independent_rate(up, t):
    up, t = np.asarray(up, float), np.asarray(t, float)
    previous = np.vstack((up[0], up[:-1]))
    cross = np.cross(previous, up)
    length = np.linalg.norm(cross, axis=1)
    dot = np.einsum('ni,ni->n', previous, up)
    angle = np.arctan2(length, np.clip(dot, -1., 1.))
    dt = np.r_[.005, np.diff(t)]
    rate = np.divide(cross, length[:, None], out=np.zeros_like(cross), where=length[:, None] > 1e-14)
    rate *= (angle/dt)[:, None]
    rate[0] = 0.
    scale = np.minimum(1., CAP/np.maximum(np.linalg.norm(rate, axis=1), 1e-300))
    return previous, rate, rate*scale[:, None]


def projection_certificate(target, previous, output, step_radius, origin_radius,
                           tolerance=2e-8):
    """Check projection by tangent-lens geometry or regular KKT normal cones.

    This does not reproduce the policy's sphere-intersection branch formula.
    At most two active unit normals give a tiny nonnegative least-squares
    problem; all active subsets are checked independently.
    """
    target, previous, output = [np.asarray(x, float) for x in (target, previous, output)]
    assert min(step_radius, origin_radius) >= 0
    distances = [float(np.linalg.norm(output-previous)), float(np.linalg.norm(output))]
    assert distances[0] <= step_radius+tolerance, (distances, step_radius, origin_radius)
    assert distances[1] <= origin_radius+tolerance, (distances, step_radius, origin_radius)
    if origin_radius <= 1e-12:
        assert distances[1] <= tolerance
        return 0.
    if step_radius <= 1e-12:
        assert distances[0] <= tolerance
        return 0.
    # External tangency is a singleton and violates the regular KKT
    # constraint qualification: opposite sphere normals do not span every
    # target direction. For near tangency, the entire lens has a small
    # geometric enclosure around the origin-ball point on the centre axis.
    centre_distance = float(np.linalg.norm(previous))
    slack = step_radius+origin_radius-centre_distance
    roundoff = 64*np.finfo(float).eps*max(1., centre_distance, step_radius, origin_radius)
    if centre_distance > 1e-12 and abs(slack) <= roundoff:
        width = max(0., slack)
        enclosure = float(np.sqrt(width*(2*origin_radius+width)))
        if enclosure <= tolerance/4:
            anchor = origin_radius*previous/centre_distance
            bound = float(np.linalg.norm(output-anchor))+enclosure
            assert bound <= tolerance, ('Tangent-lens geometric certificate failed', bound)
            return bound
    residual = target-output
    if np.linalg.norm(residual) <= tolerance:
        return float(np.linalg.norm(residual))
    normals = []
    for direction, distance, radius in [(output-previous, distances[0], step_radius),
                                         (output, distances[1], origin_radius)]:
        if abs(distance-radius) <= tolerance and distance > 1e-12:
            normals.append(direction/distance)
    assert normals, ('Nontrivial projection has no active constraint', target, previous, output)
    normal_matrix = np.stack(normals, axis=1)
    best = float(np.linalg.norm(residual))
    for mask in range(1, 2**len(normals)):
        columns = [i for i in range(len(normals)) if mask & (1 << i)]
        matrix = normal_matrix[:, columns]
        multiplier = np.linalg.lstsq(matrix, residual, rcond=None)[0]
        if np.min(multiplier) >= -tolerance:
            value = matrix@np.maximum(multiplier, 0.)
            best = min(best, float(np.linalg.norm(residual-value)))
    assert best <= tolerance, ('Projection KKT stationarity failed', best, target, previous, output)
    return best


def policy_audit(raw, policy, arm):
    t = raw['time_s']; n = len(t)
    for a, b in [('time_s', 'time_s'), ('raw_qpos', 'exact_qpos'), ('raw_qvel', 'exact_qvel'),
                 ('applied', 'exact_applied'), ('estimated_normal', 'exact_estimated_normal'),
                 ('changed_reference_quat', 'exact_reference_quat'),
                 ('feedback_reference_qvel', 'exact_feedback_reference_qvel')]:
        assert equal(policy[a], raw[b]), (arm, a)
    assert equal(policy['native_reference_quat'], policy['changed_reference_quat'])
    body = rotation(raw['exact_qpos'][:, 3:7])
    target = rotation(policy['native_reference_quat'])
    up = target[:, :, 2]
    previous, derivative, bounded = independent_rate(up, t)
    weight = ramp_weight(t)
    target_rate = bounded*weight[:, None]
    assert np.max(abs(np.einsum('ni,ni->n', target_rate, up))) <= 1e-9
    world = np.asarray(policy['rate_world_rad_s'])
    previous_world = np.vstack((np.zeros(3), world[:-1]))
    ticks = np.rint(t/DT).astype(int)
    np.testing.assert_allclose(t, ticks*DT, rtol=0, atol=1e-8)
    np.testing.assert_array_equal(np.diff(ticks), np.ones(n-1, int))
    radii = np.minimum(CAP, SLEW*np.maximum(0, END_TICK-ticks)*DT)
    kkt = []
    for i in range(n):
        if arm == 'N' or ticks[i] <= START_TICK or ticks[i] >= END_TICK:
            assert not world[i].any(), (arm, i, world[i])
        else:
            kkt.append(projection_certificate(target_rate[i], previous_world[i], world[i],
                                               SLEW*DT, radii[i]))
    actual_body = np.einsum('nji,nj->ni', body, world)
    expected = dict(desired_up_world=up, previous_up_world=previous,
        raw_rate_world_rad_s=derivative, bounded_rate_world_rad_s=bounded,
        rate_world_rad_s=world, rate_body_rad_s=actual_body,
        actual_body_rotation=body, window_weight=weight,
        previous_rate_world_rad_s=previous_world,
        desired_rate_world_rad_s=target_rate,
        slew_delta_world_rad_s=world-previous_world,
        logical_tick=ticks,
        origin_radius_rad_s=radii,
        end_stop_radius_rad_s=SLEW*np.maximum(0, END_TICK-ticks)*DT,
        rate_slew_rad_s2=np.r_[0., np.linalg.norm(np.diff(world, axis=0), axis=1)/DT],
        max_slew_rad_s2=np.full(n, SLEW),
        state_up_spin_rad_s=np.einsum('ni,ni->n', world, up))
    maximum = {}
    for name, value in expected.items():
        assert policy[name].shape == value.shape, (arm, name)
        error = float(np.max(abs(policy[name]-value)))
        assert error <= 1e-9, (arm, name, error)
        maximum[name] = error
    outside = (t <= 105.4+1e-9) | (t >= 106.3-1e-9)
    assert not policy['rate_world_rad_s'][outside].any()
    assert not policy['rate_body_rad_s'][outside].any()
    assert np.max(np.linalg.norm(policy['rate_world_rad_s'], axis=1)) <= CAP+1e-12
    slew = np.linalg.norm(np.diff(world, axis=0), axis=1)/np.diff(t)
    assert np.max(slew) <= SLEW+1e-8, (arm, float(np.max(slew)))
    native = policy['native_reference_qvel']
    assert equal(native, raw['exact_reference_qvel'])
    assert equal(native, policy['held_native_reference_qvel'])
    assert not native[:, 3:6].any()
    assert not policy['held_native_reference_qvel'][:, 3:6].any()
    assert policy['arguments_unchanged'].all()
    assert np.array_equal(raw['exact_feedback_reference_qvel'][:, [0, 1, 6, 7, 8]], native[:, [0, 1, 6, 7, 8]])
    z = -np.sum(raw['exact_estimated_normal'][:, :2]*native[:, :2], axis=1)/np.maximum(raw['exact_estimated_normal'][:, 2], .2)
    np.testing.assert_allclose(raw['exact_feedback_reference_qvel'][:, 2], z, rtol=0, atol=1e-12)
    np.testing.assert_allclose(raw['exact_feedback_reference_qvel'][:, 3:6], actual_body, rtol=0, atol=1e-9)
    expected_feedback = policy['native_feedback_reference_qvel'].copy()
    expected_feedback[:, 3:6] = actual_body
    np.testing.assert_allclose(raw['exact_feedback_reference_qvel'], expected_feedback, rtol=0, atol=1e-9)
    return dict(rows=n, native_angle_bit_exact=True, raw_rate_independently_reconstructed=True,
        no_carried_yaw_rate=True, native_reference_angular_rate_zero=True,
        only_feedback_angular_coordinates_changed=True, output_zero_outside_window=True,
        maximum_abs_reconstruction_error=maximum,
        peak_applied_rate_rad_s=float(np.max(np.linalg.norm(world, axis=1))),
        peak_final_world_rate_slew_rad_s2=float(np.max(slew)),
        projection_optimality_maximum_residual_or_bound=max(kkt, default=0.),
        degenerate_projection_method='Near external singleton/tiny lens: geometric point-distance bound; otherwise regular convex KKT.',
        no_forced_tangent_projection=True,
        maximum_current_up_spin_component_rad_s=float(np.max(abs(np.einsum('ni,ni->n', world, up)))))


def persistent_after_entry(t, good, entry):
    return bool(entry is not None and np.all(np.asarray(good, bool)[np.asarray(t) >= entry-1e-9]))


def section_masks(clock_u, moving, boundaries):
    return [moving & (clock_u >= low) & ((clock_u < high) if i < len(boundaries)-2 else (clock_u <= high))
            for i, (low, high) in enumerate(zip(boundaries[:-1], boundaries[1:]))]


def terminal_summary(raw, signals, definitions):
    rule = definitions['terminal']
    t = signals['time_s']
    mask = (t >= rule['window_s'][0]-1e-9) & (t <= rule['window_s'][1]+1e-9)
    assert int(mask.sum()) == rule['expected_samples'] == 401
    values = dict(goal_error_m=np.linalg.norm(raw['exact_qpos'][mask, :2]-raw['exact_reference_xy'][mask], axis=1),
        xy_speed_m_s=signals['xy_speed_m_s'][mask],
        native_up_error_deg=signals['own_up_error_deg'][mask],
        world_z_rate_rad_s=signals['world_z_rate_rad_s'][mask],
        absolute_tilt_deg=signals['absolute_tilt_deg'][mask])
    bands = {key: abs(values[key]) <= limit+rule['comparison_tolerance'] for key, limit in rule['bands'].items()}
    joint = np.logical_and.reduce(list(bands.values()))
    result = dict(complete=True, samples=int(mask.sum()), window_s=[float(t[mask][0]), float(t[mask][-1])],
        metrics={key: dict(maximum_abs=float(np.max(abs(v))), rms=float(np.sqrt(np.mean(v*v))), final=float(v[-1]))
                 for key, v in values.items()},
        every_sample_each_band={key: bool(value.all()) for key, value in bands.items()},
        strict_four_condition_settled=bool(joint.all()), strict_good_fraction=float(np.mean(joint)),
        absolute_tilt_guard_all_pass=bool(np.all(values['absolute_tilt_deg'] <= rule['absolute_tilt_guard_deg']+rule['comparison_tolerance'])))
    scalars = dict(terminal_world_z_abs_peak_rad_s=result['metrics']['world_z_rate_rad_s']['maximum_abs'],
        terminal_world_z_rms_rad_s=result['metrics']['world_z_rate_rad_s']['rms'],
        terminal_xy_speed_peak_m_s=result['metrics']['xy_speed_m_s']['maximum_abs'],
        terminal_native_up_peak_deg=result['metrics']['native_up_error_deg']['maximum_abs'],
        terminal_goal_peak_m=result['metrics']['goal_error_m']['maximum_abs'])
    return result, scalars


def scalar_metrics(raw, s, ledger, good, math, definitions):
    t = s['time_s']; moving = (t >= 3.-1e-9) & (t < 123.-1e-9)
    rms = lambda x: float(np.sqrt(np.mean(x*x)))
    held = raw['command_held_after_row'].astype(bool); duration = np.r_[np.diff(t), 0.]
    clipped = abs(raw['exact_requested']) > raw['exact_input_bounds']+1e-12
    step = (raw['exact_applied']-raw['exact_previous_applied'])/[1.5, .6, .6, .3, .3]
    acceleration = np.full(len(t), np.nan)
    acceleration[10:] = np.linalg.norm((raw['exact_qvel'][10:, :3]-raw['exact_qvel'][:-10, :3])/.05, axis=1)
    entry = ledger['primary']['entry_s']
    result = dict(entry_s=entry, confirmation_s=ledger['primary']['confirmation_s'],
        persistent=persistent_after_entry(t, good, entry),
        moving_timed_rms_m=rms(s['timed_position_error_m'][moving]),
        moving_global_rms_m=rms(s['global_distance_m'][moving]),
        moving_global_peak_m=float(s['global_distance_m'][moving].max()),
        full_timed_peak_m=float(s['timed_position_error_m'].max()),
        final_goal_m=float(np.linalg.norm(raw['exact_qpos'][-1, :2]-math.curve(np.array([1.]))[0])),
        native_rule_up_peak_deg=float(s['own_up_error_deg'].max()), native_rule_up_rms_deg=rms(s['own_up_error_deg']),
        absolute_tilt_peak_deg=float(s['absolute_tilt_deg'].max()), xy_speed_peak_m_s=float(s['xy_speed_m_s'].max()),
        world_z_abs_peak_rad_s=float(abs(s['world_z_rate_rad_s']).max()),
        acceleration_50ms_peak_m_s2=float(np.nanmax(acceleration)),
        original_scale_command_step_peak=float(np.linalg.norm(step[held], axis=1).max()),
        clipping_each_s=np.sum(duration[held, None]*clipped[held], axis=0).tolist(),
        clipping_any_s=float(duration[held & clipped.any(axis=1)].sum()))
    for prefix, limits in [('focus', definitions['focus_s']), ('release', definitions['release_s'])]:
        mask = (t >= limits[0]-1e-9) & (t <= limits[1]+1e-9)
        result[prefix+'_path_peak_m'] = float(s['intended_distance_m'][mask].max())
        result[prefix+'_spatial_velocity_peak_m_s'] = float(s['spatial_velocity_error_m_s'][mask].max())
        result[prefix+'_spatial_velocity_rms_m_s'] = rms(s['spatial_velocity_error_m_s'][mask])
        result[prefix+'_native_rule_up_peak_deg'] = float(s['own_up_error_deg'][mask].max())
        result[prefix+'_absolute_tilt_peak_deg'] = float(s['absolute_tilt_deg'][mask].max())
        result[prefix+'_world_z_abs_peak_rad_s'] = float(abs(s['world_z_rate_rad_s'][mask]).max())
        result[prefix+'_acceleration_50ms_peak_m_s2'] = float(np.nanmax(acceleration[mask]))
    boundaries = definitions['turn_sections']['nominal_u_boundaries']
    result['sections'] = []
    for i, mask in enumerate(section_masks(s['clock_u'], moving, boundaries)):
        result['sections'].append(dict(nominal_u_interval=boundaries[i:i+2], samples=int(mask.sum()),
            clock_s=[float(t[mask][0]), float(t[mask][-1])],
            global_path_peak_m=float(s['global_distance_m'][mask].max()),
            native_rule_up_peak_deg=float(s['own_up_error_deg'][mask].max()),
            world_z_abs_peak_rad_s=float(abs(s['world_z_rate_rad_s'][mask]).max()),
            acceleration_50ms_peak_m_s2=float(np.nanmax(acceleration[mask]))))
    result.update(terminal_summary(raw, s, definitions)[1])
    return result


def summary(values):
    a = np.asarray(values, float)
    finite = np.isfinite(a)
    if not len(a) or not finite.all():
        return dict(count=len(a), finite_count=int(finite.sum()), complete=False,
                    mean=None, rms=None, p95=None, maximum=None)
    return dict(count=len(a), finite_count=len(a), complete=True, mean=float(np.mean(a)),
        rms=float(np.sqrt(np.mean(a*a))), p95=float(np.percentile(a, 95)), maximum=float(np.max(a)))


def window_summary(s, limits, rd):
    mask = (s['time_s'] >= limits[0]-1e-9) & (s['time_s'] <= limits[1]+1e-9)
    names = ('intended_distance_m', 'global_distance_m', 'timed_position_error_m',
        'spatial_velocity_error_m_s', 'timed_velocity_error_m_s', 'own_up_error_deg',
        'absolute_tilt_deg', 'world_z_rate_rad_s', 'xy_speed_m_s', 'progress_lag_m',
        'along_velocity_error_m_s', 'cross_velocity_error_m_s')
    result = {name: summary(abs(s[name][mask]) if name == 'world_z_rate_rad_s' else s[name][mask]) for name in names}
    t = s['time_s'][mask]; result['clock_s'] = [float(t[0]), float(t[-1])]; result['samples'] = len(t)
    for name, bound in [('intended_distance_m', rd['thresholds']['path_distance_m']),
                        ('timed_position_error_m', rd['thresholds']['timed_position_m'])]:
        values = s[name][mask]
        result[name].update(integral_m_s=float(np.trapz(values, t)),
            excess_integral_m_s=float(np.trapz(np.maximum(values-bound, 0.), t)), peak_time_s=float(t[np.argmax(values)]))
    result['progress_lag_m']['minimum'] = float(s['progress_lag_m'][mask].min())
    result['lower_branch_clamp_samples'] = int(s['lower_branch_clamp'][mask].sum())
    result['upper_branch_clamp_samples'] = int(s['upper_branch_clamp'][mask].sum())
    result['forward_motion_sample_fraction'] = float(s['forward_motion'][mask].mean())
    return result


def secondary_metrics(raw, s, good, definitions, rd, math):
    local = copy.deepcopy(rd)
    local['event_anchor_s'] = definitions['local_recovery']['anchor_s']
    local['departure_search_end_s'] = definitions['release_s'][1]
    return dict(focus=window_summary(s, definitions['focus_s'], rd),
        postrelease=window_summary(s, definitions['release_s'], rd),
        local_recovery={name: math.recovery_ledger(s['time_s'], good[name], local) for name in ('path_motion', 'path_full')},
        local_recovery_scope='Secondary105.53anchor; unchanged bands and inside-anchor departure classification through108. Not primary or a new acceptance criterion.',
        turning_scope=definitions['turn_sections']['scope'],
        terminal=terminal_summary(raw, s, definitions)[0])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=Path, required=True)
    parser.add_argument('--canonical', type=Path, required=True)
    parser.add_argument('--seal', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(); out = args.output.resolve()
    paths = dict(source=Path(__file__).resolve(), tests=Path(__file__).with_name('test_verify_stage02.py'),
        math=MATH, recovery_definitions=RD, definitions=BASE/'evaluation/definitions.json',
        report=args.canonical.resolve()/'report.json', seal=args.seal.resolve(), old_native=OLD)
    for arm in ('N', 'S'):
        paths[arm+'_raw'] = args.runs.resolve()/arm/'native/child/campaign/runs/eight_m100_N/precision.npz'
        paths[arm+'_policy'] = args.runs.resolve()/arm/'policy.npz'
        paths[arm+'_signals'] = args.canonical.resolve()/(arm+'_signals.npz')
        paths[arm+'_capacity'] = args.runs.resolve()/arm/'native/capacity_receipt.json'
    frozen = BASE/'verification/frozen_stage02_before_arrays.json'
    declaration = json.loads(frozen.read_text())
    for name, bound in declaration['files'].items():
        assert sha(ROOT/name) == bound['sha256'], name
    assert not out.exists()
    out.mkdir(parents=True)
    bindings = {str(p.relative_to(ROOT)): dict(bytes=p.stat().st_size, sha256=sha(p)) for p in paths.values()}
    write(out/'registered_before_arrays.json', dict(iteration='I-88', utc=datetime.now(timezone.utc).isoformat(),
        files=bindings, prospective_declaration_sha256=sha(frozen), no_controller_or_physics_execution=True))
    for p in (paths['source'], paths['tests'], MATH): shutil.copyfile(p, out/p.name)
    seal = json.loads(paths['seal'].read_text())
    for name, bound in seal['files'].items():
        p = BASE/name
        assert p.stat().st_size == bound['bytes'] and sha(p) == bound['sha256'], name
    spec = importlib.util.spec_from_file_location('i87_independent_recovery', MATH)
    math = importlib.util.module_from_spec(spec); spec.loader.exec_module(math)
    definitions = json.loads(paths['definitions'].read_text()); rd = json.loads(RD.read_text())
    report = json.loads(paths['report'].read_text())
    raws = {}; policies = {}; metrics = {}; policy_checks = {}; ledgers = {}
    arrays = predicates = leaves = 0; identities = {}
    for arm in ('N', 'S'):
        with np.load(paths[arm+'_raw'], allow_pickle=False) as z: raw = {k: z[k] for k in z.files}
        with np.load(paths[arm+'_policy'], allow_pickle=False) as z: policy = {k: z[k] for k in z.files}
        raws[arm] = raw; policies[arm] = policy
        assert len(raw) == 79 and len(raw['time_s']) == 26601
        assert np.max(abs(raw['time_s']-np.arange(26601)*.005)) <= 1e-9
        assert np.all(raw['exact_input_bounds'] == BOUNDS)
        assert np.array_equal(raw['exact_applied'], np.clip(raw['exact_requested'], -BOUNDS, BOUNDS))
        assert np.array_equal(raw['exact_previous_applied'][1:], raw['exact_applied'][:-1])
        assert not raw['exact_heading_command'].any()
        assert (raw['native_observer_update_count'] == 1).all()
        for key in ('native_feedback_boundary_verified', 'mirror_previous_applied_matches_physical', 'no_truth_or_terrain_read_during_command'):
            assert raw[key].all(), (arm, key)
        request = sum(raw[k] for k in ('exact_equilibrium_command', 'exact_rolling_feedforward', 'exact_support_command', 'exact_lqr_command', 'exact_transition_command_delta', 'exact_heading_command', 'exact_fade_command_delta'))
        assert np.max(abs(request-raw['exact_requested'])) <= 1e-11
        assert np.max(abs(-np.einsum('nij,nj->ni', raw['exact_feedback_gain'], raw['exact_error'])-raw['exact_lqr_command'])) <= 1e-11
        policy_checks[arm] = policy_audit(raw, policy, arm)
        receipt = json.loads(paths[arm+'_capacity'].read_text())
        assert receipt['config_and_design_unchanged'] and receipt['cap_m_s'] == .6
        assert receipt['native_command_preview_counts'] == dict(commands=26601, previews=26601)
        identities[arm] = {name: receipt[name] for name in
            ('config_sha256', 'bank_numeric_sha256', 'ordinary_design_sha256', 'bank_file_sha256')}
        s = math.raw_signals(raw, rd); good = math.predicates(s, rd)
        s['acceleration_50ms_m_s2'] = np.full(len(s['time_s']), np.nan)
        s['acceleration_50ms_m_s2'][10:] = np.linalg.norm((raw['exact_qvel'][10:, :3]-raw['exact_qvel'][:-10, :3])/.05, axis=1)
        s['native_rule_up_error_deg'] = s['own_up_error_deg']
        with np.load(paths[arm+'_signals'], allow_pickle=False) as saved:
            for name, value in s.items():
                assert value.shape == saved[name].shape and np.allclose(value.astype(float), saved[name].astype(float), rtol=0, atol=1e-9, equal_nan=True), (arm, name)
                arrays += 1
            for name, value in good.items():
                assert np.array_equal(value, saved['good__'+name]), (arm, name)
                predicates += 1
        recovery = {name: math.recovery_ledger(s['time_s'], value, rd) for name, value in good.items()}
        for row in recovery.values():
            entry = row['primary']['entry_s']; i = None if entry is None else int(np.argmin(abs(s['time_s']-entry)))
            row['primary']['entry_lower_branch_clamped'] = None if i is None else bool(s['lower_branch_clamp'][i])
            row['primary']['entry_projected_u'] = None if i is None else float(s['projected_u'][i])
        ledgers[arm] = recovery
        leaves += compare(recovery, report['cases'][arm]['recovery'], arm+'/recovery')
        metrics[arm] = scalar_metrics(raw, s, recovery['path_motion'], good['path_motion'], math, definitions)
        leaves += compare(metrics[arm], report['metrics'][arm], arm+'/metrics')
        leaves += compare(secondary_metrics(raw, s, good, definitions, rd, math), report['secondary'][arm], arm+'/secondary')
    with np.load(OLD, allow_pickle=False) as old:
        assert set(old.files) == set(raws['N']) and all(equal(old[k], raws['N'][k]) for k in old.files)
    assert identities['N'] == identities['S']
    n, r = raws['N'], raws['S']; inactive = n['time_s'] <= 105.4+1e-9
    assert all(equal(n[k][inactive], r[k][inactive]) for k in n)
    changed = np.any(n['exact_applied'] != r['exact_applied'], axis=1)
    indices = np.flatnonzero(changed); first = None if not len(indices) else int(indices[0])
    prefix = len(changed) if first is None else first+1
    state = ['time_s', 'exact_qpos', 'exact_qvel', 'exact_previous_applied', 'exact_observer_wrench', 'exact_observer_generalized', 'exact_observer_interval_mean', 'exact_estimated_normal', 'exact_estimated_support_loads_N', 'exact_estimated_contact_point_m']+[k for k in n if k.startswith('truth_')]
    assert all(equal(n[k][:prefix], r[k][:prefix]) for k in state)
    actual = {}
    actual['primary_two_second_entry'] = metrics['S']['entry_s'] is not None and metrics['N']['entry_s'] is not None and metrics['S']['entry_s'] <= metrics['N']['entry_s']-1.+1e-9
    actual['primary_uninterrupted_good_through_133'] = metrics['S']['persistent']
    active = (n['time_s'] >= 105.4-1e-9) & (n['time_s'] <= 106.3+1e-9)
    nonnull = float(np.linalg.norm((r['exact_applied']-n['exact_applied'])/BOUNDS, axis=1)[active].max())
    actual['nonnull_active_applied_change'] = nonnull >= .001
    spin_rule = definitions['terminal']['spin_gate']
    spin_limit = metrics['N']['terminal_world_z_abs_peak_rad_s']+max(spin_rule['offset_rad_s'], spin_rule['relative_extra']*metrics['N']['terminal_world_z_abs_peak_rad_s'])
    actual['terminal_world_z_spin_nonregression'] = metrics['S']['terminal_world_z_abs_peak_rad_s'] <= spin_limit+1e-12
    for name, (ratio, offset) in definitions['nonregression'].items():
        actual['nonregression_'+name] = metrics['S'][name] <= ratio*metrics['N'][name]+offset+1e-12
    for i in range(5): actual['clipping_channel'+str(i)] = metrics['S']['clipping_each_s'][i] <= metrics['N']['clipping_each_s'][i]+.1+1e-12
    actual['clipping_any'] = metrics['S']['clipping_any_s'] <= metrics['N']['clipping_any_s']+.1+1e-12
    for i in range(len(definitions['turn_sections']['nominal_u_boundaries'])-1):
        for name, rule in definitions['turn_sections']['gates'].items():
            baseline = metrics['N']['sections'][i][name]
            maximum = baseline+max(rule['offset'], rule['relative_extra']*baseline) if 'relative_extra' in rule else rule['ratio']*baseline+rule['offset']
            actual['section'+str(i)+'_'+name] = metrics['S']['sections'][i][name] <= maximum+1e-12
    for row in report['decision']['checks']:
        if row['name'] in actual: assert row['passed'] == actual[row['name']], row['name']
        else: assert row['name'] in report['hard_checks'], ('Unverified gate', row['name'])
    assert all(report['hard_checks'].values())
    expected_pass = all(actual.values()) and all(report['hard_checks'].values())
    assert expected_pass == report['decision']['passed']
    assert report['decision']['status'] == ('ACCEPT_SINGLE_CASE_ONLY' if expected_pass else 'STOP_CANDIDATE')
    assert all(sha(ROOT/name) == bound['sha256'] for name, bound in bindings.items())
    write(out/'report.json', dict(iteration='I-88', passed=True, signal_arrays=arrays, predicate_arrays=predicates,
        numeric_scalar_leaves=leaves, native_all79_bit_exact=True,
        first_changed_applied_time_s=None if first is None else float(n['time_s'][first]),
        state_observer_truth_prefix_inclusive_rows=prefix, policy_checks=policy_checks,
        independently_checked_gates=actual, active_normalized_applied_delta=nonnull,
        decision=report['decision']['status'], all_secondary_windows_and_ledgers_match=True,
        original_fixed_design_identities=identities,
        all_native_angle_and_rate_frame_checks=True, no_controller_simulator_or_physics_execution=True,
        source_and_inputs_unchanged=True))
    write(out/'artifact_manifest.json', dict(files={str(p.relative_to(out)): dict(bytes=p.stat().st_size, sha256=sha(p)) for p in out.rglob('*') if p.is_file()}))
    print(json.dumps(dict(passed=True, signal_arrays=arrays, predicate_arrays=predicates, scalar_leaves=leaves)))


if __name__ == '__main__': main()
