"""I114 official long-route metrics, retaining the twelve original I109 gates."""
from pathlib import Path
import argparse, json, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import common as io
from nearest import project
BASE, ROOT = io.BASE, io.ROOT
REG = HERE / 'registered_stage01/registration.json'
OLD = io.module(ROOT / 'results/simple_terrain_handoff_20261129/evaluation/evaluate.py', 'i114_primary_i109')

def register():
    io.snapshot(REG, io.registered_sources(),
                'Fixed native long-Mars demonstration. Same12 I109 application thresholds, no improvement/terrain-only causal claim. Geometry-selected route and fixed clock; every partial/failure retained and final planned window cannot be shortened.',inputs=io.consumer_inputs())

def signals(p, fixture, path, d):
    t, q, v = p['time_s'], p['exact_qpos'], p['exact_qvel']
    reference = np.asarray([path(float(clock)) for clock in t])
    tangent = np.asarray([fixture.phase_tangent(path, float(clock)) for clock in t])
    error = q[:, :2] - reference[:, 0]
    rotation = OLD.core.legacy.rotation(q[:, 3:7])
    up = rotation[:, :, 2]
    target = OLD.core.legacy.rotation(p['exact_reference_quat'])[:, :, 2]
    angle = lambda a, b: np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b), axis=1), np.sum(a*b, axis=1)))
    angular = np.einsum('nij,nj->ni', rotation, v[:, 3:6])
    acc = np.full(len(t), np.nan)
    if len(t) > 10:
        acc[10:] = np.linalg.norm(v[10:, :3] - v[:-10, :3], axis=1) / .05
    line = np.asarray(path.waypoints,float)
    phase = np.asarray([fixture.reference_phase(path, float(clock))[0] for clock in t])
    cross = error[:, 1]*tangent[:, 0] - error[:, 0]*tangent[:, 1]
    along = np.sum(error*tangent, axis=1)
    own = angle(up, target)
    arc = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(line,axis=0),axis=1))]
    projection = project(q[:, :2], line, vertex_progress=arc)
    result = dict(time_s=t, xy=q[:, :2], path_xy=line, reference_xy=reference[:, 0],
                reference_velocity_m_s=reference[:, 1], reference_acceleration_m_s2=reference[:, 2],
                reference_tangent=tangent, reference_phase_u=phase,
                normalized_motion_clock=np.clip((t-d['start_s'])/(d['moving_end_s']-d['start_s']), 0, 1),
                timed_error_m=np.linalg.norm(error, axis=1), geometric_error_m=projection['distance_m'],
                goal_distance_m=np.linalg.norm(q[:, :2]-d['goal_xy_m'], axis=1),
                xy_speed_m_s=np.linalg.norm(v[:, :2], axis=1),
                timed_velocity_residual_m_s=np.linalg.norm(v[:, :2]-reference[:, 1], axis=1),
                native_up_error_deg=own, saved_N_up_error_deg=own,
                absolute_tilt_deg=angle(up, np.broadcast_to([0., 0., 1.], up.shape)),
                total_angular_speed_rad_s=np.linalg.norm(v[:, 3:6], axis=1),
                world_z_speed_abs_rad_s=abs(angular[:, 2]), acceleration_50ms_3d_m_s2=acc,
                signed_cross_m=cross, signed_along_clock_m=along,
                abs_signed_cross_m=abs(cross), abs_signed_along_clock_m=abs(along))
    return result, projection

def plot(s, d, out):
    fig, axes = plt.subplots(4, 2, figsize=(13, 12))
    axes[0, 0].plot(s['path_xy'][:, 0], s['path_xy'][:, 1], '--', color='#d28a20', label='Nominal route')
    axes[0, 0].plot(s['xy'][:, 0], s['xy'][:, 1], color='#168da4', label='Recorded robot')
    axes[0, 0].set(xlabel='World X (m)', ylabel='World Y (m)', aspect='equal')
    for ax, key, scale, label in [
        (axes[0, 1], 'timed_error_m', 1000, 'Timed XY error (mm)'),
        (axes[1, 0], 'geometric_error_m', 1000, 'Nearest route distance (mm)'),
        (axes[1, 1], 'signed_cross_m', 1000, 'Phase-local cross (mm)'),
        (axes[2, 0], 'signed_along_clock_m', 1000, 'Phase-local along (mm)'),
        (axes[2, 1], 'native_up_error_deg', 1, 'Body to target (deg)'),
        (axes[3, 0], 'xy_speed_m_s', 1, 'XY speed (m/s)'),
        (axes[3, 1], 'total_angular_speed_rad_s', 180/np.pi, 'Full angular speed (deg/s)')]:
        ax.plot(s['time_s'], s[key]*scale)
        ax.set(xlabel='Physical time (s)', ylabel=label, xlim=(0, d['end_s']))
        ax.axvline(d['moving_end_s'], color='gray', ls=':')
        ax.axvspan(d['end_s']-2, d['end_s'], alpha=.1, color='gray')
    axes[0, 0].legend()
    for ax in axes.flat:
        ax.grid(alpha=.2)
    fig.suptitle('I-114 native baseline: complete recorded long-Mars route; completion is not acceptance')
    fig.tight_layout()
    fig.savefig(out / 'long-route-tracking.png', dpi=150)
    fig.savefig(out / 'long-route-tracking.pdf')
    plt.close(fig)

def run(a):
    registration = io.verify(REG)
    d = json.loads((HERE / 'definitions.json').read_text())
    case, out = a.case.resolve(), a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    inputs = {str(path.relative_to(ROOT)): io.bind(path) for path in io.input_files(case)}
    io.save(out / 'registered_before_arrays.json', dict(iteration='I-114', registration=io.bind(REG), inputs=inputs,
            scope='Only closed recorded data. No physics, controller adoption, outcome route tuning or shortened final window.'))
    fixture = io.module(BASE / 'fixture/terrain_route.py', 'i114_primary_frozen_fixture')
    path = fixture.make_route('long', 'mars')
    cd = io.timing(d, path)
    p = io.arrays(case / 'precision.npz')
    s, projection = signals(p, fixture, path, cd)
    assert len(p) == 50
    for raw, expected in [('exact_reference_xy', 'reference_xy'), ('exact_reference_velocity_m_s', 'reference_velocity_m_s'), ('exact_reference_acceleration_m_s2', 'reference_acceleration_m_s2')]:
        np.testing.assert_allclose(p[raw], s[expected], atol=1e-10, rtol=0)
    commands = OLD.core.command_metrics(p)
    assert commands['applied_bounds_ok'] and commands['clip_identity'] and commands['previous_applied_identity']
    np.testing.assert_array_equal(p['exact_input_bounds'], np.broadcast_to(d['actuation']['operating'], p['exact_input_bounds'].shape))
    summary = json.loads((case / 'summary.json').read_text())
    report = OLD.summarize(p, s, summary, cd)
    report.update(iteration='I-114', case_id=case.name, definitions=d, route_spec=path.spec(),
                  command_metrics=commands, contact_assignment=OLD.contacts(p), evidence_valid=True,
                  controller='Unchanged native LQR/momentum observer/inferred-contact FF/120ms geometric preparation; free heading',
                  legacy_fixed_initial_axis_summary_used_for_acceptance=False,
                  no_controller_change=True, no_new_physics=True, no_causal_terrain_or_improvement_claim=True)
    report['decision'] = 'PASS_DECLARED_DEMO_CASE' if report['performance_passed'] else 'LIMITATIONS_REMAIN'
    io.save(out / 'report.json', report)
    np.savez_compressed(out / 'signals.npz', **s)
    sections = io.module(HERE/'sections.py', 'i114_descriptive_section_coverage')
    sections.write(s, projection, path, d, out)
    plot(s, d, out)
    io.verify(REG)
    for name, expected in inputs.items():
        assert io.bind(ROOT / name) == expected, name
    io.save(out / 'artifact_manifest.json', {path.name: io.bind(path) for path in out.iterdir() if path.is_file()})
    print(json.dumps(dict(complete=report['complete_no_physical_failure'], passed=report['performance_passed'], failed=[row['name'] for row in report['performance_checks'] if not row['passed']])))

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--register', action='store_true')
    parser.add_argument('--case', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    register() if args.register else run(args)
