"""I-92 exact pressure-point velocity decomposition: kinematics, never dynamics.

Components describe measured coupled motion, not independent force causes.
No belt material velocity is added: per-contact tangent normals are not logged.
"""
from pathlib import Path
from datetime import datetime, timezone
import json
import hashlib
import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
BASE = ROOT / 'results/baseline_trajectory_suite_20261128'
NAMES = ['shell_A', 'shell_B', 'belt_A', 'belt_B']
SELECT = {f'{route}_{phase}_N': ([35.4, 103.9] if route == 'eight' else [20.8, 22.4])
          for route in ['straight', 'eight'] for phase in ['m100', 'p030', 'p090']}


def digest(p):
    return {'bytes': p.stat().st_size, 'sha256': hashlib.sha256(p.read_bytes()).hexdigest()}


def write(p, value):
    with p.open('x') as f:
        json.dump(value, f, indent=2, allow_nan=False)
        f.write('\n')


def forbidden(*args, **kwargs):
    raise RuntimeError('Dynamics/contacts forbidden in this offline kinematics audit')


def main():
    for key in ['mj_step', 'mj_step1', 'mj_step2', 'mj_forward', 'mj_inverse', 'mj_contactForce']:
        setattr(mujoco, key, forbidden)
    out = HERE / 'point_motion_stage01'
    out.mkdir(exist_ok=False)
    sealpath = BASE / 'campaign/outputs_sealed.json'
    seal = json.loads(sealpath.read_text())
    inputs = {str(sealpath.relative_to(ROOT)): digest(sealpath)}
    paths = {}
    for case in SELECT:
        inner = BASE / 'campaign/runs' / case / 'child/campaign/runs' / case
        p, provenance = inner / 'precision.npz', inner / 'provenance.json'
        for file in [p, provenance]:
            assert digest(file) == seal['files'][str(file.relative_to(BASE))]
            inputs[str(file.relative_to(ROOT))] = digest(file)
        model = Path(json.loads(provenance.read_text())['models']['mirror_xml'])
        assert digest(model) == seal['files'][str(model.relative_to(BASE))]
        inputs[str(model.relative_to(ROOT))] = digest(model)
        paths[case] = p, model
    write(out / 'registered_before_arrays.json', {
        'iteration': 'I-92', 'utc': datetime.now(timezone.utc).isoformat(),
        'source': {str(Path(__file__).relative_to(ROOT)): digest(Path(__file__))},
        'inputs': inputs, 'selection': SELECT,
        'method': 'Known mirror model Jacobians at supplied physical pressure points; separate measured root tilt/spin and joint components. No contact/dynamics solve.',
        'limits': 'Velocity identity, not force attribution. Pressure centroids are evaluated at state q; manifold motion is not a tracked material point. Belt material term omitted because actual per-contact normal unavailable.'})
    report = {'iteration': 'I-92', 'mujoco_version': mujoco.__version__, 'cases': {}}
    for case, (path, modelpath) in paths.items():
        with np.load(path, allow_pickle=False) as z:
            t, q, v, loads, points, reference = [z[k] for k in ['time_s', 'exact_qpos', 'exact_qvel', 'truth_patch_loads_N', 'truth_patch_points_m', 'exact_reference_velocity_m_s']]
        model = mujoco.MjModel.from_xml_path(str(modelpath))
        data = mujoco.MjData(model)
        fork = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'fork')
        bodies = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) for name in ['shell_A', 'shell_B', 'carrier', 'carrier']]
        rows = []
        for target in SELECT[case]:
            i = int(np.argmin(abs(t - target)))
            assert abs(t[i] - target) < 1e-8
            data.qpos[:] = q[i]
            data.qvel[:] = v[i]
            mujoco.mj_kinematics(model, data)
            mujoco.mj_comPos(model, data)
            rotation = data.xmat[fork].reshape(3, 3)
            omega = rotation @ v[i, 3:6]
            tangent = reference[i] / np.linalg.norm(reference[i])
            normal2 = np.array([-tangent[1], tangent[0]])
            patches = []
            for j, load in enumerate(loads[i]):
                if load <= .1:
                    continue
                J = np.zeros((3, model.nv))
                mujoco.mj_jac(model, data, J, None, points[i, j], bodies[j])
                r = points[i, j] - data.xpos[fork]
                tilt = np.cross([omega[0], omega[1], 0.], r)
                spin = np.cross([0., 0., omega[2]], r)
                shaft, shell_a, shell_b = [J[:, k] * v[i, k] for k in [6, 7, 8]]
                parts = {'root_translation': v[i, :3], 'root_horizontal_angular_motion': tilt,
                         'root_vertical_spin': spin, 'shaft_joint': shaft,
                         'shell_A_joint': shell_a, 'shell_B_joint': shell_b}
                point_velocity = J @ v[i]
                error = float(np.max(np.abs(sum(parts.values()) - point_velocity)))
                angular_error = float(np.max(np.abs(tilt + spin - J[:, 3:6] @ v[i, 3:6])))
                assert error < 1e-12 and angular_error < 1e-12
                patches.append({'family': NAMES[j], 'pressure_load_N': float(load),
                                'world_velocity_components_m_s': {key: value.tolist() for key, value in parts.items()},
                                'pathnormal_components_mm_s': {key: float(1000 * normal2 @ value[:2]) for key, value in parts.items()},
                                'contact_body_point_velocity_m_s': point_velocity.tolist(),
                                'identity_max_abs_error': error, 'angular_identity_error': angular_error})
            rows.append({'time_s': float(t[i]), 'root_omega_world_rad_s': omega.tolist(), 'patches': patches})
        report['cases'][case] = rows
    write(out / 'report.json', report)
    write(out / 'artifact_manifest.json', {'files': {p.name: digest(p) for p in sorted(out.iterdir()) if p.is_file()}})
    print(json.dumps({'output': str(out), 'cases': list(report['cases']), 'status': 'kinematic identities passed'}))


if __name__ == '__main__':
    main()
