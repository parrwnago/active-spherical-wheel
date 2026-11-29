"""I92 supplementary frozen-pose, two-rim kinematics check; no physics calls."""
from pathlib import Path
from datetime import datetime, timezone
import hashlib, json
import numpy as np
import mujoco
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
BASE = ROOT / 'results/baseline_trajectory_suite_20261128'
CASE = 'eight_p090_N'
INNER = BASE / 'campaign/runs' / CASE / 'child/campaign/runs' / CASE

def bind(p):
    return dict(bytes=p.stat().st_size, sha256=hashlib.sha256(p.read_bytes()).hexdigest())

def clean(v):
    if isinstance(v, dict): return {k: clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)): return [clean(x) for x in v]
    if isinstance(v, np.ndarray): return clean(v.tolist())
    if isinstance(v, np.generic): return clean(v.item())
    if isinstance(v, float) and not np.isfinite(v): return None
    return v

def save(p, v):
    with p.open('x') as f:
        json.dump(clean(v), f, indent=2, sort_keys=True, allow_nan=False)
        f.write('\n')

def main():
    precision = INNER / 'precision.npz'
    rollout = INNER / 'rollout.npz'
    provenance = INNER / 'provenance.json'
    model_path = Path(json.loads(provenance.read_text())['models']['mirror_xml'])
    first_report = HERE / 'completed_stage01/report.json'
    seal = BASE / 'campaign/outputs_sealed.json'
    sealed = json.loads(seal.read_text())
    for p in [precision, rollout, provenance]:
        assert bind(p) == sealed['files'][str(p.relative_to(BASE))]
    out = HERE / 'constraint_stage01'
    out.mkdir(exist_ok=False)
    inputs = [precision, rollout, provenance, model_path, first_report, seal]
    targets = [28., 32., 35.4, 38., 40., 42.]
    save(out / 'registered_before_arrays.json', dict(
        iteration='I-92', utc=datetime.now(timezone.utc).isoformat(),
        source={str(Path(__file__).relative_to(ROOT)): bind(Path(__file__))},
        inputs={str(p.relative_to(ROOT)): bind(p) for p in inputs},
        samples_s=targets,
        question='Does a mean XY rolling map conceal separate full-3D two-rim constraints?',
        method='Frozen-pose Jacobians only: mj_kinematics, mj_comPos, mj_jac. No mj_forward, no step, no contacts or forces recomputed.',
        approximations='One recorded pressure point per loaded shell; no-slip at both points; body angular velocity fixed to zero for feasibility comparison. Ground normal is recorded aggregate, not a stored individual contact normal. Full-3D velocity residual needs no normal assumption.',
        not_a_dynamic_causal_test=True))
    with np.load(precision, allow_pickle=False) as z:
        r = {k: z[k].copy() for k in z.files}
    with np.load(rollout, allow_pickle=False) as z:
        normal = z['ground_normal'].copy()
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    bids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in ['shell_A', 'shell_B']]
    samples = []
    for target in targets:
        i = int(np.argmin(abs(r['time_s'] - target)))
        data.qpos[:] = r['exact_qpos'][i]
        data.qvel[:] = r['exact_qvel'][i]
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        loaded = np.flatnonzero(r['truth_patch_loads_N'][i, :2] > 1e-6)
        if len(loaded) < 2:
            samples.append(dict(time_s=r['time_s'][i], loaded_shells=loaded,
                                skipped='Both shell pressure points not loaded.'))
            continue
        jacobians = []
        for j in loaded:
            J = np.zeros((3, model.nv))
            mujoco.mj_jac(model, data, J, None, r['truth_patch_points_m'][i, j], int(bids[j]))
            jacobians.append(J)
        Jall = np.vstack(jacobians)
        A = Jall[:, 6:9]
        vref = r['exact_feedback_reference_qvel'][i].copy()
        vdesired = vref[:3]
        b = np.tile(vdesired, len(loaded))
        rows_xy = np.array([3*j+k for j in range(len(loaded)) for k in [0, 1]])
        wxy = np.linalg.lstsq(A[rows_xy], -b[rows_xy], rcond=1e-7)[0]
        w3d = np.linalg.lstsq(A, -b, rcond=1e-7)[0]
        n = normal[i] / np.linalg.norm(normal[i])
        V = np.array([[1., 0.], [0., 1.], [-n[0]/n[2], -n[1]/n[2]]])
        B = np.tile(V, (len(loaded), 1))
        P = (np.eye(len(b)) - A @ np.linalg.pinv(A, rcond=1e-7)) @ B
        _, s, vh = np.linalg.svd(P, full_matrices=False)
        ref_residual = (Jall @ vref).reshape(-1, 3)
        xy_residual = (A @ wxy + b).reshape(-1, 3)
        three_d_residual = (A @ w3d + b).reshape(-1, 3)
        samples.append(dict(
            time_s=r['time_s'][i], loaded_shells=loaded,
            ground_normal_aggregate=n, desired_body_velocity_m_s=vdesired,
            desired_body_angular_velocity=vref[3:6], actual_joint_rates_rad_s=r['exact_qvel'][i, 6:9],
            native_reference_joint_rates_rad_s=vref[6:9],
            inferred_contact_native_reference_contact_velocity_m_s=ref_residual,
            inferred_contact_native_reference_normal_components_m_s=ref_residual @ n,
            truth_pressurepoint_XY_least_squares_joint_rates_rad_s=wxy,
            truth_pressurepoint_XY_least_squares_full_residual_m_s=xy_residual,
            truth_pressurepoint_XY_least_squares_normal_components_m_s=xy_residual @ n,
            truth_pressurepoint_3D_least_squares_joint_rates_rad_s=w3d,
            truth_pressurepoint_3D_least_squares_full_residual_m_s=three_d_residual,
            best_3D_no_slip_residual_norm_m_s=float(np.linalg.norm(three_d_residual)),
            native_reference_residual_norm_m_s=float(np.linalg.norm(ref_residual)),
            per_shell_actual_contact_velocity_m_s=(Jall @ data.qvel).reshape(-1, 3),
            joint_map_singular_values=A.shape and np.linalg.svd(A, compute_uv=False),
            tangent_translation_unmatchable_residual_singular_values=s,
            most_constrained_body_XY_direction=vh[0],
            least_constrained_body_XY_direction=vh[-1],
            full_stack_joint_map_m_per_rad=A,
            interpretation='Feasibility of simultaneous no-slip at two recorded mean points with fixed body angular velocity. This does not prohibit movement with body rotation, support transfer, deformation or slip.'))
    report = dict(iteration='I-92', case=CASE, samples=samples,
                  caveat='Normals are a shared recorded aggregate ground normal, not true per-contact normals. Full-3D residual avoids that normal assumption. Pressure-point averaging and no-slip idealization limit physical conclusions. No force/dynamics model evaluated.',
                  source='Recorded Gazebo/DART poses and pressure points; MuJoCo kinematics only.')
    save(out / 'report.json', report)
    frame = next(s for s in samples if abs(s['time_s']-35.4) < .001)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    residual = frame['inferred_contact_native_reference_contact_velocity_m_s'] * 1000
    for j, name in enumerate(['shell A rim', 'shell B rim']):
        ax[0].bar(np.arange(3) + .36*j, residual[j], width=.36, label=name)
    ax[0].set_xticks(np.arange(3)+.18, ['world x', 'world y', 'world z'])
    ax[0].set_ylabel('Predicted contact velocity, mm/s')
    ax[0].set_title('Native velocity reference at physical rim points')
    ax[0].legend()
    ax[1].bar(['native reference', 'best fixed-body\n3D no-slip fit'],
              [frame['native_reference_residual_norm_m_s']*1000,
               frame['best_3D_no_slip_residual_norm_m_s']*1000])
    ax[1].set_ylabel('Combined 3D residual, mm/s')
    ax[1].set_title('Both rim points constrained simultaneously')
    for a in ax: a.grid(axis='y', alpha=.25)
    fig.suptitle('I92 eight +0.9 at 35.4 s: frozen kinematics, no new physics')
    fig.tight_layout()
    fig.savefig(out / 'two_rim_constraint.png', dpi=160)
    fig.savefig(out / 'two_rim_constraint.pdf')
    plt.close(fig)
    save(out / 'artifact_manifest.json', dict(files={p.name: bind(p) for p in out.iterdir() if p.is_file()}))
    print(json.dumps(clean(frame), indent=2))

if __name__ == '__main__': main()
