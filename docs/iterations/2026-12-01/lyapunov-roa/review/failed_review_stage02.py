#!/usr/bin/env python3
"""I-118 independent algebraic review of the saved I-116 LQR matrices.

Run from the repository root. No simulator or controller code is invoked.
"""
from pathlib import Path
import hashlib
import json
import numpy as np

ROOT = Path.cwd()
SOURCE = ROOT / 'docs/iterations/2026-12-01/poster-control-analysis/controller'
OUTPUT = Path(__file__).resolve().parent / 'report.json'
SCALES = np.array([.15, .15, .005, .15, .15, .5, 1., 1., 1.,
                   1., 1., .1, 1., 1., 1., 10., 10., 10.])
Q = np.diag([2., 2., 1., 30., 30., .01, .001, .001, .001,
             2., 2., .1, 4., 4., .05, .01, .01, .01])
R = np.diag([.3, .3, .3, 1., 1.])
D = np.array([1.5, .6, .6, .3, .3])


def binding(path):
    return dict(path=str(path.relative_to(ROOT)), bytes=path.stat().st_size,
                sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def main():
    assert not OUTPUT.exists(), 'Preserve earlier evidence; choose a fresh review directory.'
    old_report = json.loads((SOURCE / 'report.json').read_text())
    models = np.load(SOURCE / 'linear_models.npz', allow_pickle=False)
    cache = np.load(SOURCE / 'historical_control_schedule.npz', allow_pickle=False)
    representative_planes = {}
    for support, representative in old_report['selected_projections'].items():
        index = representative['index']
        T = models[f'point_{index:02d}_T']
        residuals = {}
        for name, coordinates in [('roll_roll_rate', [3, 12]), ('roll_pitch', [3, 4])]:
            E = np.eye(18)[:, coordinates]
            residuals[name] = np.linalg.norm(E - T @ T.T @ E, axis=0).tolist()
        representative_planes[support] = dict(index=index,
            phase_rad=representative['phase_rad'], reachable_rank=T.shape[1],
            scaled_coordinate_unit_vector_projection_residual_norms=residuals)

    index = 34
    prefix = f'point_{index:02d}_'
    T, P, Ac, Bc, Kc = (models[prefix + name] for name in ('T', 'P', 'Ac', 'Bc', 'Kc'))
    assert abs(cache['phase_rad'][index] - np.pi/2) < 1e-12
    F = Ac - Bc @ Kc
    Qc = T.T @ Q @ T
    W = Qc + Kc.T @ R @ Kc
    E = np.eye(18)[:, [3, 12]]
    Zrad = T.T @ (E / SCALES[:, None])
    containment = np.linalg.norm(E / SCALES[:, None] - T @ Zrad, axis=0)
    assert np.max(containment) < 1e-10
    Hrad = Zrad.T @ P @ Zrad
    Hdeg = (np.pi/180)**2 * Hrad
    margin = 1. - abs(cache['equilibrium_u'][index]) / D
    den = np.einsum('ij,ji->i', Kc, np.linalg.solve(P, Kc.T))
    # A zero-feedback actuator places no finite bound on this sublevel set.
    # Roundoff can give its nominally zero quadratic support a tiny negative value.
    levels = np.divide(margin**2, den, out=np.full(5, np.inf), where=den > 1e-20)
    c = float(min(levels))
    assert abs(c - old_report['points'][index]['input_admissible_lyapunov_level']) < 1e-14
    # Full reduced ellipse support is checked analytically, not only along the 2D section.
    maximum_normalized_command = abs(cache['equilibrium_u'][index]) / D + np.sqrt(c * den)
    assert np.max(maximum_normalized_command) < 1 + 1e-12
    residual = F.T @ P @ F - P + W
    assert np.linalg.eigvalsh(P)[0] > 0
    assert np.linalg.eigvalsh(W)[0] > 0
    assert np.linalg.norm(residual) / np.linalg.norm(P) < 1e-10

    # One explicitly declared algebraic trajectory checks the cost-to-go identity.
    # It is a matrix recurrence, not another Gazebo recovery episode.
    initial_angle_deg = float(.8 * np.sqrt(c / Hdeg[0, 0]))
    z = Zrad @ np.deg2rad([initial_angle_deg, 0.])
    initial_value = float(z @ P @ z)
    accumulated_cost = 0.
    energy = [initial_value]
    for _ in range(2000):
        command = -Kc @ z
        accumulated_cost += float(z @ Qc @ z + command @ R @ command)
        z = F @ z
        energy.append(float(z @ P @ z))
    remaining_value = float(z @ P @ z)
    telescoping_error = abs(initial_value - accumulated_cost - remaining_value)
    assert telescoping_error < 1e-10
    assert max(np.diff(energy)) <= 1e-12

    result = dict(iteration='I-118', status='pass', new_simulator_episodes=0,
        purpose='Choose a truthful physical-coordinate Lyapunov section and distinguish it from a nonlinear ROA.',
        source_bindings=[binding(SOURCE / name) for name in
                         ('report.json', 'linear_models.npz', 'historical_control_schedule.npz')],
        executed_source=binding(Path(__file__).resolve()),
        representative_plane_audit=representative_planes,
        selected_point=dict(index=index, support='belt_A', phase_rad=float(cache['phase_rad'][index]),
            state_dimension=18, reduced_dimension=len(P), equilibrium_qpos=cache['qpos'][index].tolist(),
            equilibrium_input=cache['equilibrium_u'][index].tolist(),
            design_actuator_bounds=D.tolist(), operating_belt_caps_m_s=.6,
            controller_dt_s=.005, gravity_m_s2=9.81),
        exact_coordinate_convention='x = S T z; normalized input v = D^-1 delta_u; theta/omega section has physical x[3],x[12] nonzero only.',
        cost='J = sum_{k=0}^infinity (z_k^T Qc z_k + v_k^T R v_k), Qc=T^T Q T. V=z^T P z is the optimal unconstrained fixed-linear-model cost-to-go.',
        lyapunov_identity='F^T P F-P=-(Qc+Kc^T R Kc), F=Ac-Bc Kc.',
        minimum_eigenvalue_P=float(np.linalg.eigvalsh(P)[0]),
        minimum_eigenvalue_cost_decrease=float(np.linalg.eigvalsh(W)[0]),
        identity_relative_frobenius_residual=float(np.linalg.norm(residual)/np.linalg.norm(P)),
        closed_spectral_radius=float(max(abs(np.linalg.eigvals(F)))),
        section_containment_residual_norms=containment.tolist(),
        section_H_radian_coordinates=Hrad.tolist(), section_H_degree_coordinates=Hdeg.tolist(),
        invariant_full_reduced_sublevel=c, limiting_actuator_index=int(np.argmin(levels)),
        normalized_actuator_maxima_on_full_sublevel=maximum_normalized_command.tolist(),
        section_zero_rate_angle_intercept_deg=float(np.sqrt(c/Hdeg[0,0])),
        section_zero_angle_rate_intercept_deg_s=float(np.sqrt(c/Hdeg[1,1])),
        algebraic_cost_identity_check=dict(steps=2000, horizon_s=10., initial_angle_deg=initial_angle_deg,
            initial_roll_rate_deg_s=0., initial_value=initial_value, accumulated_cost=accumulated_cost,
            terminal_value=remaining_value, absolute_telescoping_error=telescoping_error,
            maximum_value_increment=float(max(np.diff(energy)))),
        limitations=[
            'The roll/rate section is a set of initial states; trajectories need not remain in that 2D plane.',
            'The complete reduced ellipsoid is invariant under this defined homogeneous fixed linear feedback and lies inside the original design input box.',
            'This is one local design model, not the full native controller with altered error map, fixed shaft anchor, observer, scheduling, clipping and preview.',
            'The unconstrained stable linear model has global attraction in its reduced state space. The shown ellipse is a conservative actuator-admissible subset, not the maximum ROA.',
            'Lifting T P T^T to the full 18-state space yields a semidefinite matrix; it is not a positive-definite full-state certificate.',
            'The measured I-117 recovery maps remain separate nonlinear finite-time evidence. This algebraic review creates no new physical episodes.',
        ])
    OUTPUT.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(dict(status=result['status'], c=c, H_degrees=Hdeg.tolist(),
                         telescoping_error=telescoping_error), indent=2))


if __name__ == '__main__':
    main()
