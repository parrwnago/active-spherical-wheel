#!/usr/bin/env python3
"""I-116: reproducible local analysis of the I-114 native LQR design library.

This is a flat MuJoCo design-model calculation, not a Gazebo episode or a
nonlinear region-of-attraction certificate. Historical inputs are read only.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
import scipy
from scipy.linalg import solve_discrete_are

from spherical_wheel.control import design_lqr, find_equilibrium, linearize
from spherical_wheel.sim import Plant


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_WORKSPACE = ROOT / "results/mars_long_demonstration_20261129/campaign/mars_long_N/workspace/flat"
DEFAULT_OUTPUT = ROOT / "docs/iterations/2026-12-01/poster-control-analysis/controller"
SCALES = np.array([.15, .15, .005, .15, .15, .5, 1., 1., 1., 1., 1., .1, 1., 1., 1., 10., 10., 10.])
Q = np.diag([2., 2., 1., 30., 30., .01, .001, .001, .001, 2., 2., .1, 4., 4., .05, .01, .01, .01])
R = np.diag([.3, .3, .3, 1., 1.])
SUPPORTS = ("shell_A", "shell_B", "belt_A", "belt_B")
COLORS = {"shell_A": "#245c91", "shell_B": "#72a4c7", "belt_A": "#b96121", "belt_B": "#dfa864"}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def encoded(value):
    if isinstance(value, np.ndarray):
        if np.iscomplexobj(value):
            return [{"real": float(v.real), "imag": float(v.imag)} for v in value]
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Path):
        return str(value)
    raise TypeError(type(value).__name__)


def save_json(path, value):
    path.write_text(json.dumps(value, indent=2, default=encoded, allow_nan=False) + "\n")


def frozen_native_error_map(radius):
    """Flat/yaw-zero derivative of _terrain_feedback's transformed error.

    Ground height, heading and shell material angles are unregulated; shaft
    error is x/R - pitch. Observer, reference and all feedforward states are
    held fixed, so this is only the frozen feedback branch.
    """
    E = np.eye(18)
    E[[2, 5, 6, 7, 8]] = 0.
    E[6, 0] = 1. / radius
    E[6, 4] = -1.
    return E


def spectrum(matrix):
    eig = np.linalg.eigvals(matrix)
    neutral = np.abs(eig - 1.) <= 1e-6
    return dict(eigenvalues=eig, spectral_radius=float(max(abs(eig))),
                neutral_mode_count=int(sum(neutral)),
                nonneutral_spectral_radius=float(max(abs(eig[~neutral]))),
                growing_mode_count=int(sum(abs(eig) > 1.00001)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=DEFAULT_WORKSPACE)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    out = args.output.resolve()
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f"Refusing to overwrite completed/source evidence: {out}")
    out.mkdir(parents=True, exist_ok=True)
    workspace = args.workspace.resolve()
    cache_path = workspace / "control_schedule.npz"
    model_path = workspace / "model.xml"
    with np.load(cache_path, allow_pickle=False) as z:
        cache = {key: np.array(z[key], copy=True) for key in z.files}
    metadata = json.loads(str(cache.pop("metadata_json").item()))
    provenance = metadata["provenance"]
    source_paths = [Path(__file__).resolve(), *(ROOT / "src/spherical_wheel" / name
                    for name in provenance["source_sha256"]),
                    ROOT / "src/spherical_wheel/offroad_control.py"]
    source_dir = out / "source"
    bindings = []
    for path in source_paths:
        target = source_dir / path.relative_to(ROOT)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, target)
        bindings.append(dict(path=str(path.relative_to(ROOT)), sha256=sha(path),
                             snapshot=str(target.relative_to(out))))
    shutil.copyfile(cache_path, out / "historical_control_schedule.npz")
    save_json(out / "historical_cache_metadata.json", metadata)
    current_matches = {name: sha(ROOT / "src/spherical_wheel" / name) == digest
                       for name, digest in provenance["source_sha256"].items()}
    assert all(current_matches.values()), current_matches
    assert sha(model_path) == provenance["model_xml_sha256"]
    assert mujoco.__version__ == provenance["mujoco_version"]
    save_json(out / "registration.json", dict(
        iteration="I-116", status="implemented; registered before new linear calculations",
        baseline="I-114 Mars long demonstration; exact recorded flat design cache",
        git_head=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        cache=dict(path=str(cache_path.relative_to(ROOT)), sha256=sha(cache_path)),
        model=dict(path=str(model_path.relative_to(ROOT)), sha256=sha(model_path)),
        source_bindings=bindings, current_design_sources_match_cache=current_matches,
        versions=dict(mujoco=mujoco.__version__, numpy=np.__version__, scipy=scipy.__version__),
        epsilon=1e-5, ordinary_anchor_phase_rad=-1.,
        new_physics_episodes=0,
        scope="New local complete-step finite differences at historical equilibria. No nonlinear campaign or native full-loop linearization."))
    plant = Plant(config=provenance["configuration"], model_path=model_path)
    anchor = find_equilibrium(plant, -1.)
    anchor_design = design_lqr(plant, anchor)
    E = frozen_native_error_map(float(plant.config["geometry"]["sphere_radius_m"]))
    rows, arrays, projections = [], {}, {}
    selected = {}
    for support, phase in (("shell_A", .3), ("shell_B", -1.), ("belt_A", np.pi/2), ("belt_B", -1.6)):
        candidates = [i for i in range(len(cache["phase_rad"])) if
                      ("belt_" if cache["regime_code"][i] else "shell_") +
                      ("B" if cache["side_code"][i] else "A") == support]
        selected[support] = min(candidates, key=lambda i: abs(cache["phase_rad"][i] - phase))
    for i, phase in enumerate(cache["phase_rad"]):
        eq = dict(qpos=cache["qpos"][i], qvel=cache["qvel"][i], u=cache["equilibrium_u"][i])
        A, B, f0 = linearize(plant, eq, epsilon=1e-5)
        As = A * SCALES[None, :] / SCALES[:, None]
        Bs = B * plant.bounds[None, :] / SCALES[:, None]
        reach = Bs.copy()
        for _ in range(A.shape[0]):
            reach = np.column_stack((reach, As @ reach[:, -Bs.shape[1]:]))
        U, singular, _ = np.linalg.svd(reach, full_matrices=False)
        rank = int(np.sum(singular > max(singular[0] * 1e-8, 1e-10)))
        T, Tn = U[:, :rank], U[:, rank:]
        Ac, Bc, Qc = T.T @ As @ T, T.T @ Bs, T.T @ Q @ T
        P = solve_discrete_are(Ac, Bc, Qc, R)
        Kc = np.linalg.solve(R + Bc.T @ P @ Bc, Bc.T @ P @ Ac)
        K = plant.bounds[:, None] * (Kc @ T.T) / SCALES[None, :]
        F = Ac - Bc @ Kc
        residual = F.T @ P @ F - P + Qc + Kc.T @ R @ Kc
        margins = 1. - abs(eq["u"]) / plant.bounds
        PinvKt = np.linalg.solve(P, Kc.T)
        den = np.einsum("ij,ji->i", Kc, PinvKt)
        levels = np.divide(margins**2, den, out=np.full(5, np.inf), where=den > 1e-20)
        cmax = float(min(levels))
        support = ("belt_" if cache["regime_code"][i] else "shell_") + ("B" if cache["side_code"][i] else "A")
        Knative = cache["K"][i].copy()
        Knative[0] = anchor_design["K"][0]
        Knative = Knative @ E
        local = spectrum(A - B @ cache["K"][i])
        branch = spectrum(A - B @ Knative)
        row = dict(index=i, phase_rad=float(phase), support=support,
                   reachable_rank=rank, reduced_closed_spectral_radius=float(max(abs(np.linalg.eigvals(F)))),
                   cached_design_full=local, frozen_native_feedback_branch=branch,
                   cached_gain_max_abs_difference=float(np.max(abs(K - cache["K"][i]))),
                   cached_spectral_radius_abs_difference=abs(local["spectral_radius"] - cache["spectral_radius"][i]),
                   reduced_lyapunov_relative_frobenius_residual=float(np.linalg.norm(residual) / np.linalg.norm(P)),
                   reachable_subspace_leakage_norm=float(np.linalg.norm(Tn.T @ As @ T, ord=2)),
                   minimum_P_eigenvalue=float(np.linalg.eigvalsh(P)[0]),
                   homogeneous_model_offset_norm=float(np.linalg.norm(f0)),
                   input_admissible_lyapunov_level=cmax,
                   limiting_input=plant.input_names[int(np.argmin(levels))],
                   command_boundary_max_normalized=float(max(abs(eq["u"]) / plant.bounds + np.sqrt(cmax * den))),
                   linear_model_only=True)
        rows.append(row)
        for name, value in dict(A=A, B=B, K_cached=cache["K"][i], K_native_frozen=Knative,
                                T=T, P=P, Ac=Ac, Bc=Bc, Kc=Kc, f0=f0).items():
            arrays[f"point_{i:02d}_{name}"] = value
        if selected[support] == i:
            # Projection, NOT a pure-roll section or a tested recovery region.
            C = (SCALES[:, None] * T)[[3, 12]] * (180. / np.pi)
            projection = cmax * C @ np.linalg.solve(P, C.T)
            projections[support] = dict(index=i, phase_rad=float(phase), covariance=projection)
    assert max(row["cached_gain_max_abs_difference"] for row in rows) < 1e-8
    assert all(row["minimum_P_eigenvalue"] > 0 for row in rows)
    assert all(row["reduced_closed_spectral_radius"] < 1 for row in rows)
    assert max(row["reduced_lyapunov_relative_frobenius_residual"] for row in rows) < 1e-10
    assert max(row["command_boundary_max_normalized"] for row in rows) < 1 + 1e-10
    np.savez_compressed(out / "linear_models.npz", **arrays, error_map=E, anchor_K=anchor_design["K"])
    save_json(out / "report.json", dict(
        iteration="I-116", status="analyzed", episodes=0, linearization_count=len(rows),
        baseline="I-114 unchanged native N; original design limits 1.5/0.6/0.6 N m and 0.3/0.3 m/s",
        operating_belt_cap_note="I-114 uses 0.6 m/s live belt caps; original library/gains were designed at 0.3 m/s, which is used here.",
        simulator="MuJoCo 3.16.0 flat analytic-clipped-floor design template; not Gazebo/DART terrain dynamics",
        controller_interval_s=plant.dt,
        assumptions=["Each calculation holds a single support and operating point fixed.",
                     "LQR identity and input ellipsoid concern the reduced homogeneous discrete linear model only.",
                     "Native feedback branch freezes all observer, reference, support, feedforward, preview and fade states.",
                     "The branch applies the -1 rad anchor shaft row; height/yaw/shell material errors are zero; rolling shaft error is x/R-pitch.",
                     "No common Lyapunov function, nonlinear remainder bound, switching guarantee or Gazebo ROA is computed.",
                     "A 2D ellipsoid projection includes other state coordinates and is not an initial-condition recovery map."],
        accepted_design_points=metadata["accepted_points"], historical_attempts=metadata["attempted_points"],
        historical_rejections=metadata["rejected_points"],
        summary=dict(reachable_rank_range=[min(r["reachable_rank"] for r in rows), max(r["reachable_rank"] for r in rows)],
                     reduced_rho_range=[min(r["reduced_closed_spectral_radius"] for r in rows), max(r["reduced_closed_spectral_radius"] for r in rows)],
                     full_neutral_counts=sorted(set(r["cached_design_full"]["neutral_mode_count"] for r in rows)),
                     native_branch_neutral_counts=sorted(set(r["frozen_native_feedback_branch"]["neutral_mode_count"] for r in rows)),
                     native_branch_max_full_radius=max(r["frozen_native_feedback_branch"]["spectral_radius"] for r in rows),
                     native_branch_growing_point_count=sum(r["frozen_native_feedback_branch"]["growing_mode_count"] > 0 for r in rows),
                     gain_max_abs_difference=max(r["cached_gain_max_abs_difference"] for r in rows),
                     lyapunov_max_relative_residual=max(r["reduced_lyapunov_relative_frobenius_residual"] for r in rows),
                     maximum_reachable_subspace_leakage_norm=max(r["reachable_subspace_leakage_norm"] for r in rows)),
        selected_projections=projections, points=rows))
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11,
                         "axes.spines.top": False, "axes.spines.right": False,
                         "svg.fonttype": "none", "pdf.fonttype": 42})
    fig, ax = plt.subplots(figsize=(7.4, 4.1), constrained_layout=True)
    for support in SUPPORTS:
        group = [r for r in rows if r["support"] == support]
        ax.scatter([r["phase_rad"] for r in group],
                   [r["reduced_closed_spectral_radius"] for r in group],
                   color=COLORS[support], s=30, label=support.replace("_", " "))
    ax.axhline(1, color="#a83030", linestyle="--", linewidth=1.3, label="unit circle")
    ax.set(xlabel="Shaft phase at design equilibrium (rad)", ylabel="Largest reduced closed-loop |λ|",
           title="Local LQR contracts the reachable dynamics")
    ax.set_ylim(.975, 1.0018)
    ax.grid(alpha=.18)
    ax.legend(ncol=3, loc="lower center", fontsize=9)
    fig.savefig(out / "local_lqr_stability.svg")
    fig.savefig(out / "local_lqr_stability.pdf")
    fig.savefig(out / "local_lqr_stability.png", dpi=220)
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(12.4, 4.7), constrained_layout=True)
    theta = np.linspace(0, 2*np.pi, 400)
    for support, p in projections.items():
        eig, vectors = np.linalg.eigh(p["covariance"])
        ellipse = vectors @ (np.sqrt(eig)[:, None] * np.array([np.cos(theta), np.sin(theta)]))
        axes[0].plot(*ellipse, color=COLORS[support], label=f'{support.replace("_", " ")} ({p["phase_rad"]:.2f} rad)')
    axes[0].set(xlabel="Roll projection (deg)", ylabel="Roll-rate projection (deg/s)",
                title="Input-admissible LQR ellipsoid projections")
    axes[0].legend(fontsize=9)
    for support in SUPPORTS:
        group = [r for r in rows if r["support"] == support]
        axes[1].scatter([r["phase_rad"] for r in group],
                        [r["frozen_native_feedback_branch"]["nonneutral_spectral_radius"] for r in group],
                        color=COLORS[support], s=25)
    axes[1].axhline(1, color="#a83030", linestyle="--")
    axes[1].set(xlabel="Shaft phase at design equilibrium (rad)", ylabel="Largest non-neutral |λ|",
                title="Frozen native feedback branch; other terms fixed")
    for a in axes:
        a.grid(alpha=.18)
    fig.suptitle("Linear model diagnostics — not a nonlinear region of attraction", fontsize=13)
    fig.savefig(out / "linear_diagnostics.pdf")
    fig.savefig(out / "linear_diagnostics.svg")
    fig.savefig(out / "linear_diagnostics.png", dpi=180)
    plt.close(fig)
    print(json.dumps(json.loads((out / "report.json").read_text())["summary"], indent=2))


if __name__ == "__main__":
    main()
