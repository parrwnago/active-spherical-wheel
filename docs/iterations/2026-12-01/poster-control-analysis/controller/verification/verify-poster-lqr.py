#!/usr/bin/env python3
"""Independent checks on I-116 local matrices and implemented error mapping."""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import shutil
from types import SimpleNamespace

import numpy as np
from spherical_wheel.offroad_control import OffroadController, OffroadParams
from spherical_wheel.sim import Plant


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analysis", type=Path, default=Path("docs/iterations/2026-12-01/poster-control-analysis/controller"))
    args = parser.parse_args()
    base = args.analysis.resolve()
    out = base / "verification"
    out.mkdir(exist_ok=False)
    shutil.copyfile(__file__, out / "verify-poster-lqr.py")
    report = json.loads((base / "report.json").read_text())
    registration = json.loads((base / "registration.json").read_text())
    metadata = json.loads((base / "historical_cache_metadata.json").read_text())
    qdiag = np.array([2, 2, 1, 30, 30, .01, .001, .001, .001, 2, 2, .1, 4, 4, .05, .01, .01, .01])
    rdiag = np.array([.3, .3, .3, 1., 1.])
    bounds = np.array(metadata["provenance"]["input_bounds"])
    algebra = []
    with np.load(base / "linear_models.npz", allow_pickle=False) as z, np.load(base / "historical_control_schedule.npz", allow_pickle=False) as cache:
        for row in report["points"]:
            i = row["index"]
            get = lambda name: z[f"point_{i:02d}_{name}"]
            A, B, K, T, P, Ac, Bc, Kc = (get(name) for name in ("A", "B", "K_cached", "T", "P", "Ac", "Bc", "Kc"))
            F = Ac - Bc @ Kc
            L = T.T @ (qdiag[:, None] * T) + Kc.T @ (rdiag[:, None] * Kc)
            # A different scalar reduction of the Lyapunov identity.
            rng = np.random.default_rng(116000 + i)
            zs = rng.normal(size=(50, len(P)))
            delta = np.einsum("ni,ij,nj->n", zs @ F.T, P, zs @ F.T) - np.einsum("ni,ij,nj->n", zs, P, zs)
            expected = -np.einsum("ni,ij,nj->n", zs, L, zs)
            relative = max(abs(delta - expected)) / max(1., max(abs(expected)))
            assert relative < 1e-8
            assert max(delta) < 0.
            # Explicit maximizing state for each actuator's ellipsoid support.
            c = row["input_admissible_lyapunov_level"]
            margins = 1. - abs(cache["equilibrium_u"][i]) / bounds
            worst = 0.
            for j in range(5):
                direction = np.linalg.solve(P, Kc[j])
                energy = float(direction @ P @ direction)
                if energy > 1e-20:
                    boundary = direction * np.sqrt(c / energy)
                    demand = abs(float(Kc[j] @ boundary))
                    assert demand <= margins[j] + 1e-10
                    worst = max(worst, demand + abs(cache["equilibrium_u"][i, j]) / bounds[j])
            assert abs(worst - 1.) < 1e-9
            rho = max(abs(np.linalg.eigvals(A - B @ K)))
            assert abs(rho - row["cached_design_full"]["spectral_radius"]) < 1e-12
            algebra.append(dict(index=i, sampled_energy_identity_relative_error=float(relative),
                                boundary_worst_normalized_command=float(worst)))

        plant = Plant(config=metadata["provenance"]["configuration"], model_path=registration["model"]["path"])
        mapping = []
        for support, selection in report["selected_projections"].items():
            i = selection["index"]
            controller = OffroadController.__new__(OffroadController)
            controller.plant = plant
            controller.params = OffroadParams(mode="hardware", support_feedforward=0.)
            controller.ordinary = {"equilibrium": {"u": cache["equilibrium_u"][i]}, "design": {"K": z["anchor_K"]}}
            controller.feedback = SimpleNamespace(_gain=lambda phase, loads, i=i: cache["K"][i].copy())
            import mujoco
            controller.carrier_id = mujoco.mj_name2id(plant.model, mujoco.mjtObj.mjOBJ_BODY, "carrier")
            controller.radius = plant.config["geometry"]["sphere_radius_m"]
            controller._held, controller._yaw_error = None, None
            controller.support_torque = lambda normal, loads: np.zeros(5)
            def evaluate(dx):
                plant.reset(qpos=cache["qpos"][i], qvel=cache["qvel"][i])
                plant.perturb(dx)
                return controller._terrain_feedback(cache["qpos"][i], cache["qvel"][i], np.zeros(5),
                    np.array([0., 0., 1.]), {"loads_N": {support: 1.}}, True)
            eps = 1e-7
            derror, dcommand = [], []
            for direction in np.eye(18):
                up, dp = evaluate(eps * direction)
                um, dm = evaluate(-eps * direction)
                derror.append((dp["error"] - dm["error"]) / (2 * eps))
                dcommand.append((up - um) / (2 * eps))
            de = np.array(derror).T
            du = np.array(dcommand).T
            error_difference = float(np.max(abs(de - z["error_map"])))
            command_difference = float(np.max(abs(du + z[f"point_{i:02d}_K_native_frozen"])))
            assert error_difference < 1e-8
            assert command_difference < 1e-7
            mapping.append(dict(index=i, support=support, error_jacobian_max_abs_error=error_difference,
                                command_jacobian_max_abs_error=command_difference))
    result = dict(status="pass", iteration="I-116", linear_points=80, direct_native_branch_points=4,
                  independent_physics_episodes=0,
                  scope="Algebraic audit of all 80 local models and finite differences of actual _terrain_feedback at four declared representative points, with gain/other branches held fixed.",
                  script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  algebra=algebra, implemented_error_map=mapping)
    (out / "report.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(dict(status=result["status"], linear_points=80, direct_native_branch_points=4,
                          max_error_map_error=max(v["error_jacobian_max_abs_error"] for v in mapping),
                          max_command_jacobian_error=max(v["command_jacobian_max_abs_error"] for v in mapping)), indent=2))


if __name__ == "__main__":
    main()
