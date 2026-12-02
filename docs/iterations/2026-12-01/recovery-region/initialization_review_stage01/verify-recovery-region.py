#!/usr/bin/env python3
"""Independent I-117 geometry and recorded-metric checks; no physical rollout."""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
from pathlib import Path
import shutil

import numpy as np
from scipy.spatial.transform import Rotation

from spherical_wheel.gazebo.model_sdf import RIM_CAPSULE_RADIUS, rim_segments
from spherical_wheel.model import _fork_shapes


ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / "docs/iterations/2026-12-01/poster-control-analysis/controller/historical_control_schedule.npz"
SUPPORT_PHASES = {"shell_A": .3, "shell_B": -1., "belt_A": np.pi/2, "belt_B": -1.6}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def rx(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


def ry(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


def quaternion_matrix(q):
    return Rotation.from_quat(np.r_[q[1:], q[0]]).as_matrix()


def check_geometry(cache_path):
    with np.load(cache_path, allow_pickle=False) as archive:
        metadata = json.loads(str(archive["metadata_json"]))
        config = metadata["provenance"]["configuration"]
        phase, qpos = archive["phase_rad"], archive["qpos"]
        nominal = {name: qpos[np.argmin(abs(phase - selected))].copy()
                   for name, selected in SUPPORT_PHASES.items()}
    g = config["geometry"]
    radius, gap = g["sphere_radius_m"], g["equatorial_gap_half_m"]
    polar = radius*np.cos(np.deg2rad(g["polar_cap_angle_deg"]))
    starts, ends = rim_segments(config)
    endpoints = np.concatenate([starts, ends])
    corners = np.array(list(itertools.product([-.5, .5], repeat=3)))
    boxes = {shape["name"]: np.asarray(shape["pos"]) + corners*np.asarray(shape["size"])
             for shape in _fork_shapes(config)}
    rows = []
    for family, q in nominal.items():
        for roll_deg, pitch_deg in itertools.product(range(-8, 9, 2), repeat=2):
            root_rotation = quaternion_matrix(q[3:7]) @ ry(np.deg2rad(pitch_deg)) @ rx(np.deg2rad(roll_deg))
            carrier_rotation = root_rotation @ ry(q[7])
            axial = -radius*carrier_rotation[2, 0]
            sign = -1 if family.endswith("B") else 1
            lower, upper = (gap, polar) if family.startswith("shell") else (polar, radius)
            signed_axial = sign*axial
            membership = lower - 1e-12 <= signed_axial <= upper + 1e-12
            body_gaps = {name: float(radius+min((vertices @ root_rotation.T)[:, 2]))
                         for name, vertices in boxes.items()}
            rim_gaps = {}
            for side, shell_index in (("A", 8), ("B", 9)):
                points = endpoints.copy()
                points[:, 0] *= 1 if side == "A" else -1
                shell_rotation = carrier_rotation @ rx(q[shell_index])
                rim_gaps[side] = float(radius+min((points @ shell_rotation.T)[:, 2])-RIM_CAPSULE_RADIUS)
            assert membership, (family, roll_deg, pitch_deg, signed_axial)
            assert min(body_gaps.values()) > 0, (family, roll_deg, pitch_deg, body_gaps)
            assert min(rim_gaps.values()) > -1e-10, (family, roll_deg, pitch_deg, rim_gaps)
            rows.append({"support": family, "roll_deg": roll_deg, "pitch_deg": pitch_deg,
                         "nominal_phase_rad": float(q[7]), "signed_patch_axial_m": float(signed_axial),
                         "patch_lower_margin_m": float(signed_axial-lower),
                         "patch_upper_margin_m": float(upper-signed_axial),
                         "minimum_rim_clearance_at_z_R_m": min(rim_gaps.values()),
                         "minimum_fork_clearance_at_z_R_m": min(body_gaps.values()),
                         "nominal_MuJoCo_compression_m": float(radius-q[2]),
                         "sphere_tangent_root_z_m": radius, "spherical_patch_member": True})
    return {"status": "pass", "iteration": "I-117", "scope": "Independent analytical geometry only; zero simulated episodes.",
            "conditions": "R_nominal Ry(delta_pitch) Rx(delta_roll), fixed shaft/shell angles, root XY=0 and z=R; flat plane z=0.",
            "cache": {"path": str(cache_path.relative_to(ROOT)), "sha256": sha(cache_path)},
            "config": config, "grid_points": len(rows),
            "minimum_rim_clearance_m": min(row["minimum_rim_clearance_at_z_R_m"] for row in rows),
            "minimum_fork_clearance_m": min(row["minimum_fork_clearance_at_z_R_m"] for row in rows),
            "body_roll_rate_frame": "MuJoCo free-joint qvel[3:6] is body frame; GazeboPlant._push rotates it to world.",
            "reset_qualification": "Gazebo reset advances a 1us step with belts idle and penetration correction disabled; requested and actual starts must both be recorded.",
            "initial_load_qualification": "Tangency does not guarantee positive force at the reset sample. Intended geometric support and measured loaded support are distinct.",
            "rows": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=CACHE)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(__file__, args.output / "verify-recovery-region.py")
    report = check_geometry(args.cache.resolve())
    report["source_sha256"] = sha(__file__)
    (args.output / "geometry_report.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps({key: report[key] for key in ("status", "grid_points", "minimum_rim_clearance_m", "minimum_fork_clearance_m")}))


if __name__ == "__main__":
    main()
