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


def check_campaign(campaign):
    """Read-only audit of initialization, provenance and saved trial metrics."""
    protocol = json.loads((campaign / "protocol.json").read_text())
    planned = json.loads((campaign / "cases.json").read_text())["cases"]
    by_id = {row["case_id"]: row for row in planned}
    assert len(by_id) == len(planned) == 468
    assert sum("tilt" in row["views"] for row in planned) == 324
    assert sum("rate" in row["views"] for row in planned) == 162
    assert sum(len(row["views"]) == 2 for row in planned) == 18
    assert sum(row["nominal"] for row in planned) == 4
    assert protocol["anchor_phase_rad"] == -1.
    assert protocol["control_dt_s"] == .005 and protocol["physics_dt_s"] == .001
    assert protocol["horizon_s"] == 10. and protocol["final_window_s"] == 2.
    assert protocol["controller_parameters"]["mode"] == "hardware"
    assert protocol["controller_parameters"]["synchronize"]
    np.testing.assert_array_equal(protocol["design_bounds"], [1.5, .6, .6, .3, .3])
    np.testing.assert_array_equal(protocol["operating_bounds"], [1.5, .6, .6, .6, .6])
    checked_bindings = 0
    for entry in protocol["inputs"] + protocol["plugin_bindings"]:
        assert sha(ROOT / entry["path"]) == entry["sha256"], entry["path"]
        checked_bindings += 1
    current_source_matches = {}
    for entry in protocol["source_bindings"]:
        assert sha(campaign / "source" / entry["path"]) == entry["sha256"]
        current_source_matches[entry["path"]] = sha(ROOT / entry["path"]) == entry["sha256"]
        checked_bindings += 1
    np.testing.assert_equal(sha(campaign / "historical_control_schedule.npz"), protocol["inputs"][0]["sha256"])
    with np.load(campaign / "historical_control_schedule.npz", allow_pickle=False) as archive:
        nominal = {family: archive["qpos"][info["index"]].copy()
                   for family, info in protocol["nominal_supports"].items()}
    for row in planned:
        q = np.asarray(row["initial_qpos"])
        v = np.asarray(row["initial_qvel"])
        original = nominal[row["support"]]
        expected = quaternion_matrix(original[3:7]) @ ry(np.deg2rad(row["pitch_deg"])) @ rx(np.deg2rad(row["roll_deg"]))
        np.testing.assert_allclose(quaternion_matrix(q[3:7]), expected, atol=2e-15, rtol=0)
        np.testing.assert_array_equal(q[:3], [0., 0., .12])
        np.testing.assert_array_equal(q[7:], original[7:])
        target_v = np.zeros(9)
        target_v[3] = np.deg2rad(row["roll_rate_deg_s"])
        np.testing.assert_array_equal(v, target_v)
    checked, invalid = [], []
    for directory in sorted((campaign / "cases").glob("*")):
        if not directory.is_dir():
            continue
        cid = directory.name
        assert cid in by_id, cid
        if not (directory / "summary.json").exists():
            exits = []
            for path in sorted(campaign.glob(f"batch_*/{cid}.exit.json")):
                receipt = json.loads(path.read_text())
                assert receipt["case_id"] == cid
                exits.append({"path": str(path.relative_to(ROOT)), "sha256": sha(path),
                              "returncode": receipt["returncode"]})
            failed_process = any(row["returncode"] != 0 for row in exits)
            error_present = (directory / "error.json").exists()
            error = json.loads((directory / "error.json").read_text()) if error_present else {}
            state = "invalid_incomplete" if failed_process or error_present or exits else "pending_or_unclosed"
            invalid.append({"case_id": cid, "state": state, "process_exit_receipts": exits,
                            "error_file_present": error_present,
                            "initialization_payload_in_error": error.get("initialization") is not None,
                            "partial_control_rows": error.get("partial_rows"),
                            "initialized_before_control_present": (directory / "initialized_before_control.json").exists(),
                            "raw_or_partial_states_preserved": any((directory/name).exists() for name in ("rollout.npz", "partial_rollout.npz")),
                            "interpretation": "No completed physical outcome inferred from process exit or setup files."})
            continue
        case = by_id[cid]
        summary = json.loads((directory / "summary.json").read_text())
        init = json.loads((directory / "initialized_before_control.json").read_text())
        registration = json.loads((directory / "registered_before_setup.json").read_text())
        manifest = json.loads((directory / "artifact_manifest.json").read_text())
        assert registration["protocol_sha256"] == sha(campaign / "protocol.json")
        assert registration["cases_manifest_sha256"] == sha(campaign / "cases.json")
        runner_binding = next(row for row in protocol["source_bindings"] if row["path"] == "scripts/run-recovery-region.py")
        assert registration["source_sha256"] == runner_binding["sha256"]
        for entry in manifest["files"]:
            assert sha(ROOT / entry["path"]) == entry["sha256"], entry["path"]
        assert init["ordinary_phase_rad"] == -1.
        np.testing.assert_array_equal(init["requested_qpos"], case["initial_qpos"])
        np.testing.assert_array_equal(init["requested_qvel"], case["initial_qvel"])
        np.testing.assert_array_equal(init["actual_nominal_joints"], case["initial_qpos"][7:])
        q_error = np.max(abs(np.asarray(init["actual_qpos"]) - init["requested_qpos"]))
        v_error = np.max(abs(np.asarray(init["actual_qvel"]) - init["requested_qvel"]))
        assert q_error == init["qpos_max_abs_reset_error"]
        assert v_error == init["qvel_max_abs_reset_error"]
        velocity_error = np.asarray(init["actual_qvel"])-init["requested_qvel"]
        velocity_metrics = {"linear_norm_m_s": float(np.linalg.norm(velocity_error[:3])),
                            "body_angular_norm_rad_s": float(np.linalg.norm(velocity_error[3:6])),
                            "internal_joint_max_abs_rad_s": float(np.max(abs(velocity_error[6:])))}
        if "reset_velocity_validation" in protocol:
            assert init["reset_velocity_limits"] == protocol["reset_velocity_validation"]
            for key, value in velocity_metrics.items():
                assert value == init["reset_velocity_metrics"][key]
                assert value < protocol["reset_velocity_validation"][key]
        else:
            assert v_error < .001
        with np.load(directory / "rollout.npz", allow_pickle=False) as archive:
            r = {key: archive[key].copy() for key in archive.files}
        np.testing.assert_array_equal(r["qpos"][0], init["actual_qpos"])
        np.testing.assert_array_equal(r["qvel"][0], init["actual_qvel"])
        n = len(r["time_s"])
        np.testing.assert_allclose(r["time_s"], .005*np.arange(n), atol=1e-9, rtol=0)
        np.testing.assert_array_equal(r["reference_xy"], np.zeros((n, 2)))
        np.testing.assert_array_equal(r["input_bounds"], np.tile(protocol["operating_bounds"], (n, 1)))
        assert r["command_held_after_row"][:-1].all()
        assert not r["command_held_after_row"][-1]
        np.testing.assert_array_equal(r["previous_applied"][0], np.zeros(5))
        np.testing.assert_array_equal(r["previous_applied"][1:], r["applied"][:-1])
        np.testing.assert_array_equal(r["applied"], np.clip(r["requested"], -r["input_bounds"], r["input_bounds"]))
        np.testing.assert_allclose(np.linalg.norm(r["qpos"][:, 3:7], axis=1), 1., atol=1e-12, rtol=0)
        # Use independent scalar quaternion rotation at every saved row.
        world_angular = np.array([quaternion_matrix(q[3:7]) @ v[3:6] for q, v in zip(r["qpos"], r["qvel"])])
        np.testing.assert_allclose(world_angular, r["body_angular_world_rad_s"], atol=1e-11, rtol=1e-12)
        # A separate scalar calculation of the four final-window observables.
        window = [i for i, t in enumerate(r["time_s"]) if t >= 8.-1e-9]
        metric = {}
        if window:
            metric = {
                "tilt_deg": max(float(np.rad2deg(np.arccos(np.clip(quaternion_matrix(r["qpos"][i, 3:7])[2, 2], -1., 1.)))) for i in window),
                "goal_distance_m": max(float(np.hypot(*r["qpos"][i, :2])) for i in window),
                "xy_speed_m_s": max(float(np.hypot(*r["qvel"][i, :2])) for i in window),
                "angular_speed_rad_s": max(float(np.sqrt(sum(float(x)**2 for x in r["qvel"][i, 3:6]))) for i in window)}
            for key, value in metric.items():
                np.testing.assert_allclose(value, summary["final_window_metrics"][key], atol=2e-6 if key == "tilt_deg" else 1e-12, rtol=1e-10)
        assert len(window) == summary["final_window_rows"]
        finished = n == 2001 and abs(r["time_s"][-1]-10) < 1e-9
        assert finished == summary["completed"]
        criteria = {key: bool(finished and len(window) == 401 and metric.get(key, float("inf")) < value)
                    for key, value in protocol["limits"].items()}
        assert criteria == summary["criteria"]
        physical_fall = bool(np.any(r["balance_failed"]) or np.max(r["tilt_rad"]) > np.deg2rad(70))
        expected_outcome = ("fallen" if physical_fall else "invalid_incomplete" if not finished else
                            "settled" if all(criteria.values()) else "upright_unsettled")
        assert expected_outcome == summary["outcome"], (cid, expected_outcome, summary["outcome"])
        checked.append({"case_id": cid, "outcome": expected_outcome, "rows": n,
                        "requested_actual_qpos_max_difference": float(q_error),
                        "requested_actual_qvel_max_difference": float(v_error),
                        "reset_velocity_error_metrics": velocity_metrics,
                        "final_window_rows": len(window), "scalar_final_metrics": metric})
    return {"iteration": "I-117", "status": "pass", "scope": "Independent geometry/configuration/source/initialization/log-clock/frame and scalar final-window checks; no new physical episodes.",
            "campaign": str(campaign.relative_to(ROOT)), "planned_unique_cases": len(planned),
            "checked_source_input_bindings": checked_bindings,
            "current_source_matches_frozen": current_source_matches,
            "completed_records_checked": len(checked), "cases_without_complete_record": invalid,
            "checked_cases": checked, "source_sha256": sha(__file__)}


def check_composite(primary, rates):
    """Audit original tilt cells plus later validated nonzero-rate cells."""
    first, second = check_campaign(primary), check_campaign(rates)
    original = json.loads((primary / "protocol.json").read_text())
    revised = json.loads((rates / "protocol.json").read_text())
    allowed = {"source_bindings", "reset_velocity_validation", "reset_validation_revision"}
    differing = {key for key in set(original) | set(revised) if original.get(key) != revised.get(key)}
    assert differing <= allowed, differing
    assert sha(primary / "cases.json") == sha(rates / "cases.json")
    old_source = {row["path"]: row["sha256"] for row in original["source_bindings"]}
    new_source = {row["path"]: row["sha256"] for row in revised["source_bindings"]}
    assert old_source.keys() == new_source.keys()
    changed_sources = [path for path in old_source if old_source[path] != new_source[path]]
    assert changed_sources == ["scripts/run-recovery-region.py"], changed_sources
    planned = json.loads((primary / "cases.json").read_text())["cases"]
    picked, missing = [], []
    old_checked = {row["case_id"]: row for row in first["checked_cases"]}
    new_checked = {row["case_id"]: row for row in second["checked_cases"]}
    for case in planned:
        use_old = case["roll_rate_deg_s"] == 0
        source_campaign, records = (primary, old_checked) if use_old else (rates, new_checked)
        cid = case["case_id"]
        if cid in records:
            picked.append({**records[cid], "campaign": str(source_campaign.relative_to(ROOT)),
                           "views": case["views"], "source_class": "original_tilt" if use_old else "revised_initialization_validation_rate"})
        else:
            missing.append({"case_id": cid, "campaign": str(source_campaign.relative_to(ROOT)),
                            "state": "invalid_or_unrun; consult per-campaign missing records"})
    assert len(picked)+len(missing) == 468
    assert len({row["case_id"] for row in picked}) == len(picked)
    prior_rate = []
    for case in planned:
        if case["roll_rate_deg_s"] == 0:
            continue
        error_path = primary / "cases" / case["case_id"] / "error.json"
        if not error_path.exists():
            continue
        error = json.loads(error_path.read_text())
        assert error["partial_rows"] == 0
        init = error["initialization"]
        assert init is not None
        row = {"case_id": case["case_id"], "old_error_path": str(error_path.relative_to(ROOT)),
               "old_error_sha256": sha(error_path), "old_control_rows": 0}
        new_path = rates / "cases" / case["case_id"] / "initialized_before_control.json"
        if new_path.exists():
            new_init = json.loads(new_path.read_text())
            row["new_initialization_path"] = str(new_path.relative_to(ROOT))
            row["new_initialization_sha256"] = sha(new_path)
            for key in ("requested_qpos", "requested_qvel", "actual_qpos", "actual_qvel"):
                row[key+"_bit_equal"] = bool(np.array_equal(init[key], new_init[key]))
                row[key+"_max_difference"] = float(np.max(abs(np.asarray(init[key])-new_init[key])))
        prior_rate.append(row)
    return {"iteration": "I-117", "status": "pass", "scope": "Independent composite audit of original tilt and later rate records, preserving earlier zero-control setup errors; no new physics.",
            "planned_unique_cases": 468, "selected_completed_records": len(picked), "selected_missing_records": missing,
            "view_counts": {view: sum(view in row["views"] for row in picked) for view in ("tilt", "rate")},
            "shared_zero_rate_records": sum(len(row["views"]) == 2 for row in picked),
            "outcome_counts": {name: sum(row["outcome"] == name for row in picked)
                               for name in ("settled", "upright_unsettled", "fallen")},
            "protocol_difference_fields": sorted(differing), "changed_source_files": changed_sources,
            "original_campaign_audit": first, "rate_campaign_audit": second,
            "prior_rate_initialization_failures": prior_rate, "selected_records": picked,
            "source_sha256": sha(__file__)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=CACHE)
    parser.add_argument("--campaign", type=Path, help="Optional prepared campaign to audit without running dynamics")
    parser.add_argument("--rate-campaign", type=Path, help="Combine original tilt and later nonzero-rate records, retaining prior failures")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(__file__, args.output / "verify-recovery-region.py")
    if args.rate_campaign and not args.campaign:
        parser.error("--rate-campaign requires --campaign")
    report = (check_composite(args.campaign.resolve(), args.rate_campaign.resolve()) if args.rate_campaign else
              check_campaign(args.campaign.resolve()) if args.campaign else check_geometry(args.cache.resolve()))
    report["source_sha256"] = sha(__file__)
    name = "composite_report.json" if args.rate_campaign else "campaign_report.json" if args.campaign else "geometry_report.json"
    (args.output / name).write_text(json.dumps(report, indent=2)+"\n")
    keys = (("status", "selected_completed_records", "outcome_counts", "view_counts", "shared_zero_rate_records") if args.rate_campaign else
            ("status", "completed_records_checked", "cases_without_complete_record") if args.campaign else
            ("status", "grid_points", "minimum_rim_clearance_m", "minimum_fork_clearance_m"))
    print(json.dumps({key: report[key] for key in keys}))


if __name__ == "__main__":
    main()
