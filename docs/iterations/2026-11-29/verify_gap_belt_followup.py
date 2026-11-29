"""Independent scalar checks of I106/I107, using sealed prior recordings.

Run from the repository root with .venv/bin/python. No simulator is imported.
This is a selected numeric cross-check, not a new physics run or repo test suite.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    out = parser.parse_args().output
    out.mkdir(parents=True, exist_ok=False)
    gap_registration = Path("results/gap_speed_hypothesis_20261129/completed_stage01/registered_before_arrays.json")
    belt_registration = Path("results/straight_belt_transition_20261129/completed_stage02/registered_before_arrays.json")
    gap_report_path = Path("results/gap_speed_hypothesis_20261129/completed_stage01/report.json")
    belt_report_path = Path("results/straight_belt_transition_20261129/completed_stage02/report.json")
    gap_path = Path("results/baseline_trajectory_suite_20261128/campaign/runs/eight_p090_N/child/campaign/runs/eight_p090_N/precision.npz")
    belt_path = Path("results/gap_recovery_and_reference_20261128/campaign_stage02/straight_m100_N/child/campaign/runs/straight_m100_N/precision.npz")
    source = Path(__file__)
    registrations = [json.loads(p.read_text()) for p in (gap_registration, belt_registration)]
    for path, registration in zip((gap_path, belt_path), registrations):
        assert digest(path) == registration["inputs"][str(path)]["sha256"]
    paths = [source, gap_registration, belt_registration, gap_path, belt_path, gap_report_path, belt_report_path]
    before = {str(p): {"bytes": p.stat().st_size, "sha256": digest(p)} for p in paths}
    (out / "before_arrays.json").write_text(json.dumps(before, indent=2) + "\n")
    gap_report = json.loads(gap_report_path.read_text())
    belt_report = json.loads(belt_report_path.read_text())
    checked = {"new_physical_episodes": 0, "scope": "Selected independent arithmetic against original native NPZ files; no force reconstruction or full metric/gate rerun.", "gap": [], "belt": []}
    with np.load(gap_path, allow_pickle=False) as z:
        for target in (27.9, 28.115, 35.4):
            i = int(np.argmin(abs(z["time_s"] - target)))
            row = min(gap_report["arms"]["N"]["snapshots"], key=lambda x: abs(x["time_s"] - target))
            assert abs(z["time_s"][i] - target) < 1e-8
            actual = float(np.linalg.norm(z["exact_qvel"][i, :2]))
            desired = float(np.linalg.norm(z["exact_reference_velocity_m_s"][i]))
            np.testing.assert_allclose([actual, desired], [row["actual_speed_m_s"], row["desired_speed_m_s"]], atol=1e-13, rtol=0)
            np.testing.assert_allclose(z["exact_applied"][i], row["new_applied"], atol=1e-13, rtol=0)
            checked["gap"].append({"time_s": target, "actual_speed_m_s": actual, "desired_speed_m_s": desired, "applied": z["exact_applied"][i].tolist()})
    with np.load(belt_path, allow_pickle=False) as z:
        for target in (20.605, 20.925, 21.0):
            i = int(np.argmin(abs(z["time_s"] - target)))
            native = belt_report["cases"]["N"]
            rows = native["snapshots"] + native["largest_belt_B_5ms_steps"]
            row = min(rows, key=lambda x: abs(x["time_s"] - target))
            assert abs(z["time_s"][i] - target) < 1e-8
            assert abs(row["time_s"] - target) < 1e-8
            np.testing.assert_allclose(z["exact_applied"][i], row["applied"], atol=1e-13, rtol=0)
            np.testing.assert_allclose(z["exact_applied"][i] - z["exact_previous_applied"][i], row["applied_step"], atol=1e-13, rtol=0)
            for field in ("lqr_command", "rolling_feedforward", "transition_command_delta"):
                np.testing.assert_allclose(z["exact_" + field][i], row["command_components"][field], atol=1e-13, rtol=0)
            np.testing.assert_allclose(z["truth_patch_loads_N"][i], row["actual_loads_N"], atol=1e-13, rtol=0)
            np.testing.assert_allclose(z["exact_estimated_support_loads_N"][i], row["inferred_loads_N"], atol=1e-13, rtol=0)
            checked["belt"].append({"time_s": target, "B_preceding_m_s": float(z["exact_previous_applied"][i, 4]), "B_new_m_s": float(z["exact_applied"][i, 4]), "B_lqr_m_s": float(z["exact_lqr_command"][i, 4]), "B_rolling_m_s": float(z["exact_rolling_feedforward"][i, 4]), "B_sync_weight": float(z["exact_sync_weights"][i, 4]), "actual_loads_N": z["truth_patch_loads_N"][i].tolist(), "inferred_loads_N": z["exact_estimated_support_loads_N"][i].tolist()})
    assert all(digest(Path(p)) == info["sha256"] for p, info in before.items())
    checked["result"] = "All selected independent checks agree. Source and bound inputs unchanged."
    (out / "report.json").write_text(json.dumps(checked, indent=2) + "\n")
    print(json.dumps(checked, indent=2))


if __name__ == "__main__":
    main()
