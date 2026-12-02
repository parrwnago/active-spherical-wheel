"""Preserve and qualify the three original I-117 failed process attempts."""
from pathlib import Path
import hashlib
import json
import shutil

ROOT = Path(__file__).resolve().parents[5]
OUT = Path(__file__).resolve().parent
CAMPAIGN = ROOT / "results/recovery_region_20261201/candidate_prepare_stage01"
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
rows = []
for batch, cid in [("batch_tilt", "shell_A_rp000_pm008_wp000"),
                   ("batch_tilt_resume01", "shell_B_rm006_pp006_wp000"),
                   ("batch_tilt_resume01", "belt_A_rp004_pm008_wp000")]:
    case = CAMPAIGN / "cases" / cid
    assert not (case / "initialized_before_control.json").exists()
    assert not (case / "rollout.npz").exists()
    assert not (case / "summary.json").exists()
    destination = OUT / cid
    destination.mkdir(exist_ok=False)
    inputs = [CAMPAIGN / batch / f"{cid}.{suffix}"
              for suffix in ("exit.json", "launch.json", "stdout.log")]
    inputs += [case / "registered_before_setup.json"]
    if (case / "external_process_failure.json").exists():
        inputs.append(case / "external_process_failure.json")
    bindings = []
    for p in inputs:
        shutil.copyfile(p, destination / p.name)
        bindings.append({"path": str(p.relative_to(ROOT)), "bytes": p.stat().st_size,
                         "sha256": sha(p), "snapshot": str((destination/p.name).relative_to(OUT))})
    exit_info = json.loads(inputs[0].read_text())
    assert exit_info["returncode"] == 139
    stack = inputs[2].read_text()
    server_stack = 'bridge.py", line 71 in __init__' in stack
    rows.append({"case_id": cid, "outcome": "invalid_incomplete", "returncode": 139,
                 "native_server_construction_stack_present": server_stack,
                 "initialization_receipt_present": False, "raw_states_present": False,
                 "qualification": "Crash stack identifies Server(config), before bridge run(1), mirror creation, requested-state reset and controller construction." if server_stack else
                                  "No traceback or completed initialization receipt exists; setup artifacts alone do not identify the exact crash site or a controlled recovery outcome.",
                 "bindings": bindings})
report = {"iteration": "I-117", "status": "reviewed; all three original invalid attempts retained",
          "source_sha256": sha(Path(__file__)), "new_physical_episodes": 0,
          "notes": "Read-only artifact/code review; no repeats launched and no controller fall inferred from a process crash.",
          "code_bindings": [{"path": str(p.relative_to(ROOT)), "sha256": sha(p)} for p in
                            [ROOT / "src/spherical_wheel/gazebo/bridge.py", ROOT / "scripts/run-recovery-region.py"]],
          "attempts": rows}
(OUT / "report.json").write_text(json.dumps(report, indent=2)+"\n")
print(json.dumps({"status": report["status"], "attempts_reviewed": len(rows)}))
