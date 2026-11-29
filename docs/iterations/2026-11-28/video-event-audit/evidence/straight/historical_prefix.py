"""Verify exact current prefix against the actual I77 causal native comparator."""
from pathlib import Path
import importlib.util,json,hashlib
from datetime import datetime,timezone
OUT=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('audit',OUT/'audit.py');a=importlib.util.module_from_spec(spec);spec.loader.exec_module(a)
a.verify()
a.write(OUT/'historical_prefix_registered_before_reduction.json',dict(utc=datetime.now(timezone.utc).isoformat(),source_sha256=a.sha(__file__),input_bindings='The current precision and actual I77native24 precision were both hashed before the original fixed-window reduction in registered_before_reduction.json',reason='The primary audit compares old I76native trace; directly confirm the same prefix against I77causal-native24, preventing accidental substitution of similar trajectories.'))
n=a.load(a.casepath('straight_m100_N')/'precision.npz')
old=a.load(a.HIST/'component_audit/causal_branches_stage01/native24/child/campaign/runs/straight_m100_N/precision.npz')
report={key:a.first_difference(n[key],old[key],n['time_s']) for key in ['exact_qpos','exact_qvel','exact_requested','exact_applied','exact_previous_applied','exact_allocation_drive_reference','truth_patch_loads_N']}
a.write(OUT/'historical_prefix_report.json',report)
print(json.dumps(report,sort_keys=True))
