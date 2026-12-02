"""Independent scalar reductions and archive bindings for I-116 contacts."""
import bisect
import hashlib
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
FINAL = HERE / "revision04"
report = json.loads((FINAL / "report.json").read_text())
checks = []


def check(name, actual, expected):
    if isinstance(actual, float):
        assert abs(actual - expected) < 1e-10, (name, actual, expected)
    else:
        assert actual == expected, (name, actual, expected)
    checks.append(name)


for item in report["inputs"] + json.loads((FINAL / "artifact_manifest.json").read_text()):
    path = ROOT / item["path"]
    check("bytes:" + item["path"], path.stat().st_size, item["bytes"])
    check("sha256:" + item["path"], hashlib.sha256(path.read_bytes()).hexdigest(), item["sha256"])

with np.load(ROOT / report["inputs"][0]["path"]) as z:
    t = z["time_s"]
    truth = z["truth_patch_loads_N"]
    estimate = z["exact_estimated_support_loads_N"]
    d = (z["truth_equivalent_point_m"] - z["exact_estimated_contact_point_m"]) * 1000
    held = z["command_held_after_row"]
with np.load(ROOT / report["inputs"][1]["path"]) as z:
    selected = sorted(set(int(v) for v in z["full_frame_to_payload"] if v >= 0))
    rows = z["source_row"][selected]
    tau = z["preview_tau_s"][selected]
    future_exposed = z["preview_exposed"][selected]
    current_exposed = z["preview_current_exposed"][selected]
for threshold in (.05, 1.):
    s = report["estimator"][str(threshold)]
    both = (truth.sum(1) > threshold) & (estimate.sum(1) > threshold)
    check(f"both_loaded_rows_{threshold}", int(both.sum()), s["both_loaded_rows"])
    rmse = float(np.sqrt(np.einsum("ij,ij->", d[both], d[both]) / np.count_nonzero(both)))
    check(f"point_rmse_{threshold}", rmse, s["point_error_mm"]["rmse"])
    a = np.where(truth.sum(1) > threshold, truth.argmax(1), 4)
    b = np.where(estimate.sum(1) > threshold, estimate.argmax(1), 4)
    for i in range(5):
        for j in range(5):
            check(f"confusion_{threshold}_{i}_{j}", int(((a == i) & (b == j)).sum()), s["confusion_counts"][i][j])

counts = {}
max_alignment = 0.
scored_origins = set()
for i, row in enumerate(rows):
    if not held[row]:
        continue
    for family in range(4):
        target = float(t[row] + tau[i, family])
        if target > t[-1]:
            continue
        right = bisect.bisect_left(t, target)
        candidates = [k for k in (right-1, right) if 0 <= k < len(t)]
        future_row = min(candidates, key=lambda k: (abs(t[k]-target), k))
        max_alignment = max(max_alignment, abs(t[future_row]-target))
        scored_origins.add(int(row))
        for threshold in (.05, 1.):
            y = truth[future_row, family] > threshold
            now = truth[row, family] > threshold
            predictions = {"future_geometric_exposure": future_exposed[i, family],
                           "current_geometric_exposure_persistence": current_exposed[i, family],
                           "current_inferred_load_persistence": estimate[row, family] > threshold,
                           "current_truth_load_persistence_oracle": now}
            for name, prediction in predictions.items():
                for scope in ("all", "currently_truth_loaded" if now else "currently_truth_unloaded"):
                    key = (threshold, name, scope)
                    result = counts.setdefault(key, dict(tp=0, fp=0, fn=0, tn=0))
                    result[("t" if prediction == y else "f") + ("p" if prediction else "n")] += 1
for (threshold, name, scope), values in counts.items():
    expected = report["preview"]["thresholds"][str(threshold)][name][scope]
    for label, value in values.items():
        check(f"preview_{threshold}_{name}_{scope}_{label}", value, expected[label])
check("scored_origins", len(scored_origins), report["preview"]["scored_origin_rows"])
check("max_alignment", float(max_alignment), report["preview"]["nearest_truth_alignment_error_s"]["max"])

output = {"passed": True, "scope": "Independent arithmetic reductions and byte bindings, not independent physical experiments or a repository test suite.",
          "checks": checks, "count": len(checks), "source_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
          "final_report_sha256": hashlib.sha256((FINAL / "report.json").read_bytes()).hexdigest()}
(HERE / "verification.json").write_text(json.dumps(output, indent=2) + "\n")
print(json.dumps({"passed": True, "checks": len(checks), "scored_origins": len(scored_origins)}))
