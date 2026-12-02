#!/usr/bin/env python3
"""I-116: descriptive accuracy of recorded I-114 contacts and I-115 geometry.

No dynamics, controller updates or observer updates. All metrics were chosen
after seeing the historical episode; no prospective performance gate is claimed.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
FAMILIES = ["shell A", "shell B", "belt A", "belt B"]


def binding(path):
    path = Path(path).resolve()
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return {"path": str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path),
            "bytes": path.stat().st_size, "sha256": h.hexdigest()}


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")


def write_csv(path, columns, rows):
    with Path(path).open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def stats(values):
    values = np.asarray(values)
    if not len(values):
        return {"n": 0}
    return {"n": len(values), "mean": float(np.mean(values)),
            "rmse": float(np.sqrt(np.mean(values**2))),
            "p50": float(np.quantile(values, .5)),
            "p95": float(np.quantile(values, .95)),
            "p99": float(np.quantile(values, .99)), "max": float(np.max(values))}


def ratio(a, b):
    return float(a / b) if b else None


def binary(predicted, truth, mask):
    tp = int(np.sum(predicted & truth & mask))
    fp = int(np.sum(predicted & ~truth & mask))
    fn = int(np.sum(~predicted & truth & mask))
    tn = int(np.sum(~predicted & ~truth & mask))
    return {"n": tp + fp + fn + tn, "tp": tp, "fp": fp, "fn": fn, "tn": tn,
            "precision": ratio(tp, tp + fp), "recall": ratio(tp, tp + fn),
            "accuracy": ratio(tp + tn, tp + fp + fn + tn),
            "false_positive_rate": ratio(fp, fp + tn)}


def nearest_rows(times, targets):
    # Explicit nearest logged 5 ms sample; ties choose the earlier sample.
    right = np.minimum(np.searchsorted(times, targets), len(times) - 1)
    left = np.maximum(right - 1, 0)
    use_left = abs(times[left] - targets) <= abs(times[right] - targets)
    return np.where(use_left, left, right)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--precision", type=Path, default=ROOT / "results/mars_long_demonstration_20261129/campaign/mars_long_N/precision.npz")
    parser.add_argument("--preview", type=Path, default=ROOT / "results/mars_contact_companion_20261130/audit/derived_stage01/points.npz")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    shutil.copy2(__file__, out / "executed_analyze-poster-contact.py")
    inputs = [binding(args.precision), binding(args.preview), binding(__file__)]
    write_json(out / "registered_before_analysis.json", {
        "iteration": "I-116", "status": "implemented; descriptive reduction about to run",
        "inputs": inputs, "selection": "All I114 observer rows; only I115 full-movie rows for preview; diagnostic oversampling excluded.",
        "posthoc": True, "new_physics_episodes": 0,
        "prior_exploration": "Read-only exploratory console reductions inspected equivalent-point errors, confusion and preview binary counts before this saved source. This is the exact subsequent saved analysis source, not a source snapshot of those console commands.",
        "setup": "No failed simulation or observer run. A console ratio for an all-negative persistence baseline had denominator zero and emitted a RuntimeWarning; this implementation reports null for undefined ratios."})
    with np.load(args.precision, allow_pickle=False) as raw:
        keys = ["time_s", "truth_time_s", "truth_patch_loads_N", "truth_equivalent_point_m",
                "truth_patch_points_m", "exact_estimated_support_loads_N", "exact_estimated_contact_point_m",
                "exact_sync_weights", "command_held_after_row"]
        r = {k: raw[k] for k in keys}
    with np.load(args.preview, allow_pickle=False) as raw:
        p = {k: raw[k] for k in raw.files}
    times = r["time_s"]
    truth_load = r["truth_patch_loads_N"]
    estimated_load = r["exact_estimated_support_loads_N"]
    assert np.array_equal(times, r["truth_time_s"])
    assert np.all(np.diff(times) > 0)
    assert np.max(abs(np.diff(times) - .005)) < 1e-8
    assert np.all(truth_load >= 0) and np.all(estimated_load >= 0)
    report = {"iteration": "I-116", "scope": "Posthoc descriptive analysis of one historical episode; no estimator/controller change or new physics.",
              "simulator": "Gazebo Harmonic/DART recorded plant; I115 MuJoCo kinematic reconstruction only",
              "controller": "Native N: scheduled LQR, momentum observer, inferred contact, CV/local-plane preparation <=120ms; 5ms control; 0.6m/s live belt caps, 0.3m/s design templates",
              "baseline": "I114 fixed 59.1655m route, 0.06m/s cruise, initial yaw60.2551deg, shaft-1rad, free heading, full 1052.595s episode",
              "timing": "Truth is last 1ms solver PostUpdate contact at state t; observer wrench uses previous 5ms increment/input and filtering. These are not identical temporal operators. No artificial lag fitted.",
              "rows": len(times), "duration_s": float(times[-1] - times[0]), "inputs": inputs,
              "family_order": FAMILIES, "estimator": {}}
    errors_mm = np.linalg.norm(r["truth_equivalent_point_m"] - r["exact_estimated_contact_point_m"], axis=1) * 1000
    confusion = None
    for threshold in (.05, 1.):
        truth_total, estimated_total = truth_load.sum(axis=1), estimated_load.sum(axis=1)
        both = (truth_total > threshold) & (estimated_total > threshold) & np.isfinite(errors_mm)
        a, b = truth_load.argmax(axis=1), estimated_load.argmax(axis=1)
        a = np.where(truth_total > threshold, a, 4)
        b = np.where(estimated_total > threshold, b, 4)
        cm = np.zeros((5, 5), dtype=int)
        np.add.at(cm, (a, b), 1)
        supports = cm.sum(axis=1)
        recalls = [ratio(cm[i, i], supports[i]) for i in range(5)]
        # +/-120ms around every physical dominant-family label change.
        change_rows = np.flatnonzero(a[1:] != a[:-1]) + 1
        near_transition = np.zeros(len(times), dtype=bool)
        for i in change_rows:
            near_transition[max(0, i-24):min(len(times), i+25)] = True
        info = {"threshold_N": threshold, "both_loaded_rows": int(both.sum()),
                "truth_unloaded_rows": int(np.sum(truth_total <= threshold)),
                "estimated_unloaded_rows": int(np.sum(estimated_total <= threshold)),
                "point_error_mm": stats(errors_mm[both]), "confusion_counts": cm.tolist(),
                "class_order": FAMILIES + ["no support"], "truth_class_counts": supports.tolist(),
                "class_recall": recalls, "macro_recall_four_loaded_families": float(np.mean(recalls[:4])),
                "all_rows_dominant_class_accuracy": ratio(int(np.trace(cm)), int(cm.sum())),
                "both_loaded_dominant_class_accuracy": float(np.mean(a[both] == b[both])),
                "load_mae_N_by_family_all_rows": np.mean(abs(truth_load - estimated_load), axis=0).tolist(),
                "load_rmse_N_by_family_all_rows": np.sqrt(np.mean((truth_load - estimated_load)**2, axis=0)).tolist(),
                "dominant_label_changes_including_chatter": len(change_rows),
                "transition_window_rows": int(near_transition.sum()),
                "transition_window_accuracy": float(np.mean(a[near_transition] == b[near_transition])),
                "transition_window_point_error_mm": stats(errors_mm[both & near_transition]),
                "point_below_5mm_wrong_family_rows": int(np.sum(both & (errors_mm < 5) & (a != b)))}
        report["estimator"][str(threshold)] = info
        write_csv(out / f"confusion_{threshold:g}N.csv", ["truth / estimate"] + info["class_order"],
                  [[label] + row for label, row in zip(info["class_order"], cm.tolist())])
        if threshold == .05:
            confusion = cm
            quantiles = np.linspace(0, 1, 1001)
            write_csv(out / "point_error_quantiles.csv", ["quantile", "error_mm"], zip(quantiles, np.quantile(errors_mm[both], quantiles)))

    selected = np.unique(p["full_frame_to_payload"])
    selected = selected[selected >= 0]
    rows = p["source_row"][selected]
    assert len(np.unique(rows)) == len(rows)
    assert np.array_equal(times[rows], p["time_s"][selected])
    assert np.array_equal(truth_load[rows], p["truth_patch_load_N"][selected])
    target_times = times[rows, None] + p["preview_tau_s"][selected]
    future_rows = nearest_rows(times, target_times)
    valid = (target_times <= times[-1]) & r["command_held_after_row"][rows, None]
    timing_error = abs(times[future_rows] - target_times)
    assert timing_error[valid].max() <= .00250001
    predictors = {"future_geometric_exposure": p["preview_exposed"][selected],
                  "current_geometric_exposure_persistence": p["preview_current_exposed"][selected]}
    preview_report = {"unique_origin_rows": len(rows), "scored_origin_rows": int(np.sum(valid.any(axis=1))), "source_row_stride": "Every40th 5ms row (200ms), plus final row; excludes 600-630s diagnostic oversampling",
                      "terminal_unheld_origin_rows": int(np.sum(~r["command_held_after_row"][rows])),
                      "valid_patch_horizon_queries": int(valid.sum()), "excluded_queries": int((~valid).sum()),
                      "selected_horizon_s": stats(p["preview_tau_s"][selected][valid]),
                      "nearest_truth_alignment_error_s": stats(timing_error[valid]),
                      "meaning": "Exposure is a virtual local-plane geometry output, not predicted pressure/load. This analysis diagnoses its relation to future loaded contact. PREP weights are not probabilities.",
                      "thresholds": {}}
    binary_rows = []
    for threshold in (.05, 1.):
        future = truth_load[future_rows, np.arange(4)] > threshold
        current_truth = truth_load[rows] > threshold
        predictors["current_inferred_load_persistence"] = estimated_load[rows] > threshold
        predictors["current_truth_load_persistence_oracle"] = current_truth
        strata = {"all": valid, "currently_truth_unloaded": valid & ~current_truth,
                  "currently_truth_loaded": valid & current_truth,
                  "physical_load_state_changed": valid & (current_truth != future)}
        result = {}
        for name, predicted in predictors.items():
            result[name] = {key: binary(predicted, future, mask) for key, mask in strata.items()}
            result[name]["by_family_all"] = {family: binary(predicted[:, k], future[:, k], valid[:, k]) for k, family in enumerate(FAMILIES)}
            for key in strata:
                metric = result[name][key]
                binary_rows.append([threshold, name, key] + [metric[k] for k in ("n", "tp", "fp", "fn", "tn", "precision", "recall", "accuracy")])
        preview_report["thresholds"][str(threshold)] = result
    report["preview"] = preview_report
    write_csv(out / "preview_binary_scores.csv", ["threshold_N", "predictor", "stratum", "n", "tp", "fp", "fn", "tn", "precision", "recall", "accuracy"], binary_rows)

    # PREP event analysis uses every saved 5ms row, independent of movie sampling.
    # Four samples is a 20ms run under the sample-and-hold interpretation.
    events = []
    prep = r["exact_sync_weights"][:, 1:5] > 1e-8
    loaded = truth_load > .05
    for k, family in enumerate(FAMILIES):
        transitions = np.flatnonzero(loaded[1:, k] & ~loaded[:-1, k]) + 1
        for onset in transitions:
            if onset < 24 or onset + 4 > len(times):
                continue
            if loaded[onset-4:onset, k].any() or not loaded[onset:onset+4, k].all():
                continue
            before = np.arange(onset-24, onset)
            eligible = before[prep[before, k] & ~loaded[before, k]]
            first = int(eligible[0]) if len(eligible) else None
            events.append({"family": family, "onset_row": int(onset), "onset_time_s": float(times[onset]),
                           "prepared": bool(len(eligible)), "earliest_preparation_in_window_row": first,
                           "lead_ms": float((times[onset]-times[first])*1000) if first is not None else None})
    prepared_leads = [e["lead_ms"] for e in events if e["prepared"]]
    report["preparation_events"] = {
        "definition": "Physical family >0.05N after >=4 unloaded samples, followed by >=4 loaded samples. Four samples=20ms under hold convention. Requires preceding120ms available. PREP hit: any saved weight>1e-8 while physically unloaded in preceding120ms. Earliest positive row within that bounded window, not first warning onset; no load-threshold tuning.",
        "events": len(events), "events_prepared": len(prepared_leads),
        "coverage": ratio(len(prepared_leads), len(events)), "bounded_lead_ms_on_hits": stats(prepared_leads),
        "by_family": {f: {"events": sum(e["family"] == f for e in events), "prepared": sum(e["family"] == f and e["prepared"] for e in events)} for f in FAMILIES},
        "limitation": "Descriptive anticipation coverage, not a matched no-preview intervention or causal tracking benefit; thresholded solver chatter and correlated samples remain."}
    write_csv(out / "preparation_events.csv", list(events[0]) if events else ["no_events"], [list(e.values()) for e in events])

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "svg.fonttype": "none", "pdf.fonttype": 42})
    fig, axes = plt.subplots(1, 2, figsize=(8.2, 3.3), constrained_layout=True)
    normalized = confusion[:4, :4] / confusion[:4].sum(axis=1, keepdims=True) * 100
    axes[0].imshow(normalized, cmap="Blues", vmin=0, vmax=100)
    for i in range(4):
        for j in range(4):
            axes[0].text(j, i, f"{normalized[i,j]:.1f}", ha="center", va="center", color="white" if normalized[i,j] > 60 else "#19324a", fontsize=9)
    axes[0].set(xticks=range(4), yticks=range(4), xticklabels=["SA", "SB", "BA", "BB"], yticklabels=["SA", "SB", "BA", "BB"], xlabel="Estimated dominant family", ylabel="Physical dominant family", title="Contact assignment (%)")
    s = report["estimator"]["0.05"]["point_error_mm"]
    axes[0].text(.5, -.32, f"Point RMSE {s['rmse']:.2f} mm; 95th percentile {s['p95']:.2f} mm\n{s['n']:,} both-loaded samples from one Mars run", transform=axes[0].transAxes, ha="center", fontsize=9)
    base = preview_report["thresholds"]["0.05"]
    names = ["current_geometric_exposure_persistence", "future_geometric_exposure", "current_inferred_load_persistence"]
    vals = [base[n]["currently_truth_unloaded"]["recall"] * 100 for n in names]
    axes[1].barh(range(3), vals, color=["#9da9b5", "#176588", "#85b2c1"])
    for i, (n, value) in enumerate(zip(names, vals)):
        metric = base[n]["currently_truth_unloaded"]
        positives = metric['tp'] + metric['fn']
        axes[1].text(value + 1, i, f"{value:.1f}% ({metric['tp']}/{positives})\n{metric['fp']} false positives", va="center", fontsize=9)
    axes[1].set(yticks=range(3), yticklabels=["Current geometry", "Preview geometry", "Inferred load\npersistence"], xlabel="Recall of future newly loaded family (%)", xlim=(0, 78), title="Anticipation at selected horizon")
    axes[1].invert_yaxis()
    axes[1].text(.5, -.32, f"{preview_report['scored_origin_rows']:,} scored origins at 0.2 s spacing; horizon 7.5–120 ms\nFuture load >0.05 N; no causal benefit claimed", transform=axes[1].transAxes, ha="center", fontsize=9)
    for ext in ("png", "pdf", "svg"):
        fig.savefig(out / f"contact_and_preview.{ext}", dpi=220, bbox_inches="tight")
    plt.close(fig)
    report["interpretation"] = [
        "Equivalent-point location and contact-family identification answer different control questions; small point error does not ensure correct actuator assignment.",
        "Dominant-family agreement is dwell-time weighted; report per-family recall and transition windows, not only an overall accuracy.",
        "Geometric preview anticipates some newly loaded families better than current geometry; it is not uniformly better than current inferred-load persistence, and is not a future force/load estimator.",
        "One episode and overlapping samples do not establish general robustness, independent test counts, real-sensor noise performance, or a preview-caused tracking improvement."]
    report["verification"] = {"matching_truth_clock": True, "raw_payload_selected_loads_equal": True,
                              "unique_preview_origins": True, "max_future_alignment_at_most_2_5ms": True,
                              "binary_tables_account_for_all_valid_queries": all(v["all"]["n"] == int(valid.sum()) for v in preview_report["thresholds"]["0.05"].values()),
                              "no_new_physics": True}
    for original in inputs:
        path = ROOT / original["path"] if not Path(original["path"]).is_absolute() else Path(original["path"])
        assert binding(path) == original, path
    write_json(out / "report.json", report)
    write_json(out / "artifact_manifest.json", [binding(x) for x in sorted(out.iterdir()) if x.is_file()])
    print(json.dumps({"estimator": report["estimator"]["0.05"], "preview_all": base["future_geometric_exposure"]["all"], "preview_new_contact": base["future_geometric_exposure"]["currently_truth_unloaded"], "preparation_events": report["preparation_events"]}, indent=2))


if __name__ == "__main__":
    main()
