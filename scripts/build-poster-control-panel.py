#!/usr/bin/env python3
"""Render the I-116 poster column from preserved numeric analysis reports."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
STUDY = ROOT / "docs/iterations/2026-12-01/poster-control-analysis"
NAVY, BLUE, TEAL, GREY = "#18385e", "#235f97", "#147f8c", "#667b90"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=STUDY)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    source = Path(__file__).resolve()
    shutil.copyfile(source, args.output / source.name)
    inputs = [args.study / "controller/report.json", args.study / "contact/revision04/report.json"]
    lqr, contact = [json.loads(p.read_text()) for p in inputs]
    est = contact["estimator"]["0.05"]
    scores = contact["preview"]["thresholds"]["0.05"]
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10,
                         "svg.fonttype": "none", "pdf.fonttype": 42,
                         "axes.spines.top": False, "axes.spines.right": False,
                         "axes.labelcolor": NAVY, "text.color": NAVY,
                         "xtick.color": NAVY, "ytick.color": NAVY})
    fig = plt.figure(figsize=(7.6, 12.8), facecolor="white")
    fig.text(.04, .974, "Results: control & estimation", fontsize=20,
             fontweight="bold", va="top")
    fig.text(.04, .943, "Local model analysis + one recorded Mars demonstration", fontsize=10.5)

    def section(y, label):
        fig.add_artist(Rectangle((.025, y-.024), .95, .029,
                                 transform=fig.transFigure, facecolor=NAVY))
        fig.text(.04, y-.009, label, fontsize=12, fontweight="bold",
                 color="white", va="center")

    section(.913, "1   What does the LQR stabilize?")
    fig.text(.045, .868, "80 fixed operating points  |  5 ms update  |  reachable rank 12–13", fontsize=10)
    ax = fig.add_axes([.13, .704, .83, .145])
    colors = {"shell_A": BLUE, "shell_B": "#77a6c8", "belt_A": "#bc6a25", "belt_B": "#e1ab68"}
    for support, color in colors.items():
        rows = [r for r in lqr["points"] if r["support"] == support]
        ax.scatter([r["phase_rad"] for r in rows],
                   [r["reduced_closed_spectral_radius"] for r in rows],
                   color=color, s=18, label=support.replace("_", " "), zorder=3)
    ax.axhline(1, color="#b53942", linestyle="--", linewidth=1.2)
    ax.text(3.08, 1.0002, "stability boundary", ha="right", fontsize=9, color="#b53942")
    ax.set(xlim=(-3.15, 3.15), ylim=(.995, 1.0014), xlabel="Shaft phase at design equilibrium (rad)",
           ylabel=r"Largest $|\lambda(A_c-B_cK_c)|$")
    ax.set_yticks([.996, .998, 1.])
    ax.grid(alpha=.15)
    ax.legend(loc="center", bbox_to_anchor=(.5, .46), ncol=4,
              frameon=False, fontsize=8.7, handletextpad=.3, columnspacing=1.2)
    lo, hi = lqr["summary"]["reduced_rho_range"]
    fig.text(.045, .635, f"Reachable-mode radius: {lo:.4f}–{hi:.4f} < 1", fontsize=12, fontweight="bold")
    fig.text(.045, .616, r"$V=z^TPz,\quad\Delta V=-z^T(Q_c+K_c^T R K_c)z$", fontsize=11)
    fig.text(.045, .597, "z: reduced error. Flat MuJoCo design; neutral full-state modes remain.", fontsize=9.7)
    fig.text(.045, .581, "This does not certify nonlinear recovery or stability through handoffs.", fontsize=9.7)

    section(.549, "2   How accurate is contact estimation?")
    cm = np.asarray(est["confusion_counts"])
    pct = 100 * cm[:4, :4] / cm[:4].sum(axis=1, keepdims=True)
    ax = fig.add_axes([.12, .343, .38, .157])
    ax.imshow(pct, vmin=0, vmax=100, cmap="Blues")
    labels = ["SA", "SB", "BA", "BB"]
    ax.set_xticks(range(4), labels)
    ax.set_yticks(range(4), labels)
    ax.set_xlabel("Estimated family", fontsize=9)
    ax.set_ylabel("Simulator truth", fontsize=9)
    ax.set_title("Dominant-family confusion (%)", fontsize=10, pad=6)
    for i in range(4):
        for j in range(4):
            ax.text(j, i, f"{pct[i,j]:.1f}", ha="center", va="center", fontsize=9,
                    color="white" if pct[i,j]>50 else NAVY)
    fig.text(.57, .487, f"{est['point_error_mm']['rmse']:.2f} mm", fontsize=22, fontweight="bold", color=BLUE)
    fig.text(.57, .468, "Equivalent-point RMS error", fontsize=9.3)
    fig.text(.57, .439, f"{100*est['both_loaded_dominant_class_accuracy']:.1f}%", fontsize=22, fontweight="bold", color=BLUE)
    fig.text(.57, .420, "Dominant-family agreement", fontsize=9.3)
    fig.text(.57, .393, f"{est['point_error_mm']['p95']:.2f} mm at 95th percentile", fontsize=9.3)
    fig.text(.57, .371, f"{100*est['transition_window_accuracy']:.1f}% agreement near transitions*", fontsize=9.1)
    fig.text(.045, .303, f"SA/SB: shells A/B; BA/BB: belts A/B. {est['both_loaded_rows']:,} both-loaded samples.", fontsize=9.2)
    fig.text(.045, .287, "Threshold >0.05 N. Observer is filtered; truth is the current solver sample.", fontsize=9.2)
    fig.text(.045, .271, f"*±120 ms windows; includes {est['truth_unloaded_rows']:,} low-load rows the estimator misses.", fontsize=9.2)

    section(.241, "3   Does preview anticipate incoming contact?")
    names = ["current_geometric_exposure_persistence", "future_geometric_exposure",
             "current_inferred_load_persistence"]
    chosen = [scores[n]["currently_truth_unloaded"] for n in names]
    ax = fig.add_axes([.275, .113, .46, .088])
    ax.barh([2, 1, 0], [100*s["recall"] for s in chosen],
            color=["#a9b5c0", TEAL, "#87b6c1"], height=.58)
    ax.set_yticks([2,1,0], ["Current geometry", "Preview geometry", "Inferred load\npersistence"], fontsize=9)
    ax.set_xlim(0, 73)
    ax.set_xticks([0,20,40,60])
    ax.set_xlabel("Recall of future contact activation (%)", fontsize=9)
    ax.spines['left'].set_visible(False)
    ax.tick_params(axis='y', length=0)
    ax.grid(axis='x', alpha=.13)
    ax.set_axisbelow(True)
    for y, s in zip([2,1,0], chosen):
        ax.text(100*s['recall']+1.2, y, f"{100*s['recall']:.1f}%", va='center', fontsize=9)
    ax.text(1.13, 1.04, "Hits / false alarms", transform=ax.transAxes, fontsize=8.5, ha="center", fontweight="bold")
    for y, s in zip([2,1,0], chosen):
        ax.text(1.13, y, f"{s['tp']} / {s['fp']}", transform=ax.get_yaxis_transform(),
                va="center", ha="center", fontsize=9)
    positives = chosen[0]['tp'] + chosen[0]['fn']
    fig.text(.045, .063, f"{positives:,} positive / {chosen[0]['n']:,} currently-unloaded patch queries; load >0.05 N.", fontsize=9)
    valid_origins = contact['preview']['unique_origin_rows'] - contact['preview']['terminal_unheld_origin_rows']
    fig.text(.045, .048, f"{valid_origins:,} origins at 200 ms spacing; per-patch horizons 7.5–120 ms.", fontsize=9)
    fig.text(.045, .026, "More anticipation than current geometry, with more false alarms.", fontsize=10, fontweight="bold")
    fig.text(.045, .011, "For this Mars campaign, preview's control benefit and a nonlinear recovery region remain untested.", fontsize=8.8)

    for ext in ("pdf", "svg", "png"):
        fig.savefig(args.output / f"poster_results_panel.{ext}", dpi=260)
    plt.close(fig)
    receipt = {"iteration": "I-116", "new_physics_episodes": 0,
               "source": {"path": str(source.relative_to(ROOT)), "sha256": digest(source)},
               "input_reports": [{"path": str(p.relative_to(ROOT)), "sha256": digest(p)} for p in inputs],
               "artifacts": [{"name": p.name, "sha256": digest(p)} for p in sorted(args.output.glob("poster_results_panel.*"))],
               "scope": "Results-only draft, editable SVG and vector PDF, assembled from preserved descriptive reports."}
    (args.output / "receipt.json").write_text(json.dumps(receipt, indent=2)+"\n")


if __name__ == "__main__":
    main()
