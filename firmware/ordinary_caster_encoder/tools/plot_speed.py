#!/usr/bin/env python3
"""Plot raw count-window RPM beside edge-time RPM from a schema-2 capture."""
import argparse
import csv
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rows = []
    with args.capture.open(encoding="utf-8-sig") as stream:
        for row in csv.reader(stream):
            if len(row) == 15 and row[0] == "ENC":
                rows.append((int(row[1]) / 1e6, int(row[2]), float(row[4]), float(row[11])))
    if len(rows) < 2:
        parser.error("capture needs at least two 15-field ENC records")
    active = [i for i, row in enumerate(rows) if row[2] != 0 or row[3] != 0]
    if not active:
        parser.error("capture has no observed motion")
    start_time = rows[active[0]][0] - 1
    end_time = rows[active[-1]][0] + 4
    visible = [row for row in rows if start_time <= row[0] <= end_time]
    origin = visible[0][0]
    times = [row[0] - origin for row in visible]

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(3, 1, figsize=(11, 7), sharex=True, layout="constrained")
    series = (
        (3, "Count-window speed\n(RPM)", "#6b7280"),
        (2, "Edge-time estimate\n(RPM)", "#1565c0"),
        (1, "Relative position\n(counts)", "#287845"),
    )
    for axis, (index, label, color) in zip(axes, series):
        axis.step(times, [row[index] for row in visible], where="post", color=color, linewidth=1.1)
        axis.axhline(0, color="#374151", linewidth=0.6, alpha=0.6)
        axis.set_ylabel(label)
        axis.grid(alpha=0.2)
        axis.spines[["top", "right"]].set_visible(False)
    axes[0].set_title("Slow wheel test: raw RPM and finer edge-time estimate", loc="left", weight="bold")
    axes[-1].set_xlabel("Time since displayed capture segment began (seconds)")
    figure.supxlabel("Different vertical scales. Hand-driven motion; no known-speed reference. Stop-time decay is estimated.", fontsize=9)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(args.output, dpi=160)
    plt.close(figure)
    print(args.output)


if __name__ == "__main__":
    main()
