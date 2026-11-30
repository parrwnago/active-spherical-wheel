#!/usr/bin/env python3
"""Validate encoder telemetry and summarize an actual capture using stdlib only."""
import argparse
import json
import math
from pathlib import Path
import statistics


def analyze(path):
    lines = Path(path).read_text(encoding="utf-8-sig").splitlines()
    samples = []
    errors = []
    metadata = []
    zero_boundary = False
    speed_config = {}
    for number, line in enumerate(lines, 1):
        if not line.startswith("ENC,"):
            if line.startswith("#"):
                metadata.append(line)
                if line.startswith("# ZERO,"):
                    zero_boundary = True
                if line.startswith("# ID,"):
                    for field in line.split(","):
                        key, separator, value = field.partition("=")
                        if separator and key in ("stop_timeout_us", "stop_min_us", "stop_periods"):
                            try:
                                parsed = int(value)
                                if parsed <= 0:
                                    raise ValueError("must be positive")
                                speed_config[key] = parsed
                            except ValueError:
                                errors.append(f"line {number}: invalid {key} configuration")
            continue
        fields = line.split(",")
        try:
            if len(fields) not in (11, 15):
                raise ValueError(f"expected 11 or 15 fields, received {len(fields)}")
            sample = dict(zip(
                ("t_us", "count", "angle_rad", "rpm", "A", "B", "invalid", "revolutions", "direction", "dropped_reports"),
                (int(fields[1]), int(fields[2]), float(fields[3]), float(fields[4]),
                 int(fields[5]), int(fields[6]), int(fields[7]), float(fields[8]), int(fields[9]), int(fields[10])),
            ))
            finite_fields = ("angle_rad", "rpm", "revolutions")
            if len(fields) == 15:
                sample.update(zip(
                    ("rpm_window", "edge_period_us", "edge_age_us", "speed_valid"),
                    (float(fields[11]), int(fields[12]), int(fields[13]), int(fields[14])),
                ))
                finite_fields += ("rpm_window",)
                if sample["edge_period_us"] < 0 or sample["edge_age_us"] < 0:
                    raise ValueError("negative edge period or age")
                if sample["speed_valid"] not in (0, 1):
                    raise ValueError("invalid speed_valid flag")
            if not all(math.isfinite(sample[key]) for key in finite_fields):
                raise ValueError("nonfinite measurement")
            if sample["t_us"] < 0 or sample["invalid"] < 0 or sample["dropped_reports"] < 0:
                raise ValueError("negative timestamp or invalid counter")
            if sample["A"] not in (0, 1) or sample["B"] not in (0, 1) or sample["direction"] not in (-1, 0, 1):
                raise ValueError("invalid logic level or direction")
            if abs(sample["angle_rad"] - sample["count"] * math.tau / 128) > 0.00001:
                raise ValueError("angle/count mismatch")
            if abs(sample["revolutions"] - sample["count"] / 128) > 0.000001:
                raise ValueError("revolutions/count mismatch")
            expected_direction = (sample["rpm"] > 0) - (sample["rpm"] < 0)
            if sample["direction"] != expected_direction:
                raise ValueError("RPM/direction mismatch")
            if len(fields) == 15:
                if not sample["speed_valid"]:
                    if sample["rpm"] != 0:
                        raise ValueError("unavailable edge speed must report zero RPM")
                else:
                    period = sample["edge_period_us"]
                    age = sample["edge_age_us"]
                    if period == 0:
                        raise ValueError("valid edge speed requires positive period")
                    cap = speed_config.get("stop_timeout_us")
                    if cap is not None:
                        if period >= cap:
                            raise ValueError("valid edge period exceeds configured limit")
                        timeout = cap
                        if "stop_min_us" in speed_config and "stop_periods" in speed_config:
                            timeout = min(cap, max(speed_config["stop_min_us"], period * speed_config["stop_periods"]))
                        if age >= timeout:
                            raise ValueError("valid edge speed exceeds stop timeout")
                    expected_speed = 60000000 / (128 * max(period, age))
                    if abs(abs(sample["rpm"]) - expected_speed) > 0.0001:
                        raise ValueError("RPM/edge-period/age mismatch")
            if samples and sample["t_us"] <= samples[-1]["t_us"]:
                raise ValueError("timestamp did not increase")
            if samples:
                previous = samples[-1]
                if sample["invalid"] < previous["invalid"] or sample["dropped_reports"] < previous["dropped_reports"]:
                    raise ValueError("cumulative diagnostic decreased")
                if not zero_boundary and sample["dropped_reports"] == previous["dropped_reports"]:
                    expected_rpm = (sample["count"] - previous["count"]) * 60000000 / (128 * (sample["t_us"] - previous["t_us"]))
                    window_rpm = sample.get("rpm_window", sample["rpm"])
                    if abs(window_rpm - expected_rpm) > 0.0001:
                        raise ValueError("RPM/count/time mismatch")
            samples.append(sample)
            zero_boundary = False
        except (ValueError, OverflowError) as error:
            errors.append(f"line {number}: {error}")
    if len(samples) < 2:
        errors.append("fewer than two valid telemetry records")
    intervals = [(b["t_us"] - a["t_us"]) / 1000 for a, b in zip(samples, samples[1:])]
    result = {
        "file": str(path), "samples": len(samples), "errors": errors,
        "metadata": metadata,
    }
    if samples:
        result.update({
            "duration_s": (samples[-1]["t_us"] - samples[0]["t_us"]) / 1e6,
            "first_count": samples[0]["count"], "last_count": samples[-1]["count"],
            "count_range": [min(s["count"] for s in samples), max(s["count"] for s in samples)],
            "AB_states_seen": sorted({f'{s["A"]}{s["B"]}' for s in samples}),
            "invalid_first": samples[0]["invalid"], "invalid_last": samples[-1]["invalid"],
            "dropped_reports_first": samples[0]["dropped_reports"], "dropped_reports_last": samples[-1]["dropped_reports"],
            "max_abs_rpm": max(abs(s["rpm"]) for s in samples),
            "directions_seen": sorted({s["direction"] for s in samples}),
            "zero_acknowledgments": [line for line in metadata if "ZERO" in line.upper()],
        })
    if intervals:
        result.update({
            "interval_ms_median": statistics.median(intervals),
            "interval_ms_min": min(intervals), "interval_ms_max": max(intervals),
            "report_hz": 1000 / statistics.mean(intervals),
        })
    refined_samples = [sample for sample in samples if "rpm_window" in sample]
    if refined_samples:
        nonzero_speeds = {sample["rpm"] for sample in refined_samples if sample["rpm"] != 0}
        valid_samples = [sample for sample in refined_samples if sample["speed_valid"]]
        result.update({
            "max_abs_rpm_window": max(abs(sample["rpm_window"]) for sample in refined_samples),
            "fine_nonzero_rpm_distinct_count": len(nonzero_speeds),
            "fine_nonzero_rpm_range": [min(nonzero_speeds), max(nonzero_speeds)] if nonzero_speeds else None,
            "speed_valid_samples": len(valid_samples),
            "edge_period_us_range_valid": [min(sample["edge_period_us"] for sample in valid_samples),
                                           max(sample["edge_period_us"] for sample in valid_samples)] if valid_samples else None,
            "edge_age_us_range_valid": [min(sample["edge_age_us"] for sample in valid_samples),
                                        max(sample["edge_age_us"] for sample in valid_samples)] if valid_samples else None,
        })
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture")
    parser.add_argument("--require-static", action="store_true", help="require unchanged count, zero RPM, no new invalid transitions")
    args = parser.parse_args()
    result = analyze(args.capture)
    if args.require_static and result["samples"]:
        if result["count_range"][0] != result["count_range"][1] or result["max_abs_rpm"] != 0:
            result["errors"].append("motion or phantom counts occurred during static capture")
        if result["invalid_last"] != result["invalid_first"]:
            result["errors"].append("new invalid transitions occurred during static capture")
    print(json.dumps(result, indent=2))
    raise SystemExit(bool(result["errors"]))
