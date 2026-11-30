"""Capture validation tests for legacy counts and period-based low-speed telemetry."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest


PROJECT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("analyze_capture", PROJECT / "tools" / "analyze_capture.py")
ANALYZER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ANALYZER)
IDENTITY = "# ID,firmware=1.1.0,stop_timeout_us=3000000,stop_min_us=200000,stop_periods=3"


def record(t_us, count=0, rpm=0, *, window=None, period=0, age=0, valid=0, invalid=0, dropped=0):
    fields = ["ENC", t_us, count, f"{count * math.tau / 128:.9f}", f"{rpm:.9f}",
              0, 0, invalid, f"{count / 128:.9f}", (rpm > 0) - (rpm < 0), dropped]
    if window is not None:
        fields.extend((f"{window:.9f}", period, age, valid))
    return ",".join(map(str, fields))


class AnalyzeCaptureTests(unittest.TestCase):
    def analyze(self, *lines):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.log"
            path.write_text("\n".join(lines) + "\n", encoding="utf-8")
            return ANALYZER.analyze(path)

    def assert_invalid(self, expected_error, line, *, identity=IDENTITY):
        result = self.analyze(identity, record(980000, window=0), line)
        self.assertTrue(any(expected_error in error for error in result["errors"]), result)

    def test_historical_evidence_summaries_are_unchanged(self):
        for stem in ("board-only-steady", "board-only-zero", "wired-idle-02", "wired-forward-01",
                     "wired-reverse-01", "wired-partial-01", "wired-zero-final"):
            with self.subTest(capture=stem):
                expected = json.loads((PROJECT / "validation" / f"{stem}.json").read_text())
                actual = ANALYZER.analyze(PROJECT / "validation" / f"{stem}.log")
                actual["file"] = expected["file"]
                self.assertEqual(expected, actual)

    def test_legacy_count_speed_and_output_shape(self):
        result = self.analyze(record(1000000), record(1020000, count=-1, rpm=-23.4375))
        self.assertEqual([], result["errors"])
        self.assertEqual(23.4375, result["max_abs_rpm"])
        self.assertNotIn("max_abs_rpm_window", result)

    def test_refined_speed_is_independent_of_window_count(self):
        result = self.analyze(
            IDENTITY,
            record(1000000, rpm=1.5625, window=0, period=300000, age=100000, valid=1),
            record(1020000, rpm=1.5625, window=0, period=300000, age=120000, valid=1),
            record(1040000, count=1, rpm=60000000 / (128 * 140000), window=23.4375,
                   period=140000, age=0, valid=1),
            record(1400000, count=1, rpm=60000000 / (128 * 360000), window=0,
                   period=140000, age=360000, valid=1),
        )
        self.assertEqual([], result["errors"])
        self.assertEqual(23.4375, result["max_abs_rpm_window"])
        self.assertEqual(3, result["fine_nonzero_rpm_distinct_count"])
        self.assertEqual(4, result["speed_valid_samples"])
        self.assertEqual([140000, 300000], result["edge_period_us_range_valid"])
        self.assertEqual([0, 360000], result["edge_age_us_range_valid"])
        self.assertAlmostEqual(1.302083333, result["fine_nonzero_rpm_range"][0])

    def test_zero_restarts_window_without_erasing_physical_speed(self):
        result = self.analyze(
            IDENTITY,
            record(1000000, count=65, rpm=1.5625, window=0, period=300000, age=100000, valid=1),
            "# ZERO,t_us=1010000,count=0",
            record(1020000, rpm=1.5625, window=0, period=300000, age=120000, valid=1),
            record(1040000, rpm=1.5625, window=0, period=300000, age=140000, valid=1),
        )
        self.assertEqual([], result["errors"])
        self.assertEqual(65, result["first_count"])
        self.assertEqual(0, result["last_count"])
        self.assertEqual(1.5625, result["max_abs_rpm"])

    def test_first_edge_may_have_window_speed_before_period_is_available(self):
        result = self.analyze(record(1000000, window=0),
                              record(1020000, count=1, window=23.4375))
        self.assertEqual([], result["errors"])
        self.assertEqual(0, result["speed_valid_samples"])
        self.assertIsNone(result["edge_period_us_range_valid"])
        self.assertIsNone(result["fine_nonzero_rpm_range"])

    def test_dropped_report_boundary_skips_window_comparison(self):
        result = self.analyze(record(1000000, window=0),
                              record(1040000, count=7, window=0, dropped=1))
        self.assertEqual([], result["errors"])

    def test_bad_extended_measurements_are_rejected(self):
        cases = (
            ("RPM/count/time mismatch", dict(window=1)),
            ("nonfinite measurement", dict(window=math.nan)),
            ("negative edge period or age", dict(window=0, period=-1)),
            ("negative edge period or age", dict(window=0, age=-1)),
            ("invalid speed_valid flag", dict(window=0, valid=2)),
            ("positive period", dict(rpm=1, window=0, valid=1)),
            ("unavailable edge speed", dict(rpm=1, window=0)),
            ("RPM/edge-period/age mismatch", dict(rpm=9, window=0, period=300000, valid=1)),
            ("configured limit", dict(rpm=0.15625, window=0, period=3000000, valid=1)),
            ("stop timeout", dict(rpm=1.5625, window=0, period=100000, age=300000, valid=1)),
            ("negative timestamp or invalid counter", dict(window=0, invalid=-1)),
        )
        for expected_error, values in cases:
            with self.subTest(values=values):
                self.assert_invalid(expected_error, record(1000000, **values))

    def test_no_timeout_configuration_is_invented_for_headerless_data(self):
        rpm = 60000000 / (128 * 4000000)
        result = self.analyze(record(1000000, rpm=rpm, window=0, period=4000000, valid=1),
                              record(1020000, rpm=rpm, window=0, period=4000000, age=20000, valid=1))
        self.assertEqual([], result["errors"])

    def test_invalid_timeout_metadata_is_reported(self):
        result = self.analyze("# ID,stop_timeout_us=invalid", record(1000000), record(1020000))
        self.assertTrue(any("invalid stop_timeout_us" in error for error in result["errors"]))


if __name__ == "__main__":
    unittest.main()
