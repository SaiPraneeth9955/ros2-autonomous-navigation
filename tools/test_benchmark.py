import json
import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest

from benchmark import PACKAGE, invoke, parse_samples, summarize
from nav_experiments.metrics import heading_rmse, interpolation, path_length, percentile, position_rmse
from nav_experiments.scenarios import load, native_input
from report_gazebo import results_table


class ExperimentTests(unittest.TestCase):
    def test_gazebo_report_keeps_failed_attempts_and_deadlines(self):
        cfg = load(PACKAGE / "config/matrix.json")
        runs = [
            {"trial": 0, "seed": 11, "evidence_dir": "trial-0-11", "verdict": "validated", "probe": {
                "outcome": "reached", "truth_final_goal_error_m": .125,
                "control_timing": {"deadline_missed": {"misses": 2, "count": 100}},
            }},
            {"trial": 4, "seed": 11, "evidence_dir": "trial-4-11", "verdict": "wall_timeout"},
            {"trial": 5, "seed": 11, "evidence_dir": "trial-5-11", "verdict": "validated",
             "probe": {"outcome": "blocked"}},
        ]
        report = results_table(runs, cfg)
        for text in ("1/2 goal-seeking", "2/100", "wall_timeout", "0.125", "trial-0-11/telemetry.csv"):
            self.assertIn(text, report)

    def test_distance_metrics(self):
        self.assertAlmostEqual(position_rmse([(0, 0, 0), (1, 0, 0)], [(3, 4, 0), (1, 0, 0)]),
                               math.sqrt(12.5))
        self.assertAlmostEqual(heading_rmse([(0, 0, math.pi-.1)], [(0, 0, -math.pi+.1)]), .2)
        self.assertEqual(path_length([(0, 0), (3, 4), (3, 5)]), 6)
        self.assertAlmostEqual(percentile([30, 10, 20], .95), 29)

    def test_interpolation_wrap_and_gaps(self):
        series = [(1., 0., 0., math.pi-.1), (1.1, 2., 0., -math.pi+.1), (2., 3., 0., 0.)]
        stamps = [row[0] for row in series]
        p = interpolation(series, stamps, 1.05)
        self.assertAlmostEqual(p[0], 1)
        self.assertAlmostEqual(abs(p[2]), math.pi)
        self.assertIsNone(interpolation(series, stamps, 1.5))
        self.assertIsNone(interpolation(series, stamps, .5))

    def test_config_and_serialization(self):
        cfg = load(PACKAGE / "config/matrix.json")
        self.assertEqual(len(cfg["layouts"]), 5)
        layout, profile = cfg["layouts"]["narrow"], cfg["profiles"]["slip"]
        first = native_input(cfg, "navigation", layout, profile, 11, 60)
        self.assertEqual(first, native_input(cfg, "navigation", layout, profile, 11, 60))
        self.assertNotEqual(first, native_input(cfg, "navigation", layout, profile, 23, 60))
        cfg["layouts"]["open"]["start"][0] = True
        with TemporaryDirectory() as directory:
            path = Path(directory) / "bad.json"
            path.write_text(json.dumps(cfg), encoding="utf-8")
            with self.assertRaises(ValueError):
                load(path)

    def test_failure_recording(self):
        self.assertEqual(invoke(Path("missing-native-exe"), "", 1)[2], "launch_error")
        self.assertEqual(parse_samples("outcome,blocked,0\n")[2:], ("blocked", 0))
        self.assertEqual(parse_samples("outcome,collision,1\n")[2:], ("collision", 1))
        self.assertEqual(parse_samples("path,0,0\n")[2], "missing_outcome")

    def test_subprocess_timeout_retains_partial_log(self):
        timeout = subprocess.TimeoutExpired("trial", .01, output=b"path,0,0\n", stderr=b"trace")
        from unittest.mock import patch
        with patch("benchmark.subprocess.run", side_effect=timeout):
            self.assertEqual(invoke(Path("trial"), "", .01)[:3],
                             ("path,0,0\n", "trace", "process_timeout"))

    def test_aggregation_includes_terminal_sample(self):
        raw = ("sample,0,0,0,0,0,0,0,0,0,0,1,6,.1,0,tracking,0,0,1,1\n"
               "sample,0.05,0.1,0,0,0.2,0,0,0.1,0,0,1,0.4,0,0,proximity,0,0.02,3,3\n"
               "outcome,proximity,0\n")
        samples, _, _, _ = parse_samples(raw)
        stats = summarize(samples, [1, 0], .025)
        self.assertAlmostEqual(stats["goal_error_m"], .9)
        self.assertAlmostEqual(stats["wheel_rmse_m"], math.sqrt(.005))
        self.assertEqual(stats["observed_violation_to_zero_sim_s"], 0)
        self.assertEqual(stats["sample_rate_sim_hz"], 20)
