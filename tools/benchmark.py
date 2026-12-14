#!/usr/bin/env python3
"""Run the native C++ trial matrix and retain telemetry for every trial."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import platform
from statistics import fmean, median
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src/mobile_navigation"
sys.path.insert(0, str(PACKAGE))
from nav_experiments.metrics import heading_rmse, path_length, percentile, position_rmse, wrap
from nav_experiments.scenarios import load, native_input

SAMPLE = ("t truth_x truth_y truth_yaw wheel_x wheel_y wheel_yaw ekf_x ekf_y ekf_yaw "
          "imu range v w state collision tracking_error estimator_us controller_us").split()
PLAN = "layout repeat algorithm success length_m expanded latency_us".split()


def write_csv(path: Path, fields: list[str], rows) -> None:
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def invoke(exe: Path, data: str, timeout: float):
    before = time.monotonic()
    try:
        result = subprocess.run([str(exe.resolve())], input=data, capture_output=True,
                                encoding="utf-8", errors="replace", timeout=timeout, check=False)
        return result.stdout, result.stderr, "process_error" if result.returncode else "", time.monotonic() - before
    except subprocess.TimeoutExpired as error:
        stdout = error.stdout or b""
        stderr = error.stderr or b""
        return stdout.decode("utf-8", "replace"), stderr.decode("utf-8", "replace"), "process_timeout", time.monotonic() - before
    except OSError as error:
        return "", str(error), "launch_error", time.monotonic() - before


def parse_samples(output: str):
    samples, path = [], []
    outcome, collisions = "missing_outcome", 0
    for kind, *fields in csv.reader(output.splitlines()):
        if kind == "sample" and len(fields) == len(SAMPLE):
            samples.append({key: raw if key == "state" else float(raw)
                            for key, raw in zip(SAMPLE, fields, strict=True)})
        elif kind == "path" and len(fields) == 2:
            path.append({"x": float(fields[0]), "y": float(fields[1])})
        elif kind == "outcome" and len(fields) == 2:
            outcome, collisions = fields[0], int(fields[1])
    return samples, path, outcome, collisions


def route_stats(output: str) -> dict:
    fields = ["raw_grid_cells", "raw_grid_length_m", "waypoint_count", "waypoint_length_m"]
    for kind, *values in csv.reader(output.splitlines()):
        if kind == "route" and len(values) == len(fields):
            return dict(zip(fields, map(float, values), strict=True))
    return {}


def summarize(samples: list[dict], goal: list[float] | None, hazard_at: float = -1) -> dict:
    if not samples:
        return {}
    series = {key: [tuple(row[f"{key}_{ax}"] for ax in ("x", "y", "yaw")) for row in samples]
              for key in ("truth", "wheel", "ekf")}
    stats = {}
    for method in ("wheel", "ekf"):
        stats[f"{method}_rmse_m"] = position_rmse(series["truth"], series[method])
        stats[f"{method}_heading_rad"] = heading_rmse(series["truth"], series[method])
    t0, end = samples[0]["t"], samples[-1]
    stats.update(elapsed_sim_s=end["t"] - t0, traveled_m=path_length(series["truth"]),
                 estimator_median_us=median(row["estimator_us"] for row in samples),
                 estimator_p95_us=percentile([row["estimator_us"] for row in samples], .95))
    tracking = [r["tracking_error"] for r in samples if r["tracking_error"] >= 0]
    if goal is not None:
        stats["goal_error_m"] = math.hypot(end["truth_x"] - goal[0], end["truth_y"] - goal[1])
    if tracking:
        stats.update(tracking_rmse_m=math.sqrt(fmean(d*d for d in tracking)),
                     controller_median_us=median(row["controller_us"] for row in samples),
                     controller_p95_us=percentile([row["controller_us"] for row in samples], .95))
    if len(samples) > 1:
        stats["sample_rate_sim_hz"] = (len(samples) - 1) / (end["t"] - t0)
    dropped = [i for i, r in enumerate(samples) if not r["imu"]]
    if dropped and dropped[-1] + 1 < len(samples):
        last = dropped[-1]
        before, after = samples[last], samples[last + 1]
        stats["dropout_last_heading_error_rad"] = abs(wrap(before["ekf_yaw"] - before["truth_yaw"]))
        stats["dropout_first_return_heading_error_rad"] = abs(wrap(after["ekf_yaw"] - after["truth_yaw"]))
    if end["state"] == "proximity" and hazard_at >= 0:
        threshold = next((r["t"] for r in samples if r["t"] >= hazard_at and r["range"] < .48), None)
        if threshold is not None:
            stats.update(hazard_to_stop_sim_s=end["t"] - hazard_at,
                         observed_violation_to_zero_sim_s=end["t"] - threshold)
    return stats


def run(exe: Path, matrix: Path, out: Path, timeout: float) -> dict:
    cfg = load(matrix)
    out.mkdir(parents=True, exist_ok=True)
    rows, trials = [], []
    for name, layout in cfg["layouts"].items():
        source = native_input(cfg, "planning", layout, cfg["profiles"]["clean"], 0, 1)
        output, stderr, error, elapsed = invoke(exe, source, timeout)
        if stderr:
            (out / f"planning-{name}.log").write_text(stderr, encoding="utf-8")
        parsed = []
        for kind, *fields in csv.reader(output.splitlines()):
            if kind == "plan" and len(fields) == 6:
                parsed.append(dict(zip(PLAN, [name, *fields], strict=True)))
        rows.extend(parsed)
        trials.append(dict(mode="planning", layout=name, outcome=error or (
            "measured" if len(parsed) == 60 else "incomplete"), wall_s=elapsed))
    write_csv(out / "planning.csv", PLAN, rows)

    def collect(mode, key, name, profile, seed, duration, location):
        layout = cfg["layouts"][name]
        goal = location.get("goal", layout["goal"])
        source = native_input(cfg, mode, layout, cfg["profiles"][profile], seed, duration,
                              location.get("start"), goal)
        output, stderr, error, elapsed = invoke(exe, source, timeout)
        samples, points, outcome, collisions = parse_samples(output)
        write_csv(out / f"{key}.csv", SAMPLE, samples)
        write_csv(out / f"{key}-path.csv", ["x", "y"], points)
        if stderr:
            (out / f"{key}.log").write_text(stderr, encoding="utf-8")
        trial = dict(mode=mode, key=key, layout=name, profile=profile, seed=seed,
                     outcome=error or outcome, collisions=collisions, wall_s=elapsed, samples=len(samples))
        trial.update(summarize(samples, goal if mode == "navigation" else None, layout.get("hazard_at", -1)))
        trial.update(route_stats(output))
        trials.append(trial)

    for profile in cfg["profiles"]:
        for seed in cfg["seeds"]:
            collect("estimation", f"est-{profile}-{seed}", "open", profile, seed,
                    cfg["estimation_seconds"], {})
    for index, trial in enumerate(cfg["navigation_trials"]):
        for seed in cfg["seeds"]:
            collect("navigation", f"nav-{index}-{seed}", trial["layout"], trial["profile"],
                    seed, trial["seconds"], trial)
    record = {"backend": "C++ fixed-step kinematic harness", "platform": platform.platform(),
              "python": platform.python_version(), "matrix": matrix.name,
              "matrix_sha256": hashlib.sha256(matrix.read_bytes()).hexdigest(), "trials": trials}
    (out / "trials.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    return record


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, required=True)
    parser.add_argument("--matrix", type=Path, default=PACKAGE / "config/matrix.json")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=10)
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    record = run(args.exe, args.matrix, args.out, args.timeout)
    for mode in ("planning", "estimation", "navigation"):
        counts = {}
        for trial in record["trials"]:
            if trial["mode"] == mode:
                status = trial["outcome"]
                counts[status] = counts.get(status, 0) + 1
        print(f"{mode}: {counts}")
    if any(t["outcome"] in {"process_error", "process_timeout", "launch_error",
                            "missing_outcome", "incomplete"} for t in record["trials"]):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
