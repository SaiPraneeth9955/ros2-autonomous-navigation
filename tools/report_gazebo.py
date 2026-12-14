#!/usr/bin/env python3
"""Write a physics-result table and plot trajectories from captured ROS telemetry."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from benchmark import PACKAGE
from nav_experiments.scenarios import load


def value(number, digits=3):
    return f"{number:.{digits}f}" if number is not None else "—"


def results_table(runs, matrix):
    lines = ["# Gazebo Harmonic navigation results", "",
             "The table is regenerated from [gazebo_trials.json](gazebo_trials.json).",
             "Pose errors and rates use simulation timestamps. Control callback timing uses the wall clock.", "",
             "| Scenario | Seed | Outcome | Check | Final error (m) | Wheel RMSE (m) | EKF RMSE (m) | "
             "Candidate period median / P95 (ms) | Control work median / P95 (ms) | "
             "Callback lateness P95 (ms) | Deadlines missed / observed |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for run in runs:
        case = matrix["navigation_trials"][run["trial"]]
        probe = run.get("probe", {})
        timing = probe.get("control_timing", {})
        miss = timing.get("deadline_missed", {})
        misses = f"{miss['misses']}/{miss['count']}" if miss else "—"
        period = " / ".join(value(probe.get(f"control_candidate_{p}_period_wall_ms")) for p in ("median", "p95"))
        work = " / ".join(value(timing.get("control_work_ms", {}).get(p)) for p in ("median", "p95"))
        fields = [f"[{case['layout']} / {case['profile']}]({run['evidence_dir']}/telemetry.csv)"
                  if probe else f"{case['layout']} / {case['profile']}",
                  run["seed"], probe.get("outcome", "—"), run["verdict"],
                  value(probe.get("truth_final_goal_error_m")), value(probe.get("wheel_rmse_m")),
                  value(probe.get("ekf_rmse_m")), period, work,
                  value(timing.get("timer_lateness_ms", {}).get("p95")),
                  misses]
        lines.append("| " + " | ".join(map(str, fields)) + " |")
    intended = [r for r in runs if matrix["navigation_trials"][r["trial"]]["layout"]
                not in ("blocked", "stop")]
    progressed = sum(r.get("probe", {}).get("outcome") == "reached" and r["verdict"] == "validated"
                     for r in intended)
    lines.extend(["", f"Validated goal completions were {progressed}/{len(intended)} goal-seeking attempts.",
                  "Telemetry and launch logs record failed and timed-out trials.", ""])
    return "\n".join(lines)


def trajectories(runs, matrix, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    choices = {}
    for run in runs:
        path = out / run["evidence_dir"] / "telemetry.csv"
        if path.is_file() and run.get("probe", {}).get("ekf_aligned_samples", 0):
            choices.setdefault(run["trial"], (run, path))
    if not choices:
        raise ValueError("No Gazebo trajectory telemetry with aligned pose samples")
    columns = min(len(choices), 3)
    row_count = (len(choices) + columns - 1) // columns
    fig, axes = plt.subplots(row_count, columns, figsize=(4.5 * columns, 3.9 * row_count),
                             layout="constrained", squeeze=False)
    for axis in axes.flat:
        axis.set_visible(False)
    for axis, (run, data_file) in zip(axes.flat, choices.values()):
        axis.set_visible(True)
        case = matrix["navigation_trials"][run["trial"]]
        layout = matrix["layouts"][case["layout"]]
        with data_file.open(encoding="utf-8", newline="") as stream:
            data = list(csv.DictReader(stream))
        obstacles = layout["obstacles"] + ([layout["hazard"]] if "hazard" in layout else [])
        for x0, y0, x1, y1 in obstacles:
            axis.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, facecolor="#8091a1", alpha=.55))
        for key, label, color, style in (
            ("waypoint", "A* path", "#855399", "--"), ("truth", "Gazebo truth", "#152834", "-"),
            ("wheel", "Wheel", "#bf6428", ":"), ("ekf", "EKF", "#00796e", "--"),
        ):
            series = [(float(r["value_1"]), float(r["value_2"])) for r in data if r["stream"] == key]
            if series:
                axis.plot(*zip(*series), style, label=label, color=color, linewidth=1.6)
        axis.scatter(*case["goal"], marker="x", color="#a11630", label="Requested goal")
        x0, y0, x1, y1 = matrix["bounds"]
        axis.set(xlim=(x0, x1), ylim=(y0, y1), xlabel="x (m)", ylabel="y (m)", aspect="equal",
                 title=f"{case['layout']} · {case['profile']} · {run['probe']['outcome']}")
        axis.grid(alpha=.2)
    axes.flat[0].legend(fontsize=8)
    fig.suptitle("Gazebo navigation telemetry", fontweight="bold")
    fig.savefig(out / "trajectories.png", dpi=155)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--matrix", type=Path, default=PACKAGE / "config/matrix.json")
    parser.add_argument("--plots", action="store_true")
    args = parser.parse_args()
    runs = json.loads((args.output / "gazebo_trials.json").read_text(encoding="utf-8"))
    matrix = load(args.matrix)
    (args.output / "RESULTS.md").write_text(results_table(runs, matrix), encoding="utf-8")
    if args.plots:
        trajectories(runs, matrix, args.output)


if __name__ == "__main__":
    main()
