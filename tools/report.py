#!/usr/bin/env python3
"""Regenerate the benchmark tables and diagnostic plots from retained telemetry."""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from statistics import median

from benchmark import PACKAGE
from nav_experiments.metrics import percentile
from nav_experiments.scenarios import load


def rows(path: Path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def plan_stats(planning, layout, algo):
    data = [r for r in planning if r["layout"] == layout and r["algorithm"] == algo]
    if not data:
        return ("0/0", "—", "—", "—", "—")
    successful = [r for r in data if int(r["success"])]
    latencies = [float(r["latency_us"]) for r in data]
    return (f"{len(successful)}/{len(data)}",
            f"{median(float(r['length_m']) for r in successful):.3f}" if successful else "—",
            f"{median(int(r['expanded']) for r in data):.0f}",
            f"{median(latencies):.2f}", f"{percentile(latencies, .95):.2f}")


def table(header, data):
    return ["| " + " | ".join(header) + " |", "| " + " | ".join("---" for _ in header) + " |",
            *("| " + " | ".join(map(str, row)) + " |" for row in data)]


def report(out: Path) -> None:
    data = json.loads((out / "trials.json").read_text(encoding="utf-8"))
    trials = data["trials"]
    planning = rows(out / "planning.csv")
    links = "[planning.csv](planning.csv) and [trials.json](trials.json)"
    report_lines = ["# Native benchmark results", "",
                    "Backend is the C++ fixed-step kinematic harness. Timings are wall-clock "
                    "samples within this process. Motion and deadlines use simulated time.", "",
                    f"Source data are {links}. Individual CSV files contain aligned pose samples.", "",
                    "## A. State estimation", "", "Values are medians across the three seeds.", ""]
    estimation = []
    for profile in dict.fromkeys(t["profile"] for t in trials if t["mode"] == "estimation"):
        group = [t for t in trials if t["mode"] == "estimation" and t["profile"] == profile]
        measured = [t for t in group if t["outcome"] == "measured"]
        values = [f"{median(t[key] for t in measured):.4f}" if measured else "—" for key in
                  ("wheel_rmse_m", "ekf_rmse_m", "wheel_heading_rad", "ekf_heading_rad")]
        estimation.append((profile, f"{len(measured)}/{len(group)}", *values))
    report_lines += table(("Profile", "Measured", "Wheel position RMSE (m)", "EKF position RMSE (m)",
                           "Wheel heading RMSE (rad)", "EKF heading RMSE (rad)"), estimation)
    report_lines += ["", "## B. Planning", "",
                     "Each algorithm has 30 timed repetitions per layout. Grid construction "
                     "and warm-up are excluded.", ""]
    report_lines += table(("Layout", "Algorithm", "Routes found", "Length (m)", "Expanded cells",
                           "Median (µs)", "P95 (µs)"),
                          [(layout, algo, *plan_stats(planning, layout, algo))
                           for layout in dict.fromkeys(t["layout"] for t in trials if t["mode"] == "planning")
                           for algo in ("astar", "dijkstra")])
    report_lines += ["", "## C. Closed-loop navigation", "",
                     "Terminal outcomes include expected safety and route-rejection tests. "
                     "Error and time are medians over the rows with a corresponding measurement.", ""]
    navigation = []
    for layout, profile in dict.fromkeys((t["layout"], t["profile"]) for t in trials
                                         if t["mode"] == "navigation"):
        group = [t for t in trials if t["mode"] == "navigation" and t["layout"] == layout and
                 t["profile"] == profile]
        counts = Counter(t["outcome"] for t in group)
        values = []
        for key in ("goal_error_m", "elapsed_sim_s", "tracking_rmse_m", "traveled_m"):
            observed = [t[key] for t in group if key in t]
            values.append(f"{median(observed):.3f}" if observed else "—")
        navigation.append((layout, profile, len(group), ", ".join(f"{k} × {v}" for k, v in counts.items()),
                           sum(t["collisions"] for t in group), *values))
    report_lines += table(("Layout", "Profile", "Trials", "Outcome", "Collisions", "Goal error (m)",
                           "Terminal time (sim s)", "Tracking RMSE (m)", "Travel (m)"), navigation)
    (out / "RESULTS.md").write_text("\n".join(report_lines) + "\n", encoding="utf-8")


def plots(out: Path, matrix: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    config = load(matrix)
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.titleweight": "bold", "figure.facecolor": "#f7f8fa"})

    def col(data, key):
        return [float(r[key]) for r in data]

    fig, axes = plt.subplots(1, 3, figsize=(14, 4.8), layout="constrained")
    for axis, name, title in zip(axes, ("est-slip-11", "nav-1-11", "nav-6-11"),
                                 ("Heading fusion under wheel degradation",
                                  "Indoor closed-loop run", "Unmapped obstacle stop"), strict=True):
        data = rows(out / f"{name}.csv")
        planned = rows(out / f"{name}-path.csv")
        axis.set_title(title, fontsize=11)
        if planned:
            layout = config["layouts"]["indoor" if name == "nav-1-11" else "stop"]
            for x0, y0, x1, y1 in [*layout["obstacles"], *([layout["hazard"]]
                                                           if "hazard" in layout else [])]:
                axis.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, color="#586879", alpha=.38))
            axis.plot(col(planned, "x"), col(planned, "y"), color="#8a55a4", linestyle="--",
                      linewidth=1.5, label="A* waypoints")
            axis.scatter(float(data[-1]["truth_x"]), float(data[-1]["truth_y"]), s=32,
                         marker="s", color="#202733", zorder=5)
            if name == "nav-6-11":
                axis.set_xlim(.5, 3.5)
                axis.set_ylim(1.6, 4.1)
            else:
                axis.set_xlim(0, 8)
                axis.set_ylim(0, 6)
        for source, label, color, style in (
            ("truth", "Reference pose", "#263544", "-"), ("wheel", "Wheel only", "#cf6a20", ":"),
            ("ekf", "Wheel + IMU EKF", "#007d78", "--"),
        ):
            axis.plot(col(data, source+"_x"), col(data, source+"_y"), style,
                      linewidth=1.8, color=color, label=label)
        axis.set(xlabel="x (m)", ylabel="y (m)", aspect="equal")
        axis.grid(alpha=.22)
        axis.legend(loc="best", fontsize=8, frameon=True)
    fig.suptitle("Native kinematic experiments · seed 11", fontsize=16, fontweight="bold")
    fig.savefig(out / "trajectories.png", dpi=155)
    plt.close(fig)

    planning = rows(out / "planning.csv")
    layouts = list(dict.fromkeys(r["layout"] for r in planning))
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.5), layout="constrained")
    for offset, algo, color in ((-.17, "astar", "#007d78"), (.17, "dijkstra", "#738197")):
        stats = [plan_stats(planning, layout, algo) for layout in layouts]
        for axis, index in zip(axes, (2, 3), strict=True):
            axis.bar([i+offset for i in range(len(layouts))], [float(s[index]) for s in stats],
                     width=.32, color=color, label="A*" if algo == "astar" else "Dijkstra")
    for axis, title, units in zip(axes, ("Cells expanded", "Planning latency"), ("cells", "µs"), strict=True):
        axis.set_xticks(range(len(layouts)), layouts)
        axis.set_ylabel(units)
        axis.set_title(title)
        axis.grid(axis="y", alpha=.22)
        axis.legend()
    fig.suptitle("Median over 30 timed calls per layout", fontsize=15, fontweight="bold")
    fig.savefig(out / "planning.png", dpi=155)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--matrix", type=Path, default=PACKAGE / "config/matrix.json")
    parser.add_argument("--plots", action="store_true")
    args = parser.parse_args()
    report(args.output)
    if args.plots:
        plots(args.output, args.matrix)


if __name__ == "__main__":
    main()
