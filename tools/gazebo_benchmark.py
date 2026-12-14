#!/usr/bin/env python3
"""Execute isolated Gazebo trials on a sourced Ubuntu ROS 2 Jazzy workspace."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import mkdtemp
import time
import uuid

from nav_experiments.scenarios import load


def stop(process: subprocess.Popen) -> None:
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        process.wait(timeout=5)
        return
    try:
        process.wait(timeout=12)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=5)


def run_trial(matrix, index, seed, expected, goal, output, timeout, sim_timeout):
    try:
        output.mkdir(parents=True)
    except FileExistsError:
        output = Path(mkdtemp(prefix=output.name + "-", dir=output.parent))
    env = {**os.environ, "GZ_PARTITION": f"nav_{uuid.uuid4().hex}",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "LIBGL_ALWAYS_SOFTWARE": "1"}
    env.setdefault("ROS_DOMAIN_ID", "67")
    launch = ["ros2", "launch", "mobile_navigation", "navigation.launch.py", f"trial:={index}",
              f"matrix:={matrix}", f"seed:={seed}", "headless:=true", "rviz:=false"]
    probe = [sys.executable, str(Path(__file__).with_name("gazebo_probe.py")), "--expect", expected,
             "--goal", *map(str, goal), "--timeout", str(timeout), "--sim-timeout", str(sim_timeout),
             "--output", str(output)]
    before = time.monotonic()
    status = "unstarted"
    with (output / "launch.log").open("w", encoding="utf-8") as log, (
        output / "probe.log").open("w", encoding="utf-8") as result:
        processes = []
        try:
            collector = subprocess.Popen(probe, env=env, stdout=result, stderr=subprocess.STDOUT,
                                         start_new_session=True)
            processes.append(collector)
            simulation = subprocess.Popen(launch, env=env, stdout=log, stderr=subprocess.STDOUT,
                                          start_new_session=True)
            processes.append(simulation)
            while collector.poll() is None and simulation.poll() is None and (
                time.monotonic() - before <= timeout + 15
            ):
                time.sleep(.25)
            status = ("validated" if collector.poll() == 0 else
                      "probe_failed" if collector.poll() is not None else
                      "launch_exited" if simulation.poll() is not None else "wall_timeout")
        except OSError as error:
            log.write(str(error) + "\n")
            status = "launch_error"
        finally:
            for process in reversed(processes):
                stop(process)
    record = output / "result.json"
    data = json.loads(record.read_text(encoding="utf-8")) if record.exists() else {}
    return dict(trial=index, seed=seed, verdict=status, wall_s=time.monotonic() - before,
                evidence_dir=output.name,
                probe=data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--matrix", type=Path, default=Path(__file__).resolve().parents[1] /
                        "src/mobile_navigation/config/matrix.json")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=155)
    parser.add_argument("--trials", type=int, nargs="+", default=[0, 5, 6])
    parser.add_argument("--seeds", type=int, nargs="+", default=[11])
    args = parser.parse_args()
    matrix = args.matrix.resolve()
    cfg = load(matrix)
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for index in args.trials:
        if not 0 <= index < len(cfg["navigation_trials"]):
            parser.error(f"invalid trial index {index}")
        trial = cfg["navigation_trials"][index]
        layout = cfg["layouts"][trial["layout"]]
        expected = trial.get("expect", "proximity" if "hazard" in layout else
                             "blocked" if trial["layout"] == "blocked" else "reached")
        for seed in args.seeds:
            run = run_trial(matrix, index, seed, expected, trial["goal"],
                            args.output / f"trial-{index}-{seed}", args.timeout, trial["seconds"])
            results.append(run)
            (args.output / "gazebo_trials.json").write_text(json.dumps(results, indent=2) + "\n",
                                                            encoding="utf-8")
            print(f"trial {index}, seed {seed}: {run['verdict']}", flush=True)
    raise SystemExit(int(any(run["verdict"] != "validated" for run in results)))


if __name__ == "__main__":
    main()
