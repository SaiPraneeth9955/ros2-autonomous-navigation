"""Shared scenario configuration for the Gazebo launcher and native harness."""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any


def _vector(value: Any, length: int, field: str) -> list[float]:
    if not isinstance(value, list) or len(value) != length or any(
        type(item) not in (float, int) or not math.isfinite(item) for item in value
    ):
        raise ValueError(f"{field} must contain {length} finite numbers")
    return [float(item) for item in value]


def _rect(value: Any, field: str) -> list[float]:
    v = _vector(value, 4, field)
    if v[0] >= v[2] or v[1] >= v[3]:
        raise ValueError(f"{field} corners must have positive extent")
    return v


def _pose(value: Any, size: int, field: str, bounds: list[float]) -> list[float]:
    v = _vector(value, size, field)
    if not (bounds[0] < v[0] < bounds[2] and bounds[1] < v[1] < bounds[3]):
        raise ValueError(f"{field} coordinates must lie inside bounds")
    return v


def _seconds(value: Any, field: str) -> float:
    seconds, = _vector([value], 1, field)
    if not 0 < seconds <= 600:
        raise ValueError(f"{field} must be in (0, 600]")
    return seconds


def load(path: Path) -> dict[str, Any]:
    cfg = json.loads(path.read_text(encoding="utf-8"))
    bounds = cfg["bounds"] = _rect(cfg["bounds"], "bounds")
    res, = _vector([cfg["resolution"]], 1, "resolution")
    if not .02 <= res <= 1 or (bounds[2] - bounds[0]) * (bounds[3] - bounds[1]) / res**2 > 2e6:
        raise ValueError("unsupported resolution or grid size")
    cfg["resolution"] = res
    for name, layout in cfg["layouts"].items():
        layout["obstacles"] = [_rect(r, f"{name} obstacle") for r in layout["obstacles"]]
        if len(layout["obstacles"]) > 256:
            raise ValueError(f"{name} has too many obstacles")
        layout["start"] = _pose(layout["start"], 3, f"{name} start", bounds)
        layout["goal"] = _pose(layout["goal"], 2, f"{name} goal", bounds)
        if "hazard" in layout:
            layout["hazard"] = _rect(layout["hazard"], f"{name} hazard")
            layout["hazard_at"] = _seconds(layout["hazard_at"], f"{name} hazard_at")
    for name, profile in cfg["profiles"].items():
        profile["noise"] = _vector(profile.get("noise", [0, 0, 0]), 3, f"{name} noise")
        profile["drop"] = _vector(profile.get("drop", [-1, -1]), 2, f"{name} drop")
        profile["slip"] = _vector(profile.get("slip", [-1, -1, 1]), 3, f"{name} slip")
        if (min(profile["noise"]) < 0 or profile["drop"][0] > profile["drop"][1] or
                profile["slip"][0] > profile["slip"][1] or not 0 < profile["slip"][2] <= 2):
            raise ValueError(f"invalid disturbance profile {name}")
    seeds = cfg["seeds"]
    if not seeds or any(type(s) is not int or not 0 <= s < 2**32 for s in seeds):
        raise ValueError("seeds must be unsigned 32-bit integers")
    if len(seeds) != len(set(seeds)):
        raise ValueError("duplicate seed")
    cfg["estimation_seconds"] = _seconds(cfg["estimation_seconds"], "estimation_seconds")
    for trial in cfg["navigation_trials"]:
        layout = cfg["layouts"][trial["layout"]]
        if trial["profile"] not in cfg["profiles"]:
            raise ValueError("unknown disturbance profile")
        trial["seconds"] = _seconds(trial["seconds"], "trial seconds")
        for key, size in (("start", 3), ("goal", 2)):
            trial[key] = _pose(trial.get(key, layout[key]), size, f"trial {key}", bounds)
    return cfg


def native_input(cfg: dict, mode: str, layout: dict, profile: dict, seed: int,
                 seconds: float, start: list[float] | None = None,
                 goal: list[float] | None = None) -> str:
    obstacles = layout["obstacles"]
    values = [
        mode, seed, *(start or layout["start"]), *(goal or layout["goal"]),
        *cfg["bounds"], cfg["resolution"], seconds, *profile["noise"],
        *profile["drop"], *profile["slip"], layout.get("hazard_at", -1),
        *layout.get("hazard", [0, 0, 1, 1]), len(obstacles),
        *(x for obstacle in obstacles for x in obstacle),
    ]
    return " ".join(map(str, values)) + "\n"
