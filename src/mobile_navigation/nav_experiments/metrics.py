"""Timestamp and error metrics shared by benchmark reports."""
from __future__ import annotations

from bisect import bisect_left
import math
from statistics import fmean


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def percentile(values: list[float], fraction: float) -> float:
    if not values or not 0 <= fraction <= 1:
        raise ValueError("percentile needs samples and a fraction in [0, 1]")
    ordered = sorted(values)
    at = (len(ordered) - 1) * fraction
    low, high = math.floor(at), math.ceil(at)
    return ordered[low] + (at - low) * (ordered[high] - ordered[low])


def interpolation(series: list[tuple[float, float, float, float]], stamps: list[float],
                  t: float, max_gap: float = .12) -> tuple[float, float, float] | None:
    index = bisect_left(stamps, t)
    if index < len(stamps) and stamps[index] == t:
        return series[index][1:]
    if not 0 < index < len(series):
        return None
    a, b = series[index - 1], series[index]
    dt = b[0] - a[0]
    if dt <= 0 or dt > max_gap:
        return None
    f = (t - a[0]) / dt
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]),
            wrap(a[3] + f * wrap(b[3] - a[3])))


def position_rmse(truth, estimate) -> float:
    return math.sqrt(fmean((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2
                           for a, b in zip(truth, estimate, strict=True)))


def heading_rmse(truth, estimate) -> float:
    return math.sqrt(fmean(wrap(a[2] - b[2]) ** 2 for a, b in zip(truth, estimate, strict=True)))


def path_length(points) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
