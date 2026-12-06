"""Timestamp alignment for planar trajectory scoring."""

from bisect import bisect_left
from math import hypot, sqrt
from statistics import fmean

Point = tuple[float, float, float]


def align(truth: list[Point], stamp: float) -> tuple[float, float] | None:
    index = bisect_left(truth, (stamp, -float("inf"), -float("inf")))
    if index < len(truth) and truth[index][0] == stamp:
        return truth[index][1], truth[index][2]
    if index == 0 or index == len(truth):
        return None
    t0, x0, y0 = truth[index - 1]
    t1, x1, y1 = truth[index]
    if t1 - t0 > 0.12:
        return None
    fraction = (stamp - t0) / (t1 - t0)
    return x0 + fraction * (x1 - x0), y0 + fraction * (y1 - y0)


def score(truth: list[Point], series: dict[str, list[Point]]) -> dict[str, dict[str, float | int]]:
    """Interpolate all streams at the same world timestamps and score paired errors."""
    truth = sorted(truth)
    ordered = {name: sorted(points) for name, points in series.items()}
    errors: dict[str, list[float]] = {name: [] for name in ordered}
    for stamp, x, y in truth:
        aligned = {name: align(points, stamp) for name, points in ordered.items()}
        if any(point is None for point in aligned.values()):
            continue
        for name, point in aligned.items():
            assert point is not None
            errors[name].append(hypot(point[0] - x, point[1] - y))
    return {
        name: {
            "samples": len(values),
            "rmse_m": sqrt(fmean(value**2 for value in values)),
            "max_m": max(values),
        }
        for name, values in errors.items()
        if values
    }
