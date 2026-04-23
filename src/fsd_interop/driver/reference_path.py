"""Arc-length parameterized reference path built from a route waypoint list.

A `ReferencePath` is a polyline resampled at a fixed spatial step. Each
sample carries (x, y, heading, curvature, s). The path exposes:

- `total_length_m`
- `project(x, y)` -> (s, lateral_offset_m, index)
- `sample_at_s(s)` -> ReferencePoint (linear interpolation)
- `slice_ahead(start_s, horizon_m)` -> list[ReferencePoint]

Curvature is estimated by finite differences on successive headings.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, List, Sequence, Tuple


@dataclass(frozen=True)
class ReferencePoint:
    x_m: float
    y_m: float
    heading_rad: float
    kappa_1pm: float
    s_m: float


def _wrap_angle(value: float) -> float:
    wrapped = (float(value) + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        wrapped += 2.0 * math.pi
    return wrapped


def _interp_angle(a: float, b: float, t: float) -> float:
    delta = _wrap_angle(b - a)
    return _wrap_angle(a + delta * t)


class ReferencePath:
    """Resampled reference polyline with headings and curvature.

    Construct via `from_xy_points` or `from_route` — the constructor itself
    accepts precomputed samples so tests can inject known geometry.
    """

    def __init__(self, points: Sequence[ReferencePoint]):
        if len(points) < 2:
            raise ValueError("ReferencePath needs at least two points.")
        self._points: List[ReferencePoint] = list(points)

    @classmethod
    def from_xy_points(
        cls,
        xy: Sequence[Tuple[float, float]],
        *,
        resolution_m: float = 1.0,
    ) -> "ReferencePath":
        if len(xy) < 2:
            raise ValueError("Need at least two xy points to build a reference path.")
        dense = _densify_polyline(xy, resolution_m=resolution_m)
        return cls(_compute_reference_points(dense))

    @classmethod
    def from_route(
        cls,
        route_waypoints: Iterable,
        *,
        resolution_m: float = 1.0,
    ) -> "ReferencePath":
        xy: List[Tuple[float, float]] = []
        for wp in route_waypoints:
            pos = wp.pose.position_m
            xy.append((float(pos.x), float(pos.y)))
        return cls.from_xy_points(xy, resolution_m=resolution_m)

    @property
    def points(self) -> List[ReferencePoint]:
        return list(self._points)

    @property
    def total_length_m(self) -> float:
        return self._points[-1].s_m

    def project(self, x: float, y: float) -> Tuple[float, float, int]:
        """Return `(s_m, signed_lateral_offset_m, nearest_index)`.

        Positive lateral offset is to the left of the reference (standard
        automotive Frenet convention with ENU heading).
        """
        best_index = 0
        best_dist_sq = float("inf")
        for idx, pt in enumerate(self._points):
            dx = x - pt.x_m
            dy = y - pt.y_m
            d2 = dx * dx + dy * dy
            if d2 < best_dist_sq:
                best_dist_sq = d2
                best_index = idx

        pt = self._points[best_index]
        dx = x - pt.x_m
        dy = y - pt.y_m
        cos_h = math.cos(pt.heading_rad)
        sin_h = math.sin(pt.heading_rad)
        tangential = cos_h * dx + sin_h * dy
        lateral = -sin_h * dx + cos_h * dy
        s = pt.s_m + tangential
        s = max(0.0, min(self.total_length_m, s))
        return s, lateral, best_index

    def sample_at_s(self, s: float) -> ReferencePoint:
        if s <= 0.0:
            return self._points[0]
        if s >= self.total_length_m:
            return self._points[-1]
        lo, hi = 0, len(self._points) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if self._points[mid].s_m <= s:
                lo = mid
            else:
                hi = mid
        p0 = self._points[lo]
        p1 = self._points[hi]
        span = max(1e-9, p1.s_m - p0.s_m)
        t = (s - p0.s_m) / span
        return ReferencePoint(
            x_m=p0.x_m + (p1.x_m - p0.x_m) * t,
            y_m=p0.y_m + (p1.y_m - p0.y_m) * t,
            heading_rad=_interp_angle(p0.heading_rad, p1.heading_rad, t),
            kappa_1pm=p0.kappa_1pm + (p1.kappa_1pm - p0.kappa_1pm) * t,
            s_m=s,
        )

    def slice_ahead(self, start_s: float, horizon_m: float, *, step_m: float = 1.0) -> List[ReferencePoint]:
        if horizon_m <= 0.0 or step_m <= 0.0:
            return []
        end_s = min(self.total_length_m, start_s + horizon_m)
        n = max(1, int(math.ceil((end_s - start_s) / step_m)))
        samples: List[ReferencePoint] = []
        for i in range(n + 1):
            s = min(end_s, start_s + i * step_m)
            samples.append(self.sample_at_s(s))
            if s >= end_s:
                break
        return samples


def _densify_polyline(
    xy: Sequence[Tuple[float, float]],
    *,
    resolution_m: float,
) -> List[Tuple[float, float]]:
    if resolution_m <= 0.0:
        raise ValueError("resolution_m must be positive.")
    dense: List[Tuple[float, float]] = [tuple(xy[0])]
    for i in range(1, len(xy)):
        x0, y0 = xy[i - 1]
        x1, y1 = xy[i]
        segment_len = math.hypot(x1 - x0, y1 - y0)
        if segment_len < 1e-6:
            continue
        steps = max(1, int(math.ceil(segment_len / resolution_m)))
        for k in range(1, steps + 1):
            t = k / steps
            dense.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
    return dense


def _compute_reference_points(xy: Sequence[Tuple[float, float]]) -> List[ReferencePoint]:
    n = len(xy)
    headings: List[float] = []
    cumulative_s: List[float] = [0.0]
    for i in range(n):
        if i < n - 1:
            dx = xy[i + 1][0] - xy[i][0]
            dy = xy[i + 1][1] - xy[i][1]
        else:
            dx = xy[i][0] - xy[i - 1][0]
            dy = xy[i][1] - xy[i - 1][1]
        headings.append(math.atan2(dy, dx))
        if i > 0:
            step = math.hypot(xy[i][0] - xy[i - 1][0], xy[i][1] - xy[i - 1][1])
            cumulative_s.append(cumulative_s[-1] + step)

    points: List[ReferencePoint] = []
    for i in range(n):
        if 0 < i < n - 1:
            ds = max(1e-6, cumulative_s[i + 1] - cumulative_s[i - 1])
            dtheta = _wrap_angle(headings[i + 1] - headings[i - 1])
            kappa = dtheta / ds
        else:
            kappa = 0.0
        points.append(
            ReferencePoint(
                x_m=float(xy[i][0]),
                y_m=float(xy[i][1]),
                heading_rad=float(headings[i]),
                kappa_1pm=float(kappa),
                s_m=float(cumulative_s[i]),
            )
        )
    return points
