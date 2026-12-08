"""Local candidate waypoints for the LLM, mirroring the HSGM action space.

HSGM gives the VLM waypoints sampled in the current view at 0.3-1.5 m and
turn actions L/R/B. We sample the same way on the offline free mask: a polar
ring in front of the robot, line-of-sight checked, deduplicated.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .geometry import GridSpec
from .models import Pose2D


@dataclass(frozen=True)
class Waypoint:
    id: int          # 1-based, the number shown to the LLM
    x: float
    y: float
    bearing_deg: float  # relative to the robot, positive = right
    dist_m: float


def _free_at(free: np.ndarray, spec: GridSpec, x: float, y: float) -> bool:
    i, j = spec.world_to_cell(x, y)
    return spec.in_bounds(i, j) and bool(free[j, i])


def line_clear(
    free: np.ndarray,
    spec: GridSpec,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    step_m: float = 0.05,
    clearance: np.ndarray | None = None,
    min_clearance: float = 0.0,
    start_ignore_m: float = 0.35,
) -> bool:
    """True when the segment lies on free cells with enough clearance.

    The first ``start_ignore_m`` metres only check the floor mask, so a robot
    standing in the 0.4 m buffer can still leave; beyond that the segment must
    keep ``min_clearance`` metres from real obstacles.
    """
    dist = math.hypot(x1 - x0, y1 - y0)
    n = max(1, int(dist / step_m))
    for k in range(1, n + 1):
        t = k / n
        x = x0 + (x1 - x0) * t
        y = y0 + (y1 - y0) * t
        if not _free_at(free, spec, x, y):
            return False
        if clearance is not None and dist * t > start_ignore_m:
            i, j = spec.world_to_cell(x, y)
            if spec.in_bounds(i, j) and clearance[j, i] < min_clearance:
                return False
    return True


def sample_local_waypoints(
    free: np.ndarray,
    spec: GridSpec,
    pose: Pose2D,
    min_distance: float = 0.3,
    max_distance: float = 1.5,
    max_angle_deg: float = 75.0,
    radial_steps: tuple[float, ...] = (0.6, 1.0, 1.4, 1.8),
    angle_step_deg: float = 15.0,
    min_sep_m: float = 0.7,
    full_circle_fallback: bool = True,
    line_free: np.ndarray | None = None,
    clearance: np.ndarray | None = None,
    min_clearance: float = 0.0,
) -> list[Waypoint]:
    """Waypoints in the forward view, merged to about one per ``min_sep_m``."""
    los = free if line_free is None else line_free
    radii = [r for r in radial_steps if min_distance <= r <= max_distance]
    if not radii:
        radii = [min(max_distance, max(min_distance, 1.0))]

    def collect(
        radii_: list[float], angle_max_deg: float
    ) -> list[tuple[float, float, float, float]]:
        out = []
        step = int(angle_step_deg)
        for r in radii_:
            for ang in range(-int(angle_max_deg), int(angle_max_deg) + 1, step):
                b = pose.yaw + math.radians(ang)
                x = pose.x + r * math.cos(b)
                y = pose.y + r * math.sin(b)
                if not _free_at(free, spec, x, y):
                    continue
                if not line_clear(
                    los, spec, pose.x, pose.y, x, y,
                    clearance=clearance, min_clearance=min_clearance,
                ):
                    continue
                out.append((x, y, float(ang), r))
        return out

    cands = collect(radii, max_angle_deg)
    if not cands and full_circle_fallback:
        cands = collect([min(1.0, max(radii))] if radii else [1.0], 180.0)

    kept: list[tuple[float, float, float, float]] = []
    for x, y, ang, r in sorted(cands, key=lambda c: (c[2], c[3])):
        if all(
            math.hypot(x - kx, y - ky) >= min_sep_m
            for kx, ky, _, _ in kept
        ):
            kept.append((x, y, ang, r))

    cos_y = math.cos(pose.yaw)
    sin_y = math.sin(pose.yaw)
    out: list[Waypoint] = []
    for idx, (x, y, _ang, r) in enumerate(kept, start=1):
        dx, dy = x - pose.x, y - pose.y
        rel_f = dx * cos_y + dy * sin_y
        rel_r = dx * sin_y - dy * cos_y
        out.append(
            Waypoint(
                id=idx,
                x=round(x, 3),
                y=round(y, 3),
                bearing_deg=round(math.degrees(math.atan2(rel_r, rel_f)), 1),
                dist_m=round(r, 2),
            )
        )
    return out
