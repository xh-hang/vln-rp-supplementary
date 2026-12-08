"""Evaluation-only metrics for navigation runs."""

from __future__ import annotations

import math

from .models import Pose2D


def final_distance(pose: Pose2D, goal_xyz: tuple[float, float, float]) -> float:
    return math.hypot(pose.x - goal_xyz[0], pose.y - goal_xyz[1])


def path_length(odom: list[Pose2D]) -> float:
    return sum(
        math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(odom, odom[1:])
    )


def max_speed(odom: list[tuple[float, Pose2D]]) -> float:
    best = 0.0
    for (t0, a), (t1, b) in zip(odom, odom[1:]):
        dt = t1 - t0
        if dt <= 1e-9:
            continue
        best = max(best, math.hypot(b.x - a.x, b.y - a.y) / dt)
    return best


def success_flags(final_dist: float, stopped: bool) -> dict:
    return {
        "r2r_success": bool(stopped and final_dist <= 3.0),
        "strict_success": bool(stopped and final_dist <= 1.5),
    }
