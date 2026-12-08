"""Online accumulated navigation graph, mirroring HSGM's 4.3.1 graph.

Nodes and edges are added only from the area the robot has observed (a
``explored_radius`` around the robot's trail), so the LLM never sees far,
unexplored nodes. Candidates are accumulated nodes in the current forward
view, not the offline whole-house graph.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .geometry import GridSpec
from .models import Pose2D
from .waypoints import line_clear


@dataclass
class AccNode:
    id: int
    x: float
    y: float
    visited: bool = False


@dataclass
class AccumGraph:
    min_sep_m: float = 0.6
    link_dist_m: float = 1.8
    node_clearance_m: float = 0.40
    max_nodes: int = 600
    nodes: list[AccNode] = field(default_factory=list)
    edges: list[tuple[int, int]] = field(default_factory=list)
    _next_id: int = 1

    def _nearest(self, x: float, y: float) -> AccNode | None:
        if not self.nodes:
            return None
        return min(self.nodes, key=lambda n: (n.x - x) ** 2 + (n.y - y) ** 2)

    def _add(self, x: float, y: float) -> AccNode | None:
        near = self._nearest(x, y)
        if near is not None and math.hypot(near.x - x, near.y - y) < self.min_sep_m:
            return None
        if len(self.nodes) >= self.max_nodes:
            return None
        node = AccNode(self._next_id, float(x), float(y))
        self._next_id += 1
        self.nodes.append(node)
        return node

    def _link(self, node: AccNode, floor, spec) -> None:
        for other in self.nodes:
            if other.id == node.id:
                continue
            d = math.hypot(other.x - node.x, other.y - node.y)
            if d > self.link_dist_m:
                continue
            if not line_clear(floor, spec, node.x, node.y, other.x, other.y):
                continue
            edge = (min(node.id, other.id), max(node.id, other.id))
            if edge not in self.edges:
                self.edges.append(edge)

    def update(
        self,
        pose: Pose2D,
        free: np.ndarray,
        floor: np.ndarray,
        clearance: np.ndarray,
        spec: GridSpec,
        explored_radius: float = 3.5,
    ) -> None:
        """Add nodes from the currently observed area around the robot."""
        added = []
        start = self._add(pose.x, pose.y)
        if start is not None:
            added.append(start)
        step = self.min_sep_m
        n = int(explored_radius / step)
        for di in range(-n, n + 1):
            for dj in range(-n, n + 1):
                x = pose.x + di * step
                y = pose.y + dj * step
                if math.hypot(x - pose.x, y - pose.y) > explored_radius:
                    continue
                i, j = spec.world_to_cell(x, y)
                if not spec.in_bounds(i, j):
                    continue
                if not bool(floor[j, i]) or clearance[j, i] < self.node_clearance_m:
                    continue
                if not line_clear(floor, spec, pose.x, pose.y, x, y):
                    continue
                node = self._add(x, y)
                if node is not None:
                    added.append(node)
        for node in added:
            self._link(node, floor, spec)

    def candidates(
        self,
        pose: Pose2D,
        max_dist: float = 2.0,
        max_angle_deg: float = 75.0,
        max_n: int = 10,
    ) -> list[dict]:
        rows = []
        cos_y, sin_y = math.cos(pose.yaw), math.sin(pose.yaw)
        for node in self.nodes:
            dx, dy = node.x - pose.x, node.y - pose.y
            dist = math.hypot(dx, dy)
            if dist < 0.25 or dist > max_dist:
                continue
            rel_f = dx * cos_y + dy * sin_y
            rel_r = dx * sin_y - dy * cos_y
            bearing = math.degrees(math.atan2(rel_r, rel_f))
            if abs(bearing) > max_angle_deg:
                continue
            rows.append(
                {
                    "node": node,
                    "bearing_deg": round(bearing, 1),
                    "dist_m": round(dist, 2),
                    "visited": node.visited,
                }
            )
        rows.sort(key=lambda r: (r["visited"], r["dist_m"]))
        return rows[:max_n]

    def mark_visited(self, x: float, y: float, radius: float = 0.6) -> None:
        for node in self.nodes:
            if math.hypot(node.x - x, node.y - y) <= radius:
                node.visited = True
