"""Grid geometry and A* pathfinding for the global node graph."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class GridSpec:
    origin: tuple[float, float]
    res: float
    nx: int
    ny: int

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        """Cell index containing world (x, y); cell centers are origin+(i+.5)*res."""
        eps = 1e-9
        i = int(math.floor((x - self.origin[0]) / self.res + eps))
        j = int(math.floor((y - self.origin[1]) / self.res + eps))
        return i, j

    def cell_to_world(self, i: int, j: int) -> tuple[float, float]:
        """World coordinate of the center of cell (i, j)."""
        return (
            self.origin[0] + (i + 0.5) * self.res,
            self.origin[1] + (j + 0.5) * self.res,
        )

    def in_bounds(self, i: int, j: int) -> bool:
        return 0 <= i < self.nx and 0 <= j < self.ny


def _manhattan(a: tuple[int, int], b: tuple[int, int]) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(
    free: np.ndarray, start: tuple[int, int], goal: tuple[int, int]
) -> list[tuple[int, int]] | None:
    """4-connected A* on a boolean free grid indexed [j, i].

    Returns the cell path including start and goal, or None when start/goal is
    blocked/out of bounds or no path exists.
    """
    ny, nx = free.shape
    for i, j in (start, goal):
        if not (0 <= i < nx and 0 <= j < ny) or not free[j, i]:
            return None
    if start == goal:
        return [start]

    open_heap: list[tuple[int, int, int, int]] = []
    heapq.heappush(open_heap, (_manhattan(start, goal), 0, start[0], start[1]))
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    g_score: dict[tuple[int, int], int] = {start: 0}
    closed: set[tuple[int, int]] = set()

    while open_heap:
        _, g, i, j = heapq.heappop(open_heap)
        node = (i, j)
        if node in closed:
            continue
        closed.add(node)
        if node == goal:
            path = [node]
            while path[-1] != start:
                path.append(came_from[path[-1]])
            path.reverse()
            return path
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ni, nj = i + di, j + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or not free[nj, ni]:
                continue
            nxt = (ni, nj)
            if nxt in closed:
                continue
            ng = g + 1
            if ng < g_score.get(nxt, math.inf):
                g_score[nxt] = ng
                came_from[nxt] = node
                heapq.heappush(
                    open_heap, (ng + _manhattan(nxt, goal), ng, ni, nj)
                )
    return None


def path_length_cells(cells: list[tuple[int, int]], spec: GridSpec) -> float:
    """Euclidean length in metres of a cell path (4-neighbour paths included)."""
    total = 0.0
    for (i0, j0), (i1, j1) in zip(cells, cells[1:]):
        total += math.hypot(i1 - i0, j1 - j0) * spec.res
    return total
