"""Build the global topological node graph from an occupancy grid."""

from __future__ import annotations

import heapq
import json
import math
import os
from collections import deque
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

from .geometry import GridSpec, astar, path_length_cells
from .occupancy import Occupancy

_NEIGHBORS4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
_CROSS = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=bool)


@dataclass
class Node:
    id: int
    xyz: tuple[float, float, float]
    floor: int
    room: int
    clearance: float
    portal: bool
    neighbors: list[int] = field(default_factory=list)


@dataclass
class Edge:
    a: int
    b: int
    length: float
    path: list[tuple[float, float, float]]


def _nearest_free_cell(occ: Occupancy, i: int, j: int) -> tuple[int, int] | None:
    free = occ.free
    ny, nx = free.shape
    if 0 <= i < nx and 0 <= j < ny and free[j, i]:
        return i, j
    q = deque([(i, j)])
    seen = {(i, j)}
    while q:
        ci, cj = q.popleft()
        for di, dj in _NEIGHBORS4:
            ni, nj = ci + di, cj + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or (ni, nj) in seen:
                continue
            if free[nj, ni]:
                return ni, nj
            seen.add((ni, nj))
            q.append((ni, nj))
    return None


def segment_rooms(
    occ: Occupancy, door_erode_m: float = 0.45
) -> tuple[np.ndarray, list[dict], list[tuple[int, int]]]:
    """Erode free space at door width, label rooms, then assign every free cell.

    Portals are free cells that touch a different room label. Clearance is
    recorded on nodes for ranking; it does not exclude a boundary cell (wide
    doorways still separate two rooms).
    """
    free = occ.free
    res = occ.spec.res
    iterations = max(1, int(round(door_erode_m / res)))
    eroded = ndimage.binary_erosion(free, iterations=iterations, border_value=0)
    lab, n = ndimage.label(eroded, structure=_CROSS)
    if n == 0:
        return np.full(free.shape, -1, dtype=int), [], []
    counts = ndimage.sum(eroded, lab, index=range(1, n + 1))
    min_cells = max(1, int(round(1.0 / (res * res))))
    keep = [k + 1 for k, c in enumerate(counts) if c >= min_cells]
    if not keep:
        return np.full(free.shape, -1, dtype=int), [], []
    label_to_room = {old: new for new, old in enumerate(sorted(keep))}

    assign = np.full(free.shape, -1, dtype=int)
    q: deque[tuple[int, int]] = deque()
    for j, i in np.argwhere(np.isin(lab, keep)):
        assign[j, i] = label_to_room[int(lab[j, i])]
        q.append((int(j), int(i)))
    while q:
        j, i = q.popleft()
        for dj, di in _NEIGHBORS4:
            nj, ni = j + dj, i + di
            if (
                0 <= nj < free.shape[0]
                and 0 <= ni < free.shape[1]
                and free[nj, ni]
                and assign[nj, ni] < 0
            ):
                assign[nj, ni] = assign[j, i]
                q.append((nj, ni))

    rooms: list[dict] = []
    for rid in range(len(keep)):
        jj, ii = np.nonzero(assign == rid)
        if len(ii) == 0:
            continue
        xs = occ.spec.origin[0] + (ii + 0.5) * res
        ys = occ.spec.origin[1] + (jj + 0.5) * res
        rooms.append(
            {
                "id": rid,
                "centroid": [float(xs.mean()), float(ys.mean()), occ.floor_z],
                "area": float(len(ii) * res * res),
                "floor": 0,
            }
        )

    portals: list[tuple[int, int]] = []
    ny, nx = free.shape
    for j, i in np.argwhere(free & (assign >= 0)):
        a = assign[j, i]
        for dj, di in _NEIGHBORS4:
            nj, ni = j + dj, i + di
            if (
                0 <= nj < ny
                and 0 <= ni < nx
                and assign[nj, ni] >= 0
                and assign[nj, ni] != a
            ):
                portals.append((int(i), int(j)))
                break
    return assign, rooms, portals


def _cluster_cells(
    cells: list[tuple[int, int]], radius_cells: int = 2
) -> list[list[tuple[int, int]]]:
    """Greedy spatial clustering of portal cells (small list)."""
    clusters: list[list[tuple[int, int]]] = []
    for c in cells:
        for cl in clusters:
            if any(
                abs(c[0] - p[0]) <= radius_cells and abs(c[1] - p[1]) <= radius_cells
                for p in cl
            ):
                cl.append(c)
                break
        else:
            clusters.append([c])
    return clusters


def sample_nodes(
    occ: Occupancy,
    rooms: list[dict],
    portals: list[tuple[int, int]],
    spacing_m: float = 1.35,
) -> list[Node]:
    res = occ.spec.res
    raw: list[tuple[float, float, int, bool]] = []  # x, y, room, portal

    for room in rooms:
        cx, cy, _ = room["centroid"]
        i, j = occ.spec.world_to_cell(cx, cy)
        cell = _nearest_free_cell(occ, i, j)
        if cell is None:
            continue
        x, y = occ.spec.cell_to_world(*cell)
        raw.append((x, y, int(room["id"]), False))

    for cluster in _cluster_cells(portals):
        mi = int(round(sum(p[0] for p in cluster) / len(cluster)))
        mj = int(round(sum(p[1] for p in cluster) / len(cluster)))
        cell = _nearest_free_cell(occ, mi, mj)
        if cell is None:
            continue
        x, y = occ.spec.cell_to_world(*cell)
        raw.append((x, y, -1, True))

    step = max(1, int(round(spacing_m / (2.0 * res))))
    ny, nx = occ.free.shape
    for j in range(0, ny, step):
        for i in range(0, nx, step):
            if not occ.free[j, i]:
                continue
            x, y = occ.spec.cell_to_world(i, j)
            if any(
                math.hypot(x - px, y - py) < spacing_m * 0.95
                for px, py, _, _ in raw
            ):
                continue
            raw.append((x, y, -1, False))

    # Merge duplicates (<0.5 m), preserving order.
    merged: list[tuple[float, float, int, bool]] = []
    for x, y, room, portal in raw:
        if any(
            math.hypot(x - mx, y - my) < 0.5 for mx, my, _, _ in merged
        ):
            continue
        merged.append((x, y, room, portal))

    nodes: list[Node] = []
    for nid, (x, y, room, portal) in enumerate(merged):
        i, j = occ.spec.world_to_cell(x, y)
        nodes.append(
            Node(
                id=nid,
                xyz=(x, y, occ.floor_z),
                floor=0,
                room=room,
                clearance=float(occ.clearance[j, i]),
                portal=portal,
                neighbors=[],
            )
        )
    return nodes


def build_edges(
    occ: Occupancy,
    nodes: list[Node],
    spec: GridSpec,
    knn: int = 8,
    max_detour: float = 1.5,
) -> list[Edge]:
    free = occ.free
    by_id = {n.id: n for n in nodes}
    cells = {
        n.id: spec.world_to_cell(n.xyz[0], n.xyz[1]) for n in nodes
    }
    portals = {n.id for n in nodes if n.portal}
    edges: list[Edge] = []
    seen: set[tuple[int, int]] = set()
    for n in nodes:
        dists = sorted(
            (
                math.hypot(n.xyz[0] - m.xyz[0], n.xyz[1] - m.xyz[1]),
                m.id,
            )
            for m in nodes
            if m.id != n.id
        )
        candidates = {mid for _, mid in dists[:knn]} | (portals - {n.id})
        for mid in candidates:
            key = (min(n.id, mid), max(n.id, mid))
            if key in seen:
                continue
            p = astar(free, cells[n.id], cells[mid])
            if p is None:
                continue
            length = path_length_cells(p, spec)
            straight = math.hypot(
                n.xyz[0] - by_id[mid].xyz[0], n.xyz[1] - by_id[mid].xyz[1]
            )
            if straight <= 1e-9 or length > max_detour * straight:
                continue
            path = [
                (*spec.cell_to_world(i, j), occ.floor_z)
                for i, j in p
            ]
            edges.append(Edge(n.id, mid, float(length), path))
            seen.add(key)

    for e in edges:
        if e.b not in by_id[e.a].neighbors:
            by_id[e.a].neighbors.append(e.b)
        if e.a not in by_id[e.b].neighbors:
            by_id[e.b].neighbors.append(e.a)
    return edges

def write_graph(graph: dict, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        json.dump(graph, f, indent=2)
