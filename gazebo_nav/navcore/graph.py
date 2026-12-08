"""Load the global node graph and build A*-checked candidate rows."""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass

import numpy as np
from PIL import Image

from .geometry import GridSpec, astar, path_length_cells
from .models import Pose2D

_TURN_NAMES = (
    "front",
    "front-right",
    "right",
    "back-right",
    "back",
    "back-left",
    "left",
    "front-left",
)


@dataclass(frozen=True)
class Candidate:
    node_id: int
    rel_forward_m: float
    rel_right_m: float
    dist_m: float
    bearing_deg: float
    turn_class: str
    room: int
    clearance: float
    portal: bool
    visited: bool
    visits: int
    a_star_reachable: bool
    a_star_len_m: float | None


def _parse_map_yaml(path: str) -> tuple[float, tuple[float, float]]:
    with open(path) as f:
        text = f.read()
    m = re.search(r"resolution:\s*([0-9.eE+\-]+)", text)
    if not m:
        raise ValueError(f"no resolution in {path}")
    o = re.search(r"origin:\s*\[([^\]]+)\]", text)
    if not o:
        raise ValueError(f"no origin in {path}")
    origin = tuple(float(v.strip()) for v in o.group(1).split(","))
    if len(origin) < 2:
        raise ValueError(f"bad origin in {path}")
    return float(m.group(1)), (origin[0], origin[1])


def _turn_class(bearing_deg: float) -> str:
    b = (bearing_deg + 180.0) % 360.0 - 180.0
    if abs(b) <= 22.5:
        return "front"
    if 22.5 < b <= 67.5:
        return "front-right"
    if 67.5 < b <= 112.5:
        return "right"
    if 112.5 < b <= 157.5:
        return "back-right"
    if b > 157.5:
        return "back"
    if -157.5 <= b < -112.5:
        return "back-left"
    if -112.5 <= b < -67.5:
        return "left"
    return "front-left"


class GlobalGraph:
    def __init__(
        self,
        graph: dict,
        free: np.ndarray,
        spec: GridSpec,
        floor: np.ndarray | None = None,
        clearance: np.ndarray | None = None,
    ):
        self.graph = graph
        self.nodes = {int(n["id"]): n for n in graph["nodes"]}
        self.free = free
        self.floor = free if floor is None else floor
        self.clearance = (
            np.where(free, 1e6, 0.0).astype(np.float32)
            if clearance is None
            else clearance
        )
        self.spec = spec

    @classmethod
    def load(
        cls, graph_json: str, occupancy_pgm: str, occupancy_yaml: str
    ) -> "GlobalGraph":
        with open(graph_json) as f:
            graph = json.load(f)
        res, origin = _parse_map_yaml(occupancy_yaml)
        g = graph["grid"]
        if abs(float(g["res"]) - res) > 1e-6 or (
            abs(float(g["origin"][0]) - origin[0]) > 1e-6
            or abs(float(g["origin"][1]) - origin[1]) > 1e-6
        ):
            raise ValueError(
                "graph grid and Nav2 map disagree: "
                f"graph origin/res {g['origin']}/{g['res']} vs map {origin}/{res}"
            )
        arr = np.array(Image.open(occupancy_pgm))
        if arr.shape != (int(g["ny"]), int(g["nx"])):
            raise ValueError(
                f"PGM shape {arr.shape} != graph grid {(g['ny'], g['nx'])}"
            )
        # PGM row 0 is the image top (world y max); grid index j counts from
        # world y min, so flip rows to get free[j, i] in world orientation.
        free = np.flipud(arr >= 250)
        # Original PGM: 254 navigable free, 205 non-floor (obstacle),
        # 0 floor inside the 0.4 m clearance buffer.
        floor = np.flipud((arr < 180) | (arr >= 240))
        from scipy import ndimage

        clearance = (
            ndimage.distance_transform_edt(floor).astype(np.float32) * res
        )
        spec = GridSpec(
            (origin[0], origin[1]), res, int(g["nx"]), int(g["ny"])
        )
        return cls(graph, free, spec, floor=floor, clearance=clearance)

    def nearest_node(self, pose: Pose2D, max_dist: float = 1.5) -> int:
        if not self.nodes:
            raise ValueError("graph has no nodes")
        nid, n = min(
            self.nodes.items(),
            key=lambda kv: math.hypot(
                kv[1]["xyz"][0] - pose.x, kv[1]["xyz"][1] - pose.y
            ),
        )
        d = math.hypot(n["xyz"][0] - pose.x, n["xyz"][1] - pose.y)
        if max_dist is not None and d > max_dist:
            raise ValueError(
                f"nearest node {nid} is {d:.2f} m away (> {max_dist} m)"
            )
        return nid

    def node_xyz(self, node_id: int) -> tuple[float, float, float]:
        xyz = self.nodes[int(node_id)]["xyz"]
        return (float(xyz[0]), float(xyz[1]), float(xyz[2]))

    def a_star_length(self, start_node: int, goal_node: int) -> float | None:
        a = self.nodes[int(start_node)]["xyz"]
        b = self.nodes[int(goal_node)]["xyz"]
        cells = astar(
            self.free,
            self.spec.world_to_cell(a[0], a[1]),
            self.spec.world_to_cell(b[0], b[1]),
        )
        if cells is None:
            return None
        return float(path_length_cells(cells, self.spec))

    def candidates(
        self,
        pose: Pose2D,
        current_node: int,
        visits: dict[int, int],
        max_n: int = 15,
    ) -> list[Candidate]:
        current = self.nodes[int(current_node)]
        room = int(current["room"])
        radius_m = 8.0
        ids: set[int] = set(int(v) for v in current.get("neighbors", []))
        for nid, n in self.nodes.items():
            if int(n.get("room", -1)) == room or bool(n.get("portal", False)):
                ids.add(nid)
            if math.hypot(n["xyz"][0] - pose.x, n["xyz"][1] - pose.y) <= radius_m:
                ids.add(nid)
        ids.discard(int(current_node))

        ordered = sorted(
            ids,
            key=lambda nid: (
                0 if self.nodes[nid].get("portal") else 1,
                -float(self.nodes[nid].get("clearance", 0.0)),
                nid,
            ),
        )[:max_n]

        out: list[Candidate] = []
        cos_y, sin_y = math.cos(pose.yaw), math.sin(pose.yaw)
        for nid in ordered:
            n = self.nodes[nid]
            dx = float(n["xyz"][0]) - pose.x
            dy = float(n["xyz"][1]) - pose.y
            rel_f = dx * cos_y + dy * sin_y
            rel_r = dx * sin_y - dy * cos_y
            dist = math.hypot(dx, dy)
            bearing = math.degrees(math.atan2(rel_r, rel_f)) if dist > 1e-9 else 0.0
            visits_n = int(visits.get(nid, 0))
            length = self.a_star_length(int(current_node), nid)
            out.append(
                Candidate(
                    node_id=nid,
                    rel_forward_m=rel_f,
                    rel_right_m=rel_r,
                    dist_m=dist,
                    bearing_deg=bearing,
                    turn_class=_turn_class(bearing),
                    room=int(n.get("room", -1)),
                    clearance=float(n.get("clearance", 0.0)),
                    portal=bool(n.get("portal", False)),
                    visited=visits_n > 0,
                    visits=visits_n,
                    a_star_reachable=length is not None,
                    a_star_len_m=length,
                )
            )
        return out
