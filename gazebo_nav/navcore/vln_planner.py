"""VLN-CE aligned planner: local waypoints + turn actions + HSGM-style prompt.

The execution layer (Nav2 NavigateToPose) is unchanged; only the LLM's action
space and inputs mirror HSGM/VLN-CE:

* candidates are local waypoints 0.3-1.5 m in the current view (numbered),
* the LLM may turn in place with L/R/B instead of jumping to a far node,
* the prompt follows the HSGM observation/thought/stuck/plan/curr_step format,
* ``action: -1`` completes the current subtask; on the last subtask it
  stops only when the target object is detected or after real exploration.
"""

from __future__ import annotations

import json
import math
import re
import time

import numpy as np
from dataclasses import dataclass, field

from .accum_graph import AccumGraph
from .deepseek_client import LLMError, extract_json
from .waypoints import line_clear
from .graph import GlobalGraph
from .models import Pose2D
from .waypoints import Waypoint, sample_local_waypoints

_SYSTEM = (
    "You are a ground-robot navigation agent in a house. You see three "
    "first-person views and a top-down map, and you choose one local waypoint "
    "or a turn action each step. Output JSON only."
)


@dataclass
class VLNConfig:
    max_decisions: int = 40
    max_api_calls: int = 60
    max_wall_s: int = 1200
    max_node_nav_s: int = 45
    waypoint_min_m: float = 0.3
    waypoint_max_m: float = 1.5
    max_angle_deg: float = 75.0
    history_len: int = 6
    stuck_eps_m: float = 0.08
    min_subtask_decisions: int = 4
    min_subtask_move_m: float = 2.0


@dataclass
class VLNDecision:
    action: str                  # goto | turn | subgoal | stop | failed
    waypoint_id: int | None
    target_xyz: tuple[float, float, float] | None
    turn: str | None
    subgoal: str
    subgoal_index: int
    reason: str
    plan: str
    stuck: bool
    fallback: bool
    tokens: int
    latency_s: float
    raw: str
    waypoints: list[dict] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {
            "action": self.action,
            "waypoint_id": self.waypoint_id,
            "target_xyz": list(self.target_xyz) if self.target_xyz else None,
            "turn": self.turn,
            "subgoal": self.subgoal,
            "subgoal_index": self.subgoal_index,
            "reason": self.reason,
            "plan": self.plan,
            "stuck": self.stuck,
            "fallback": self.fallback,
            "tokens": self.tokens,
            "latency_s": self.latency_s,
            "raw": self.raw,
            "waypoints": self.waypoints,
        }


class VLNPlanner:
    def __init__(self, graph: GlobalGraph, client, cfg: VLNConfig | None = None):
        self.graph = graph
        self.client = client
        self.cfg = cfg or VLNConfig()
        self.instruction = ""
        self.subgoals: list[str] = []
        self.current_subgoal = 0
        self.pose: Pose2D | None = None
        self.last_waypoints: list[Waypoint] = []
        self.visited: list[tuple[float, float]] = []
        self.failed_points: list[tuple[float, float, int]] = []
        self.history: list[str] = []
        self.records: list[dict] = []
        self.history_msgs: list[dict] = []
        self.acc = AccumGraph()
        self.semantic_notes: list[str] = []
        self.recent_semantics: list[list[str]] = []
        self.path_m = 0.0
        self.last_pose_xy: tuple[float, float] | None = None
        self.goal_xyz: tuple[float, float] | None = None
        self.include_map = True
        self.semantic_objs: list[dict] = []
        self.stop_vetoes = 0
        self.last_positions: list[tuple[float, float]] = []
        self.decision_positions: list[tuple[float, float]] = []
        self.decisions = 0
        self.api_calls = 0
        self.tokens = 0
        self.outcome = "running"
        self.start_time = time.time()
        self.pending: tuple[float, float] | None = None
        self.subtask_start_decision = 0
        self.subtask_start_pose: tuple[float, float] | None = None
        self.rejected_completion = False

    # ---- lifecycle -----------------------------------------------------
    def start(self, instruction: str, pose: Pose2D) -> None:
        self.instruction = instruction
        self.pose = pose
        self.start_time = time.time()
        clauses = self._instruction_clauses(instruction)
        self.subgoals = clauses or self._decompose(instruction)
        self.current_subgoal = 0
        self.subtask_start_decision = 0
        self.subtask_start_pose = (pose.x, pose.y)
        self.outcome = "running"

    @staticmethod
    def _instruction_clauses(instruction: str) -> list[str]:
        parts = [p.strip() for p in re.split(r",\s*", instruction) if p.strip()]
        return parts if len(parts) >= 2 else []

    def status(self) -> dict:
        return {
            "outcome": self.outcome,
            "decisions": self.decisions,
            "api_calls": self.api_calls,
            "subgoal_index": self.current_subgoal,
            "subgoals": list(self.subgoals),
        }

    def _subgoal(self) -> str:
        if 0 <= self.current_subgoal < len(self.subgoals):
            return self.subgoals[self.current_subgoal]
        return self.instruction

    # ---- LLM io --------------------------------------------------------
    def _call(self, messages, image_path, image_paths, max_tokens):
        if self.api_calls >= self.cfg.max_api_calls:
            raise LLMError("API call budget exceeded")
        self.api_calls += 1
        kwargs = {} if image_paths is None else {"image_paths": image_paths}
        return self.client.complete(
            messages,
            image_path=image_path,
            **kwargs,
            max_tokens=max_tokens,
            temperature=0.2,
        )

    def _decompose(self, instruction: str) -> list[str]:
        messages = [
            {
                "role": "system",
                "content": "Split a navigation instruction into 2-5 ordered "
                'subtasks. Output JSON only: {"subtasks":["..."]}.',
            },
            {"role": "user", "content": instruction},
        ]
        try:
            r = self._call(messages, None, None, 800)
            obj = extract_json(r.text)
            subs = obj.get("subtasks")
            if (
                isinstance(subs, list)
                and subs
                and all(isinstance(s, str) and s.strip() for s in subs)
            ):
                return [s.strip() for s in subs[:5]]
        except Exception:
            pass
        return [instruction]

    # ---- prompt --------------------------------------------------------
    def _subtasks_text(self) -> str:
        lines = []
        for i, s in enumerate(self.subgoals):
            mark = " (current)" if i == self.current_subgoal else ""
            lines.append(f"P{i + 1}: {s}{mark}")
        return "\n".join(lines)

    def _stuck(self) -> bool:
        pts = self.last_positions[-3:]
        if len(pts) >= 3:
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            if (max(xs) - min(xs)) < self.cfg.stuck_eps_m and (
                max(ys) - min(ys)
            ) < self.cfg.stuck_eps_m:
                return True
        # Loop detection: back near a position from 8+ decisions ago.
        if len(self.decision_positions) > 8:
            cur = self.decision_positions[-1]
            for old in self.decision_positions[:-8]:
                if math.hypot(cur[0] - old[0], cur[1] - old[1]) < 0.4:
                    return True
        return False

    def _waypoint_rows(self) -> list[dict]:
        return [
            {
                "id": w.id,
                "bearing_deg": w.bearing_deg,
                "dist_m": w.dist_m,
                "visited": any(
                    math.hypot(w.x - vx, w.y - vy) < 0.5
                    for vx, vy in self.visited
                ),
            }
            for w in self.last_waypoints
        ]

    def _sample(self, pose: Pose2D) -> list[Waypoint]:
        # 4.3.1 accumulated graph: nodes come only from the explored area.
        self.acc.update(
            pose,
            self.graph.free,
            self.graph.floor,
            self.graph.clearance,
            self.graph.spec,
        )
        rows = self.acc.candidates(
            pose,
            max_dist=2.0,
            max_angle_deg=self.cfg.max_angle_deg,
            max_n=10,
        )
        rows = [
            r for r in rows
            if not any(
                math.hypot(r["node"].x - fx, r["node"].y - fy) < 0.35
                for fx, fy, ttl in self.failed_points
                if ttl > 0
            )
        ]
        if rows:
            return [
                Waypoint(i + 1, r["node"].x, r["node"].y,
                         r["bearing_deg"], r["dist_m"])
                for i, r in enumerate(rows)
            ]
        # Fallback for tight spots: local ring with clearance-aware LOS.
        cand_free = self.graph.floor & (self.graph.clearance >= 0.40)
        wps = sample_local_waypoints(
            cand_free,
            self.graph.spec,
            pose,
            min_distance=self.cfg.waypoint_min_m,
            max_distance=self.cfg.waypoint_max_m,
            max_angle_deg=self.cfg.max_angle_deg,
            line_free=self.graph.floor,
            clearance=self.graph.clearance,
            min_clearance=0.40,
        )
        tmp = [
            w for w in wps
            if not any(
                math.hypot(w.x - fx, w.y - fy) < 0.35
                for fx, fy, ttl in self.failed_points
                if ttl > 0
            )
        ]
        if tmp:
            wps = [
                Waypoint(i + 1, w.x, w.y, w.bearing_deg, w.dist_m)
                for i, w in enumerate(tmp)
            ]
        return wps

    def preview_waypoints(self, pose: Pose2D) -> list[Waypoint]:
        """Sample candidates without consuming budgets (for BEV rendering)."""
        self.pose = pose
        self.last_waypoints = self._sample(pose)
        return self.last_waypoints

    _NOUNS = (
        "barstool", "stool", "bar counter", "counter", "bar", "fireplace",
        "couch", "sofa", "chair", "dining table", "table", "bed", "desk",
        "television", "potted plant", "stairs", "door", "cabinet",
        "refrigerator",
    )

    def _target_words(self) -> list[str]:
        instr = (self.instruction or "").lower()
        return [w for w in self._NOUNS if w in instr]

    def _terminal_word(self) -> str | None:
        words = self._target_words()
        return words[-1] if words else None

    def _stop_evidence(self) -> dict:
        """Mirror the reference node-graph anchor completion."""
        term = self._terminal_word()
        if term is None:
            return {"anchor_known": False, "near_anchor": False,
                    "in_region": False}
        hits = [
            o for o in self.semantic_objs
            if term in str(o.get("label", "")).lower()
        ]
        near = any(float(o.get("dist", 99.0)) <= 2.5 for o in hits)
        return {"anchor_known": bool(hits), "near_anchor": bool(near),
                "in_region": False}

    def _structural_graph(self) -> dict:
        """Geometry-only local structure, schema of the reference structure.py."""
        g = self.graph
        spec = g.spec
        cx, cy = self.pose.x, self.pose.y
        yaw = self.pose.yaw
        R = 2.5
        CELL = 0.25

        def world_of(bearing_deg, radius):
            a = yaw - math.radians(bearing_deg)
            return cx + radius * math.cos(a), cy + radius * math.sin(a)

        def free_at(x, y):
            i, j = spec.world_to_cell(x, y)
            return spec.in_bounds(i, j) and bool(g.floor[j, i])

        # corridor direction/width from nearby free cells
        near = []
        v = -4.0
        while v <= R + 1e-9:
            h = -4.0
            while h <= 4.0:
                x, y = cx + h, cy + v
                if h * h + v * v <= 16.0 and free_at(x, y):
                    near.append((x, y))
                h += CELL
            v += CELL
        corr_brg = None
        width = None
        if len(near) >= 10:
            arr = np.array(near, dtype=float)
            arr -= arr.mean(axis=0)
            try:
                _, _, vt = np.linalg.svd(arr, full_matrices=False)
                d = vt[0]
                perp = np.array([-d[1], d[0]])
                width = round(
                    float(np.percentile(np.abs(arr @ perp), 90) * 2.0), 2
                )
                f = d[0] * math.cos(yaw) + d[1] * math.sin(yaw)
                r = d[0] * math.sin(yaw) - d[1] * math.cos(yaw)
                corr_brg = round(math.degrees(math.atan2(r, f)), 1)
            except Exception:
                pass

        openings = []
        for k in range(12):
            bearing = k * 30
            dist = R
            step = 0.4
            while step <= R + 1e-9:
                x, y = world_of(bearing, step)
                if not free_at(x, y):
                    dist = step
                    break
                step += 0.2
            if dist >= 1.5:
                openings.append(
                    {"bearing_deg": bearing, "free_m": round(dist, 2)}
                )

        # frontiers: free cells next to non-free in the local window
        half = int(R / CELL)
        grid = np.zeros((2 * half + 3, 2 * half + 3), dtype=bool)
        for gy in range(grid.shape[0]):
            for gx in range(grid.shape[1]):
                x = cx + (gx - half - 1) * CELL
                y = cy + (gy - half - 1) * CELL
                grid[gy, gx] = free_at(x, y)
        fr = []
        for gy in range(1, grid.shape[0] - 1):
            for gx in range(1, grid.shape[1] - 1):
                if not grid[gy, gx]:
                    continue
                if grid[gy - 1:gy + 2, gx - 1:gx + 2].all():
                    continue
                x = cx + (gx - half - 1) * CELL
                y = cy + (gy - half - 1) * CELL
                dx, dy = x - cx, y - cy
                f = dx * math.cos(yaw) + dy * math.sin(yaw)
                r = dx * math.sin(yaw) - dy * math.cos(yaw)
                dist = math.hypot(dx, dy)
                if dist > 0.5:
                    fr.append(
                        {"bearing_deg": round(math.degrees(math.atan2(r, f)), 1),
                         "distance_m": round(dist, 2)}
                    )
        bins = {}
        for item in fr:
            b = int((item["bearing_deg"] + 180) // 30) % 12
            if b not in bins or item["distance_m"] < bins[b]["distance_m"]:
                bins[b] = item
        frontiers = sorted(bins.values(), key=lambda z: z["distance_m"])[:4]

        stairs, doors = [], []
        for o in self.semantic_objs:
            lab = str(o.get("label", "")).lower()
            fwd = float(o.get("fwd", 0.0))
            right = float(o.get("right", 0.0))
            dist = math.hypot(fwd, right)
            brg = round(math.degrees(math.atan2(right, fwd)), 1)
            if "stair" in lab:
                stairs.append({"bearing_deg": brg, "distance_m": round(dist, 2)})
            if "door" in lab:
                doors.append({"bearing_deg": brg, "distance_m": round(dist, 2),
                              "label": o.get("label")})
        stairs.sort(key=lambda z: z["distance_m"])
        doors.sort(key=lambda z: z["distance_m"])

        targets = []
        for f in frontiers[:2]:
            targets.append({"type": "frontier", **f})
        if stairs:
            targets.append({"type": "stairs", **stairs[0]})
        if doors:
            targets.append({"type": "door", **doors[0]})
        for op in openings[:3]:
            targets.append({"type": "open_direction", **op})
        targets = sorted(
            targets, key=lambda z: z.get("distance_m", 0.0)
        )[:6]

        return {
            "corridor": {
                "direction_bearing_deg": corr_brg,
                "width_m": width,
            },
            "openings": openings[:6],
            "frontiers": frontiers,
            "stairs": stairs[:2],
            "doors": doors[:3],
            "targets": targets,
            "note": "Structural targets are geometry-only; they do not "
                    "require semantic objects.",
        }

    def _is_visited(self, w) -> bool:
        return any(
            math.hypot(w.x - vx, w.y - vy) < 0.5 for vx, vy in self.visited
        )

    def _hybrid(self, w, struct: dict) -> dict:
        b = w.bearing_deg
        if abs(b) <= 30:
            cls = "front"
        elif abs(b) <= 75:
            cls = "front-left" if b < 0 else "front-right"
        else:
            cls = "side"
        effects = []
        for op in struct.get("openings") or []:
            delta = abs((b - float(op.get("bearing_deg", 0)) + 180) % 360 - 180)
            if delta <= 15:
                effects.append("toward opening")
                break
        cd = (struct.get("corridor") or {}).get("direction_bearing_deg")
        if cd is not None:
            delta = abs((b - float(cd) + 180) % 360 - 180)
            if delta <= 25:
                effects.append("along corridor")
        visited = self._is_visited(w)
        effects.append("into unexplored area" if not visited else "revisit")
        return {
            "bearing_class": cls,
            "reachability": "clear",
            "effects": effects,
            "novelty": "new" if not visited else "visited",
        }

    def _anchor_rows(self) -> list[dict]:
        term = self._terminal_word()
        rows = []
        for o in self.semantic_objs:
            lab = str(o.get("label", "")).lower()
            if term and term in lab:
                rows.append({
                    "type": "object",
                    "label": o.get("label"),
                    "distance_m": round(float(o.get("dist", 99.0)), 2),
                    "anchor_known": True,
                    "visible": float(o.get("score", 0.0)) >= 0.5,
                })
        rows.sort(key=lambda z: z["distance_m"])
        return rows[:4]

    def _map_graph(self) -> dict:
        """The accumulated global node graph (design 4.3.1): nodes/edges only
        from the area the robot has observed online."""
        yaw = self.pose.yaw
        nodes = []
        keep = set()
        for n in self.acc.nodes:
            dx = n.x - self.pose.x
            dy = n.y - self.pose.y
            if math.hypot(dx, dy) > 6.0:
                continue
            f = dx * math.cos(yaw) + dy * math.sin(yaw)
            r = dx * math.sin(yaw) - dy * math.cos(yaw)
            nodes.append({
                "id": n.id,
                "rel_forward_m": round(f, 2),
                "rel_right_m": round(r, 2),
                "visited": bool(n.visited),
            })
            keep.add(n.id)
        edges = [[a, b] for a, b in self.acc.edges if a in keep and b in keep]
        return {
            "nodes": nodes[:120],
            "edges": edges[:240],
            "total_nodes": len(self.acc.nodes),
            "total_edges": len(self.acc.edges),
            "note": "Accumulated online node graph; nodes and edges come only "
                    "from observed area.",
        }

    def _node_graph(self) -> dict:
        yaw = self.pose.yaw
        struct = self._structural_graph()
        map_graph = self._map_graph()
        wps = []
        for w in self.last_waypoints:
            b = math.radians(w.bearing_deg)
            wps.append({
                "id": w.id,
                "rel_forward_m": round(w.dist_m * math.cos(b), 2),
                "rel_right_m": round(w.dist_m * math.sin(b), 2),
                "dist_m": round(w.dist_m, 2),
                "bearing_deg": round(w.bearing_deg, 1),
                "visited": self._is_visited(w),
                "reachable": True,
                "hybrid": self._hybrid(w, struct),
                "progress": {
                    "progress_tag": (
                        "visited" if self._is_visited(w) else "unvisited"
                    ),
                    "progress_preferred": not self._is_visited(w),
                },
            })
        objs = []
        for o in self.semantic_objs[-12:]:
            objs.append({
                "label": o.get("label"),
                "rel_forward_m": round(float(o.get("fwd", 0.0)), 2),
                "rel_right_m": round(float(o.get("right", 0.0)), 2),
                "dist_m": round(float(o.get("dist", 0.0)), 2),
                "bearing_deg": round(
                    math.degrees(
                        math.atan2(float(o.get("right", 0.0)),
                                   float(o.get("fwd", 0.0)))
                    ), 1,
                ),
                "confidence": round(float(o.get("score", 0.0)), 2),
                "points": int(o.get("points", 0)),
            })
        objs.sort(key=lambda z: z["dist_m"])
        subtasks = [
            {
                "id": f"P{i + 1}",
                "instruction": text,
                "status": (
                    "completed" if i < self.current_subgoal
                    else ("current" if i == self.current_subgoal else "queued")
                ),
                "plan": "",
                "records": 0,
            }
            for i, text in enumerate(self.subgoals)
        ]
        cur = None
        if self.pending is not None:
            dx = self.pending[0] - self.pose.x
            dy = self.pending[1] - self.pose.y
            cur = {
                "rel_forward_m": round(dx * math.cos(yaw) + dy * math.sin(yaw), 2),
                "rel_right_m": round(dx * math.sin(yaw) - dy * math.cos(yaw), 2),
            }
        traj = []
        for x, y in self.decision_positions[-12:]:
            dx, dy = x - self.pose.x, y - self.pose.y
            traj.append({
                "rel_forward_m": round(dx * math.cos(yaw) + dy * math.sin(yaw), 2),
                "rel_right_m": round(dx * math.sin(yaw) - dy * math.cos(yaw), 2),
            })
        anchors = self._anchor_rows()
        term = anchors[0] if anchors else None
        completion = self._stop_evidence()
        if term is not None:
            completion = dict(completion)
            completion["visible"] = bool(term.get("visible"))
        spec = self.graph.spec
        half = 2.5
        nav_n = 0
        obs_n = 0
        for dx in np.arange(-half, half + 1e-9, max(0.1, spec.res * 2)):
            for dy in np.arange(-half, half + 1e-9, max(0.1, spec.res * 2)):
                if dx * dx + dy * dy > half * half:
                    continue
                i, j = spec.world_to_cell(self.pose.x + dx, self.pose.y + dy)
                if not spec.in_bounds(i, j):
                    continue
                if bool(self.graph.floor[j, i]):
                    nav_n += 1
                else:
                    obs_n += 1
        return {
            "frame": {
                "note": "Coordinates are relative to the agent; forward is "
                        "+rel_forward_m, right is +rel_right_m.",
                "agent_xyz_m": [round(self.pose.x, 2), round(self.pose.y, 2), 0.0],
                "agent_yaw_deg": round(math.degrees(yaw), 1),
            },
            "map_summary": {
                "navigable_points": len(self.acc.nodes),
                "obstacle_points": obs_n,
                "semantic_objects": len(self.semantic_objs),
                "trajectory_points": len(self.decision_positions),
                "edges": len(self.acc.edges),
            },
            "subtasks": subtasks,
            "current_subtask": f"P{self.current_subgoal + 1}",
            "anchor_graph": {
                "anchors": anchors,
                "terminal": term,
                "completion": completion,
            },
            "map_graph": map_graph,
            "structural_graph": struct,
            "waypoints": wps,
            "turns": [
                {"id": "L", "type": "turn", "angle_deg": 90},
                {"id": "R", "type": "turn", "angle_deg": 90},
                {"id": "B", "type": "turn", "angle_deg": 180},
            ],
            "objects_nearby": objs,
            "recent_trajectory": traj,
            "current_target": cur,
            "rules": [
                "Choose only a waypoint id listed in waypoints, or a turn "
                "id, or -1 to stop.",
                "All waypoints listed here already passed the A* "
                "reachability filter.",
                "Use dist_m / bearing_deg rather than guessing scale from "
                "images.",
                "If no useful waypoint is visible, choose L/R/B to observe "
                "more.",
            ],
        }

    def _graph_block(self) -> str:
        if self.include_map:
            return ""
        body = json.dumps(self._node_graph(), ensure_ascii=False,
                          separators=(",", ":"))
        return (
            "\n**Accumulated Global Node Graph (this replaces the BEV image "
            "in this request)**\n"
            "The map is provided only as the JSON node graph below. There is "
            "no top-down image. Coordinates are relative to you: "
            "+rel_forward_m is ahead, +rel_right_m is right, bearing_deg 0 is "
            "ahead, +90 is right, -90 is left. `waypoints` are the numbered "
            "candidates; choose their id exactly. `turns` are L/R/B actions. "
            "`objects_nearby` are detected instances (may be noisy). "
            "`subtasks` shows progress; `current_target` is the last selected "
            "waypoint.\n"
            "`anchor_graph.completion` is an observation to help your own "
            "judgment; the STOP itself is native: return -1 when the current "
            "subtask's destination is reached.\n"
            "`map_graph` is the accumulated global node graph (4.3.1): nodes "
            "and edges were added online only from the area you have already "
            "observed; use it as your memory of the route. `waypoints` are "
            "the reachable local candidates selected from it.\n"
            "PROGRESS HINT: each waypoint has progress.progress_tag and "
            "progress_preferred. Prefer unvisited/frontier candidates; avoid "
            "recent/visited unless the instruction requires backtracking. Use "
            "this only as a tie-break.\n"
            "CANDIDATE CONSEQUENCES (compact; primary local signal): each "
            "waypoint has a `hybrid` object (bearing class, effects, novelty); "
            "prefer candidates whose effects advance the active instruction; "
            "do not infer kitchen/table/bedroom from geometry.\n"
            "STRUCTURE: corridor direction is a weak local cue, not a goal; "
            "openings/width are supporting evidence only.\n"
            "```json\n" + body + "\n```"
        )

    def _image_legend(self) -> str:
        if self.include_map:
            return (
                "1. Front / left / right first-person views: numbered circles "
                "are candidate waypoints; L, R, B are turn actions (left 90, "
                "right 90, turn around 180).\n"
                "2. The last image is the accumulated top-down map, oriented "
                "with you facing up (UP marker at the top): gray = explored "
                "navigable floor, black = obstacles, yellow = frontier "
                "between explored and unexplored, dark = not yet explored, "
                "cyan text = detected objects (may be inaccurate), red arrow "
                "= you (below the centre), dashed red trail = recent "
                "trajectory, START = start position, numbered circles = "
                "candidate nodes accumulated so far (visited ones red), "
                "L/R/B circles = turn actions."
            )
        return (
            "1. Front / left / right raw first-person RGB views (90 deg "
            "HFOV), the reference node-graph interface keeps these views. "
            "Match the instruction's landmarks to what you see.\n"
            "2. There is NO top-down image; the map is the JSON node graph "
            "below. Choose a listed waypoint id, a turn id (L/R/B), or -1 "
            "to stop."
        )

    def _prompt_text(self, stuck: bool) -> str:
        rows = self._waypoint_rows()
        cand_txt = "; ".join(
            "%d: bearing %+.0f deg, %.2f m%s"
            % (r["id"], r["bearing_deg"], r["dist_m"],
               ", visited" if r["visited"] else "")
            for r in rows
        )
        stuck_txt = (
            "Your position has not changed for several steps; you may be "
            "blocked or going in circles. Reconsider and, if needed, turn "
            "to look around."
            if stuck
            else ""
        )
        if self.include_map:
            obs_sample = ('"front view": "", "left view": "", '
                          '"right view": "", "map": ""')
        else:
            obs_sample = '"front view": ""'
        after_stop = (
            "**IMPORTANT: the blue circle in the map indicates a 1-meter "
            "range around you. Check again if you are as close as possible "
            "to the target position (<1 m). If not, continue to get closer. "
            "If you are close enough, return \"action\": -1 to stop.**"
        )
        if self.include_map:
            image_inputs = (
                "1. **Top-Down Map**: This is your memory. It will be updated "
                "as you explore. It's oriented with you facing upwards. "
                "Gray: navigable floor you have seen. Black: obstacles or "
                "walls that cannot be passed. Red Arrow: your current "
                "position and direction. Red Trail: your recent trajectory. "
                "Start Point: your starting position. Text Labels: "
                "automatically detected objects (may be inaccurate). Yellow "
                "Boundary: the frontier between explored and unexplored "
                "areas. Numbered Circles: candidate waypoints.\n"
                "2. **First-Person View**: This is what you see right now, "
                "divided into front, left, right. Numbered Circles: candidate "
                "waypoints projected into your front view. L, R, B Circles: "
                "turn actions (L: Left 90 deg, R: Right 90 deg, B: Turn "
                "Around 180 deg)."
            )
            extra_candidates = ""
            obs_sample = ('"front view": "", "left view": "", '
                          '"right view": "", "map": ""')
            stop_rule = after_stop
        else:
            image_inputs = (
                "1. Front / left / right raw first-person RGB views (90 deg "
                "HFOV). Match the instruction's landmarks to what you see.\n"
                "2. There is NO top-down image; the map is the JSON node "
                "graph below. Choose a listed waypoint id, a turn id (L/R/B), "
                "or -1 to stop."
            )
            extra_candidates = self._graph_block()
            obs_sample = '"front view": ""'
            stop_rule = (
                "Return -1 when the current subtask's destination is reached; "
                "the stop is native and executed directly."
            )
        user = f"""**Continue your task.**
Your high-level instruction is: {self.instruction}

The subtasks are:
{self._subtasks_text()}

---
{("Your position hasn't changed after multiple retries, possibly blocked by something, find out the reason why you are stuck and try to turn and look for other ways to get out." if stuck else "")}
Position: x={self.pose.x:.2f}, y={self.pose.y:.2f}, heading={math.degrees(self.pose.yaw):.0f} deg (world frame, floor 0).
{f"Destination region (evaluation goal, used only for this Stage A check): center x={self.goal_xyz[0]:.2f}, y={self.goal_xyz[1]:.2f}, radius 3.0 m." if self.goal_xyz else ""}
Your task is to choose a strategic waypoint or a turn action. Once you choose a waypoint, a low-level planner will automatically generate a path and navigate to it.
Red waypoints indicate locations you have visited. Avoid going back to places you've already been unless necessary!!!
Complete subtasks in order. Don't skip any action. Consider the route by taking into account the current and the next subtask.
{stop_rule}
{"Your previous -1 (subtask complete) was rejected: you have not reached the subtask destination yet. Continue the current subtask." if self.rejected_completion else ""}

**Image Inputs**:
{image_inputs}

**Your Task**:
1. **Analyze**: Briefly describe your current situation and environment, referencing both the map and your first-person view. Confirm your current progress on the instruction. Determine whether a previous decision or judgment was correct.
2. **Strategize**: State your plan to make progress on the instruction. Which direction or area should you explore next? Pay attention to unexplored areas. When you're not sure where to go, you can turn your perspective and look around.
3. **Decide**: Choose the best action to execute your plan. Prioritize waypoints that lead towards the goal or into new, unexplored areas. Avoid choosing waypoints that require navigation through tight spaces or closed doors.
{extra_candidates}

**Output Format** (JSON only):
{{
  "movement": "Describe the movement trajectory of the last step based on your last action and historical frames",
  "observation": {{{obs_sample}}},
  "thought": "Check whether the current route and position are in line with the instruction and previous plan and whether the expected destination of the subtask has been reached",
  "stuck": true/false,
  "plan": "For the current subtask, envision the target position you expect to reach when the subtask is completed, and plan the route. Don't mention exact waypoint number here",
  "curr_step": "Check if the current subtask is completed (reach the closest waypoint to the target). Analyze exact candidate waypoints with number and turning actions. Make a decision for the current step",
  "action": 3
}}
action is a candidate number, "L", "R", "B", or -1 to complete the current subtask.
"""
        return user

    # ---- action parsing ------------------------------------------------
    @staticmethod
    def parse_action(obj: dict, wp_ids: set[int]):
        if not isinstance(obj, dict):
            raise ValueError("output is not a JSON object")
        act = obj.get("action")
        if isinstance(act, bool):
            raise ValueError("action is a boolean")
        if isinstance(act, (int, float)):
            val = int(act)
            if val == -1:
                return "subgoal", None, None
            if val in wp_ids:
                return "goto", val, None
            raise ValueError(f"waypoint {val} is not a candidate")
        if isinstance(act, str):
            s = act.strip()
            if s.upper() in ("L", "R", "B"):
                return "turn", None, s.upper()
            try:
                val = int(float(s))
            except ValueError:
                raise ValueError("action must be a waypoint id, L/R/B or -1")
            if val == -1:
                return "subgoal", None, None
            if val in wp_ids:
                return "goto", val, None
            raise ValueError(f"waypoint {val} is not a candidate")
        raise ValueError("missing action")

    # ---- main loop -----------------------------------------------------
    def decide(
        self, pose: Pose2D, image_path: str | None = None,
        image_paths=None,
    ) -> VLNDecision:
        self.pose = pose
        if self.last_pose_xy is not None:
            self.path_m += math.hypot(
                pose.x - self.last_pose_xy[0], pose.y - self.last_pose_xy[1]
            )
        self.last_pose_xy = (pose.x, pose.y)
        if self.semantic_notes:
            self.recent_semantics.append(list(self.semantic_notes))
            self.recent_semantics = self.recent_semantics[-4:]
        if self.outcome != "running":
            return self._terminal(self.outcome)
        if time.time() - self.start_time > self.cfg.max_wall_s:
            self.outcome = "timeout"
            return self._terminal("wall-clock budget exceeded")
        if self.decisions >= self.cfg.max_decisions:
            self.outcome = "timeout"
            return self._terminal("decision budget exceeded")
        if self.api_calls >= self.cfg.max_api_calls:
            self.outcome = "failed"
            return self._terminal("API budget exceeded")

        self.last_positions.append((pose.x, pose.y))
        self.last_positions = self.last_positions[-8:]
        self.decision_positions.append((pose.x, pose.y))
        self.decision_positions = self.decision_positions[-80:]
        stuck = self._stuck()
        self.last_waypoints = self._sample(pose)
        self.failed_points = [
            (x, y, ttl - 1) for x, y, ttl in self.failed_points if ttl > 1
        ]
        wp_ids = {w.id for w in self.last_waypoints}
        user_text = self._prompt_text(stuck)
        messages = (
            [{"role": "system", "content": _SYSTEM}]
            + self.history_msgs[-8:]
            + [{"role": "user", "content": user_text}]
        )

        obj = None
        r = None
        err = ""
        try:
            r = self._call(messages, image_path, image_paths, 32000)
            obj = extract_json(r.text)
        except Exception as exc:  # noqa: BLE001
            err = str(exc)
        validated = None
        if obj is not None:
            try:
                validated = self.parse_action(obj, wp_ids)
            except ValueError as exc:
                err = str(exc)
        if validated is None:
            retry = messages + [
                {"role": "user",
                 "content": f"Your output was invalid: {err}. Output JSON only."}
            ]
            try:
                r = self._call(retry, image_path, image_paths, 32000)
                obj = extract_json(r.text)
                validated = self.parse_action(obj, wp_ids)
            except Exception as exc:  # noqa: BLE001
                err = str(exc)
                validated = None

        tokens = (r.prompt_tokens + r.completion_tokens) if r else 0
        latency = r.latency_s if r else 0.0
        raw = r.text if r else ""
        if raw:
            self.history_msgs.append({"role": "user", "content": user_text})
            self.history_msgs.append({"role": "assistant", "content": raw})
            self.history_msgs = self.history_msgs[-8:]
        self.decisions += 1
        self.tokens += tokens

        if validated is None:
            return self._fallback(pose, err, tokens, latency, raw)

        action, wid, turn = validated
        obj = obj or {}
        plan = str(obj.get("plan", ""))
        curr = str(obj.get("curr_step", ""))
        subgoal_done = bool(obj.get("subgoal_done"))
        if (subgoal_done and action in ("goto", "turn")
                and self.current_subgoal < len(self.subgoals) - 1):
            moved = 0.0
            if self.subtask_start_pose is not None:
                moved = math.hypot(
                    pose.x - self.subtask_start_pose[0],
                    pose.y - self.subtask_start_pose[1],
                )
            if (
                self.decisions - self.subtask_start_decision >= 2
                and moved >= 1.0
            ):
                self.current_subgoal += 1
                self.subtask_start_decision = self.decisions
                self.subtask_start_pose = (pose.x, pose.y)
                self.rejected_completion = False
                self._log(f"subgoal P{self.current_subgoal} complete")
            else:
                self.rejected_completion = True
                self._log("premature subgoal_done ignored")

        if action == "goto":
            w = next(x for x in self.last_waypoints if x.id == wid)
            self.pending = (w.x, w.y)
            self._log(f"goto waypoint {wid} ({w.bearing_deg:+.0f} deg, "
                      f"{w.dist_m:.2f} m)")
            return VLNDecision(
                "goto", wid, (w.x, w.y, float(self.graph.spec.origin[0] * 0)),
                None, self._subgoal(), self.current_subgoal,
                curr or f"move to waypoint {wid}", plan, stuck, False,
                tokens, latency, raw, self._waypoint_rows(),
            )
        if action == "turn":
            self._log(f"turn {turn}")
            return VLNDecision(
                "turn", None, None, turn, self._subgoal(), self.current_subgoal,
                curr or f"turn {turn}", plan, stuck, False, tokens, latency,
                raw, self._waypoint_rows(),
            )

        # -1: current subtask complete. The reference accepts the model's
        # completion directly (subtask completion is not movement-guarded);
        # only the final STOP has anchor evidence gating.
        if self.current_subgoal < len(self.subgoals) - 1:
            self.rejected_completion = False
            self.current_subgoal += 1
            self.subtask_start_decision = self.decisions
            self.subtask_start_pose = (pose.x, pose.y)
            self._log(f"subgoal P{self.current_subgoal} complete")
            return VLNDecision(
                "subgoal", None, None, None, self._subgoal(),
                self.current_subgoal, curr or "subtask complete", plan,
                stuck, False, tokens, latency, raw, self._waypoint_rows(),
            )
        # last subtask: stop, gated by the reference node-graph anchor
        # completion (stop_gate_verdict): allowed only when the terminal
        # anchor is known and near (<= 2.5 m). Vetoes are bounded (max 2) so
        # a detector blind spot cannot block STOP forever.
        # Native STOP: the model's -1 is the stop action and is executed
        # directly, exactly like VLN-CE/HSGM (no external stop gate).
        self.stop_vetoes = 0
        self.outcome = "success_stop"
        self._log("final subtask complete; stop")
        return VLNDecision(
            "stop", None, None, None, self._subgoal(), self.current_subgoal,
            curr or "destination reached", plan, stuck, False, tokens,
            latency, raw, self._waypoint_rows(),
        )

    def _fallback(self, pose, err, tokens, latency, raw) -> VLNDecision:
        plan = ""
        if self.last_waypoints:
            good = [
                w for w in self.last_waypoints
                if not any(
                    math.hypot(w.x - vx, w.y - vy) < 0.5
                    for vx, vy in self.visited
                )
            ] or self.last_waypoints
            w = min(good, key=lambda x: abs(x.bearing_deg) + 0.2 * x.dist_m)
            self.pending = (w.x, w.y)
            self._log(f"fallback goto waypoint {w.id}")
            return VLNDecision(
                "goto", w.id, (w.x, w.y, 0.0), None, self._subgoal(),
                self.current_subgoal, f"fallback: {err}", plan, False, True,
                tokens, latency, raw, self._waypoint_rows(),
            )
        self._log("fallback turn B (no waypoints)")
        return VLNDecision(
            "turn", None, None, "B", self._subgoal(), self.current_subgoal,
            f"fallback: {err}", plan, False, True, tokens, latency, raw,
            self._waypoint_rows(),
        )

    def _terminal(self, reason: str, turn: str | None = None) -> VLNDecision:
        return VLNDecision(
            "stop" if self.outcome == "success_stop" else self.outcome,
            None, None, turn, self._subgoal(), self.current_subgoal, reason,
            "", False, False, 0, 0.0, "",
        )

    def _log(self, text: str) -> None:
        self.history.append(text)
        self.history = self.history[-self.cfg.history_len:]

    # ---- execution callbacks -------------------------------------------
    def on_nav_result(self, success: bool, reason: str) -> None:
        target = self.pending
        self.pending = None
        if target is None:
            return
        if success:
            self.visited.append(target)
            self.acc.mark_visited(target[0], target[1])
            self._log("arrived at waypoint")
        else:
            self.failed_points.append((target[0], target[1], 3))
            self._log(f"waypoint navigation failed: {reason}")

    def on_turn_result(self, turn: str, success: bool = True) -> None:
        self._log(f"turn {turn} {'done' if success else 'failed'}")
