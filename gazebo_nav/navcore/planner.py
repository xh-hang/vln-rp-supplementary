"""Planner state machine: DeepSeek chooses nodes, the harness executes them."""

from __future__ import annotations

import json
import math
import time
from dataclasses import asdict, dataclass

from .deepseek_client import LLMError, extract_json
from .graph import Candidate, GlobalGraph
from .models import Decision, PlannerStatus, Pose2D

_SYSTEM = (
    "You are a ground-robot navigation planner. You see a first-person RGB "
    "image and a global node graph. Choose the single next node that best "
    "follows the instruction. Output JSON only."
)

_RULES = [
    "Choose exactly one id from candidates.",
    "bearing_deg is relative to the robot: 0 is straight ahead, positive "
    "is to the right (clockwise), negative is to the left.",
    "When the instruction says left/right (e.g. 'left side of the brown "
    "couch'), pick candidates whose bearing_deg has that sign "
    "(right = positive, left = negative).",
    "The last image is a top-down BEV: the triangle is the robot, numbered "
    "dots are candidate node ids, and dark cells are obstacles.",
    "Prefer unvisited candidates with a_star_len_m >= 1.5 so each move "
    "makes clear progress; do not hop between adjacent nodes.",
    "Do not immediately choose the node you just came from unless no other "
    "candidate exists.",
    "If the described destination is reached and this is the final subgoal, "
    'output {"action":"stop","reason":"..."}.',
    'Otherwise output {"action":"goto","node_id":N,"reason":"...",'
    '"subgoal_done":false}.',
]


@dataclass
class PlannerConfig:
    max_decisions: int = 20
    max_api_calls: int = 30
    max_wall_s: int = 900
    max_node_nav_s: int = 60
    candidate_max: int = 15
    max_visits_per_node: int = 2
    max_candidate_a_star_m: float = 3.0


class Planner:
    def __init__(self, graph: GlobalGraph, client, cfg: PlannerConfig | None = None):
        self.graph = graph
        self.client = client
        self.cfg = cfg or PlannerConfig()
        self.instruction = ""
        self.subgoals: list[str] = []
        self.current_subgoal = 0
        self.final_subgoal_reached = False
        self.current_node: int | None = None
        self.pose: Pose2D | None = None
        self.visits: dict[int, int] = {}
        self.blocked_nodes: set[int] = set()
        self.blocked_edges: set[tuple[int, int]] = set()
        self.blocked_edge_ttl: dict[tuple[int, int], int] = {}
        self.recent_nodes: list[int] = []
        self.recent_decisions: list[dict] = []
        self.pending_node_id: int | None = None
        self.last_world_heading: float | None = None
        self.prev_node: int | None = None
        self.last_candidates: list[Candidate] = []
        self.decisions = 0
        self.api_calls = 0
        self.stop_attempts = 0
        self.stop_cooldown = 0
        self.tokens = 0
        self.outcome = "running"
        self.start_time = time.time()

    # ---- lifecycle -----------------------------------------------------
    def start(self, instruction: str, pose: Pose2D) -> None:
        self.instruction = instruction
        self.pose = pose
        self.start_time = time.time()
        try:
            self.current_node = self.graph.nearest_node(pose, max_dist=1.5)
        except Exception:
            self.current_node = None
        self.subgoals = self._decompose(instruction)
        self.current_subgoal = 0
        self.outcome = "running" if self.current_node is not None else "failed"
        if self.current_node is not None:
            # The robot is standing on this node; a revisit should count.
            self.visits[self.current_node] = max(
                1, self.visits.get(self.current_node, 0)
            )

    def status(self) -> PlannerStatus:
        return PlannerStatus(
            outcome=self.outcome,
            decisions=self.decisions,
            api_calls=self.api_calls,
            stop_attempts=self.stop_attempts,
            current_subgoal=self.current_subgoal,
            subgoals=list(self.subgoals),
        )

    # ---- helpers -------------------------------------------------------
    def _subgoal_text(self) -> str:
        if 0 <= self.current_subgoal < len(self.subgoals):
            return self.subgoals[self.current_subgoal]
        return self.instruction

    def _call(self, messages, image_path, image_paths=None,
              max_tokens=1200, temperature=0.2):
        if self.api_calls >= self.cfg.max_api_calls:
            raise LLMError("API call budget exceeded")
        self.api_calls += 1
        kwargs = {} if image_paths is None else {"image_paths": image_paths}
        r = self.client.complete(
            messages,
            image_path=image_path,
            **kwargs,
            max_tokens=max_tokens,
            temperature=temperature,
        )
        self.tokens += r.prompt_tokens + r.completion_tokens
        return r

    def _decompose(self, instruction: str) -> list[str]:
        messages = [
            {
                "role": "system",
                "content": "Split a navigation instruction into 2-5 ordered "
                'subgoals. Output JSON only: {"subgoals":["..."]}.',
            },
            {"role": "user", "content": instruction},
        ]
        try:
            r = self._call(messages, None, max_tokens=400, temperature=0.0)
            obj = extract_json(r.text)
            subs = obj.get("subgoals")
            if (
                isinstance(subs, list)
                and subs
                and all(isinstance(s, str) and s.strip() for s in subs)
            ):
                return [s.strip() for s in subs[:5]]
        except Exception:
            pass
        return [instruction]

    def _expire_edges(self) -> None:
        for edge in list(self.blocked_edge_ttl):
            self.blocked_edge_ttl[edge] -= 1
            if self.blocked_edge_ttl[edge] <= 0:
                del self.blocked_edge_ttl[edge]
                self.blocked_edges.discard(edge)

    def _filtered_candidates(self) -> list[Candidate]:
        if self.current_node is None or self.pose is None:
            return []
        cands = self.graph.candidates(
            self.pose, self.current_node, self.visits, self.cfg.candidate_max
        )
        base = []
        for c in cands:
            if not c.a_star_reachable:
                continue
            if c.visits >= self.cfg.max_visits_per_node:
                continue
            if c.node_id in self.blocked_nodes:
                continue
            if (self.current_node, c.node_id) in self.blocked_edges:
                continue
            base.append(c)

        out = base
        if self.prev_node is not None and len(out) > 2:
            non_prev = [c for c in out if c.node_id != self.prev_node]
            if non_prev:
                out = non_prev
        return out

    def preview_candidates(self, pose: Pose2D) -> list[Candidate]:
        """Candidates for the next decision (used to render the LLM BEV)."""
        self.pose = pose
        return self._filtered_candidates()

    def _decision_messages(self, cands: list[Candidate], cooldown_active: bool):
        rows = []
        for c in cands:
            row = asdict(c)
            row["id"] = row.pop("node_id")
            rows.append(row)
        payload = {
            "instruction": self.instruction,
            "current_subgoal": self._subgoal_text(),
            "subgoal_index": self.current_subgoal,
            "subgoal_count": len(self.subgoals),
            "pose": {
                "x": self.pose.x,
                "y": self.pose.y,
                "yaw_deg": math.degrees(self.pose.yaw),
            },
            "current_node": self.current_node,
            "candidates": rows,
            "recent_decisions": self.recent_decisions[-3:],
            "stop_cooldown": cooldown_active,
            "rules": _RULES,
        }
        return [
            {"role": "system", "content": _SYSTEM},
            {"role": "user", "content": json.dumps(payload, ensure_ascii=False)},
        ]

    def _validate(self, obj: dict, cand_ids: set[int], cooldown_active: bool):
        if not isinstance(obj, dict):
            raise ValueError("output is not a JSON object")
        action = obj.get("action")
        if action == "goto":
            if "node_id" not in obj:
                raise ValueError("goto is missing node_id")
            try:
                nid = int(obj["node_id"])
            except (TypeError, ValueError):
                raise ValueError("node_id is not an integer")
            if nid not in cand_ids:
                raise ValueError(f"node_id {nid} is not in candidates")
            return "goto", nid, obj
        if action == "stop":
            if self.current_subgoal != len(self.subgoals) - 1:
                raise ValueError("stop before the final subgoal is invalid")
            if cooldown_active:
                raise ValueError("stop cooldown is active after a rejected stop")
            return "stop", None, obj
        raise ValueError("action must be 'goto' or 'stop'")

    def _log(self, action: str, node_id: int | None, reason: str) -> None:
        self.recent_decisions.append(
            {"action": action, "node_id": node_id, "reason": reason}
        )
        self.recent_decisions = self.recent_decisions[-8:]

    def _terminal(self, reason, tokens=0, latency=0.0, raw=""):
        return Decision(
            "stop",
            None,
            None,
            self._subgoal_text(),
            reason,
            False,
            tokens,
            latency,
            raw,
        )

    def _fallback(self, cands: list[Candidate]):
        if not cands:
            return None
        pool = [c for c in cands if c.visits == 0] or cands
        if self.last_world_heading is not None:
            def key(c):
                x, y, _ = self.graph.node_xyz(c.node_id)
                b = math.atan2(y - self.pose.y, x - self.pose.x)
                return (math.cos(b - self.last_world_heading) * c.dist_m, c.clearance)

            return max(pool, key=key)
        return max(pool, key=lambda c: c.clearance)

    def _confirm_stop(self, image_path: str | None, image_paths=None) -> bool:
        messages = [
            {"role": "system", "content": _SYSTEM},
            {
                "role": "user",
                "content": (
                    f"Instruction: {self.instruction}\n"
                    f"Current subgoal: {self._subgoal_text()}\n"
                    "Is the robot at the described destination? Output JSON "
                    'only: {"at_destination": true|false, "reason": "..."}'
                ),
            },
        ]
        try:
            r = self._call(messages, image_path, image_paths, max_tokens=400, temperature=0.0)
            obj = extract_json(r.text)
            return bool(obj.get("at_destination"))
        except Exception:
            return False

    def _detect_cycle(self) -> None:
        if len(self.recent_nodes) >= 4 and self.recent_nodes[-1] == self.recent_nodes[-4]:
            cyc = self.recent_nodes[-4:]
            for a, b in zip(cyc, cyc[1:]):
                self.blocked_edges.add((a, b))
                self.blocked_edge_ttl[(a, b)] = 2

    # ---- main loop -----------------------------------------------------
    def decide(self, pose: Pose2D, image_path: str | None = None,
               image_paths=None) -> Decision:
        self.pose = pose
        if self.outcome != "running":
            return self._terminal(self.outcome)
        if self.current_node is None:
            self.outcome = "failed"
            return self._terminal("no start node")
        if time.time() - self.start_time > self.cfg.max_wall_s:
            self.outcome = "timeout"
            return self._terminal("wall-clock budget exceeded")
        if self.decisions >= self.cfg.max_decisions:
            self.outcome = "timeout"
            return self._terminal("decision budget exceeded")
        if self.api_calls >= self.cfg.max_api_calls:
            self.outcome = "failed"
            return self._terminal("API budget exceeded")

        self._expire_edges()
        cooldown_active = self.stop_cooldown > 0
        if self.stop_cooldown > 0:
            self.stop_cooldown -= 1

        cands = self._filtered_candidates()
        if not cands:
            self.outcome = "failed"
            return self._terminal("no reachable candidates")
        self.last_candidates = cands
        cand_ids = {c.node_id for c in cands}
        messages = self._decision_messages(cands, cooldown_active)

        obj = None
        r = None
        err = ""
        try:
            r = self._call(messages, image_path, image_paths, max_tokens=8000)
            obj = extract_json(r.text)
        except Exception as e:
            err = str(e)
        validated = None
        if obj is not None:
            try:
                validated = self._validate(obj, cand_ids, cooldown_active)
            except ValueError as e:
                err = str(e)
        if validated is None:
            retry = messages + [
                {
                    "role": "user",
                    "content": f"Your output was invalid: {err}. Output JSON only.",
                }
            ]
            try:
                r = self._call(retry, image_path, image_paths, max_tokens=8000)
                obj = extract_json(r.text)
                validated = self._validate(obj, cand_ids, cooldown_active)
            except Exception as e:
                err = str(e)
                validated = None

        tokens = (r.prompt_tokens + r.completion_tokens) if r else 0
        latency = r.latency_s if r else 0.0
        raw = r.text if r else ""

        self.decisions += 1
        if validated is None:
            cand = self._fallback(cands)
            if cand is None:
                self.outcome = "failed"
                return self._terminal(f"invalid model output: {err}", tokens, latency, raw)
            x, y, _ = self.graph.node_xyz(cand.node_id)
            self.pending_node_id = cand.node_id
            self.last_world_heading = math.atan2(y - pose.y, x - pose.x)
            self._log("goto", cand.node_id, "geometric fallback")
            return Decision(
                "goto",
                cand.node_id,
                self.graph.node_xyz(cand.node_id),
                self._subgoal_text(),
                f"fallback: {err}",
                True,
                tokens,
                latency,
                raw,
            )

        action, nid, obj = validated
        if action == "goto":
            cand = next(c for c in cands if c.node_id == nid)
            self.pending_node_id = nid
            self.last_world_heading = pose.yaw + math.radians(cand.bearing_deg)
            if bool(obj.get("subgoal_done")):
                if self.current_subgoal < len(self.subgoals) - 1:
                    self.current_subgoal += 1
                else:
                    self.final_subgoal_reached = True
            self._log("goto", nid, str(obj.get("reason", "")))
            return Decision(
                "goto",
                nid,
                self.graph.node_xyz(nid),
                self._subgoal_text(),
                str(obj.get("reason", "")),
                False,
                tokens,
                latency,
                raw,
            )

        if self._confirm_stop(image_path, image_paths):
            self.outcome = "success_stop"
            self._log("stop", None, str(obj.get("reason", "")))
            return Decision(
                "stop",
                None,
                None,
                self._subgoal_text(),
                str(obj.get("reason", "")),
                False,
                tokens,
                latency,
                raw,
            )
        self.stop_attempts += 1
        self.stop_cooldown = 1
        self._log("stop_rejected", None, "confirmation failed")
        return Decision(
            "stop_rejected",
            None,
            None,
            self._subgoal_text(),
            "stop not confirmed",
            False,
            tokens,
            latency,
            raw,
        )

    def on_nav_result(self, success: bool, reason: str) -> None:
        nid = self.pending_node_id
        if nid is None:
            return
        self.pending_node_id = None
        if success:
            old = self.current_node
            self.current_node = nid
            self.prev_node = old
            self.visits[nid] = self.visits.get(nid, 0) + 1
            self.recent_nodes.append(nid)
            self.recent_nodes = self.recent_nodes[-8:]
            self._detect_cycle()
        else:
            self.blocked_nodes.add(nid)
            if self.current_node is not None:
                self.blocked_edges.add((self.current_node, nid))
