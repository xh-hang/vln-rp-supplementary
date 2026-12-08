"""Shared dataclasses for navcore."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass
class Decision:
    action: str  # "goto" | "stop" | "stop_rejected"
    node_id: int | None
    node_xyz: tuple[float, float, float] | None
    subgoal: str
    reason: str
    fallback: bool
    tokens: int
    latency_s: float
    raw: str

    def to_dict(self) -> dict:
        out = asdict(self)
        out["node_xyz"] = list(self.node_xyz) if self.node_xyz is not None else None
        return out


@dataclass
class PlannerStatus:
    outcome: str  # "running" | "success_stop" | "failed" | "timeout"
    decisions: int
    api_calls: int
    stop_attempts: int
    current_subgoal: int
    subgoals: list[str] = field(default_factory=list)
