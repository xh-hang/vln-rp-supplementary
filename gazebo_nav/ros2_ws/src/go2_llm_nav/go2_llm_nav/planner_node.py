"""ROS2 planner node: VLN-CE-aligned local waypoints, Nav2 execution.

The LLM sees three raw first-person views plus an agent-facing-up local
top-down map, and chooses a local waypoint (0.3-1.5 m) or a turn action
(L/R/B), exactly like HSGM/VLN-CE. Navigation still runs through Nav2
(NavigateToPose for waypoints, the Spin behavior for turns).
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
import urllib.parse
import urllib.request

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from nav2_msgs.action import BackUp, NavigateToPose, Spin
from nav_msgs.msg import Odometry, Path
from PIL import Image as PILImage, ImageDraw
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Empty

_REPO = os.environ.get(
    "NAVCORE_ROOT", os.path.expanduser("~/workspace/matterport3D2world")
)
if _REPO not in sys.path:
    sys.path.insert(0, _REPO)

from navcore.deepseek_client import DeepSeekClient  # noqa: E402
from navcore.graph import GlobalGraph  # noqa: E402
from navcore.models import Pose2D  # noqa: E402
from navcore.vln_planner import VLNConfig, VLNPlanner  # noqa: E402

CAM_HFOV = 1.5708  # 90 degrees, matches VLN-CE/Habitat
CAM_W, CAM_H = 640, 480
CAM_X, CAM_Z = 0.24, 1.12
BEV_SIZE = 640
BEV_HALF_M = 8.0
FORWARD_BIAS_M = 2.5
EXPLORE_RADIUS_M = 4.0


def _yaw_from_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _read_api_key() -> str:
    key = os.environ.get("OPENAI_API_KEY", "").strip()
    if key:
        return key
    path = os.path.expanduser("~/.config/go2_llm_nav/deepseek.env")
    try:
        with open(path) as f:
            for line in f:
                if line.startswith("OPENAI_API_KEY="):
                    return line.split("=", 1)[1].strip()
    except OSError:
        pass
    return ""


class PlannerNode(Node):
    def __init__(self):
        super().__init__("llm_planner")
        for name, default in (
            ("graph_json", ""),
            ("occupancy_pgm", ""),
            ("occupancy_yaml", ""),
            ("instruction", ""),
            ("goal_json", ""),
            ("use_goal_hint", False),
            ("decision_views", "graph"),
            ("run_dir", "/tmp/go2_llm_nav_run"),
            ("nav_action", "/navigate_to_pose"),
            ("spin_action", "/spin"),
            ("max_decisions", 40),
            ("max_api_calls", 60),
            ("max_wall_s", 1200),
            ("max_node_nav_s", 45),
            ("model", "deepseek-flash"),
            ("base_url", "https://api.deepseek.com/v1"),
            ("semantic_url", "http://127.0.0.1:8092/detect"),
            ("semantic_classes",
             "sofa|couch|chair|dining table|table|fireplace|barstool|"
             "stool|bar counter|bar|kitchen island|counter|cabinet|"
             "television|potted plant|stairs|door|window|shelf|"
             "refrigerator"),
        ):
            self.declare_parameter(name, default)

        graph_json = str(self.get_parameter("graph_json").value)
        pgm = str(self.get_parameter("occupancy_pgm").value)
        yml = str(self.get_parameter("occupancy_yaml").value)
        self.graph = GlobalGraph.load(graph_json, pgm, yml)
        api_key = _read_api_key()
        if not api_key:
            raise RuntimeError("OPENAI_API_KEY is not set")
        self.client = DeepSeekClient(
            api_key,
            base_url=str(self.get_parameter("base_url").value),
            model=str(self.get_parameter("model").value),
            max_retries=2,
        )
        self.planner = VLNPlanner(
            self.graph,
            self.client,
            VLNConfig(
                max_decisions=int(self.get_parameter("max_decisions").value),
                max_api_calls=int(self.get_parameter("max_api_calls").value),
                max_wall_s=int(self.get_parameter("max_wall_s").value),
                max_node_nav_s=int(self.get_parameter("max_node_nav_s").value),
            ),
        )
        # VLN-CE parity is the default: the goal region is NOT given to the
        # policy. The frozen Stage A result (vln26/28/29) was produced with
        # use_goal_hint:=true; that mode must be reported as a deviation.
        if bool(self.get_parameter("use_goal_hint").value):
            goal_json = str(self.get_parameter("goal_json").value)
            if goal_json and os.path.exists(goal_json):
                try:
                    with open(goal_json) as f:
                        g = json.load(f)
                    self.planner.goal_xyz = (
                        float(g["goal_xyz"][0]), float(g["goal_xyz"][1])
                    )
                except Exception:
                    pass


        self.run_dir = str(self.get_parameter("run_dir").value)
        os.makedirs(os.path.join(self.run_dir, "frames"), exist_ok=True)
        os.makedirs(os.path.join(self.run_dir, "nav_paths"), exist_ok=True)
        self.decisions_path = os.path.join(self.run_dir, "decisions.jsonl")
        self.bridge = CvBridge()
        self.pose: Pose2D | None = None
        self.images = {"front": None, "left": None, "right": None}
        self.trail: list[tuple[float, float]] = []
        self.last_plan: Path | None = None
        self.instruction = str(self.get_parameter("instruction").value)
        self.vlnce_views = (
            str(self.get_parameter("decision_views").value).lower() != "hsgm"
        )
        self.started = False
        self.navigating = False
        self.done = False
        self.decision_idx = 0
        self.last_decide = 0.0
        self.start_time = time.time()
        self.pending_target = None
        self.pending_turn = None
        self.pending_xyz = None
        self.max_node_nav_s = int(
            self.get_parameter("max_node_nav_s").value
        )
        self.nav_start = 0.0
        self.goal_handle = None
        self.spin_handle = None
        self.active = "nav"  # "nav" | "spin"
        self.semantic_url = str(self.get_parameter("semantic_url").value)
        self.semantic_classes = [
            c.strip()
            for c in str(self.get_parameter("semantic_classes").value).split("|")
            if c.strip()
        ]
        self.semantic_map: list[dict] = []
        self.last_dets: dict[str, list[dict]] = {}

        # Offline map for the agent-centric BEV.
        arr = np.array(PILImage.open(pgm).convert("L"))
        self._map_arr = arr
        spec = self.graph.spec
        self._spec = (spec.origin[0], spec.origin[1], spec.res,
                      spec.nx, spec.ny)
        # Persistent explored grid (never shrinks), matching the HSGM
        # accumulated map; the BEV grows it as the robot moves.
        self.explored = np.zeros(arr.shape, dtype=bool)
        self.start_pose = None
        rad = int(math.ceil(EXPLORE_RADIUS_M / spec.res))
        self._explore_offsets = [
            (di, dj)
            for di in range(-rad, rad + 1)
            for dj in range(-rad, rad + 1)
            if di * di + dj * dj <= rad * rad
        ]

        self.clear_local = self.create_client(
            Empty, "/local_costmap/clear_entirely_local_costmap"
        )
        self.clear_global = self.create_client(
            Empty, "/global_costmap/clear_entirely_global_costmap"
        )
        self.backup_client = ActionClient(self, BackUp, "/backup")
        self.nav_move_ref = None
        self.nav_move_t = 0.0
        self.backup_active = False
        self.nav_client = ActionClient(
            self, NavigateToPose, str(self.get_parameter("nav_action").value)
        )
        self.spin_client = ActionClient(
            self, Spin, str(self.get_parameter("spin_action").value)
        )
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        for topic, key in (
            ("/camera/image_raw", "front"),
            ("/camera_left/image_raw", "left"),
            ("/camera_right/image_raw", "right"),
        ):
            self.create_subscription(
                Image,
                topic,
                lambda msg, k=key: self.on_image(msg, k),
                qos_profile_sensor_data,
            )
        self.create_subscription(String, "/nav_instruction", self.on_instruction, 10)
        self.create_subscription(Path, "/plan", self.on_plan, 10)
        self.status_pub = self.create_publisher(String, "/nav_status", 10)
        self.create_timer(1.0, self.tick)
        self.publish_status("ready")

    # ---- callbacks -----------------------------------------------------
    def on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.pose = Pose2D(p.x, p.y, _yaw_from_quat(msg.pose.pose.orientation))
        if not self.trail or math.hypot(
            p.x - self.trail[-1][0], p.y - self.trail[-1][1]
        ) > 0.05:
            self.trail.append((p.x, p.y))
            self.trail = self.trail[-400:]
        if self.pose is not None:
            last = getattr(self, "_last_mark", None)
            if last is None or math.hypot(p.x - last[0], p.y - last[1]) > 0.3:
                self._last_mark = (p.x, p.y)
                self._mark_explored(self.pose)

    def on_image(self, msg: Image, key: str = "front") -> None:
        self.images[key] = msg

    def on_instruction(self, msg: String) -> None:
        if not self.started and msg.data.strip():
            self.instruction = msg.data.strip()

    def on_plan(self, msg: Path) -> None:
        self.last_plan = msg

    # ---- status / logging ---------------------------------------------
    def publish_status(self, state: str, **extra) -> None:
        st = self.planner.status()
        payload = {
            "state": state,
            "outcome": st["outcome"],
            "decisions": st["decisions"],
            "instruction": self.instruction,
        }
        payload.update(extra)
        self.status_pub.publish(String(data=json.dumps(payload)))

    def write_meta(self) -> None:
        st = self.planner.status()
        payload = {
            "instruction": self.instruction,
            "graph_json": str(self.get_parameter("graph_json").value),
            "model": str(self.get_parameter("model").value),
            "start_pose": (
                [self.pose.x, self.pose.y, self.pose.yaw] if self.pose else None
            ),
            "config": {
                "max_decisions": int(
                    self.get_parameter("max_decisions").value
                ),
                "max_api_calls": int(
                    self.get_parameter("max_api_calls").value
                ),
                "outcome": st["outcome"],
                "subgoals": st["subgoals"],
                "mode": "vln_local_waypoints",
            },
            "wall_s": round(time.time() - self.start_time, 2),
        }
        with open(os.path.join(self.run_dir, "run_meta.json"), "w") as f:
            json.dump(payload, f, indent=2)

    def log_decision(self, decision) -> None:
        row = decision.to_dict()
        row["idx"] = self.decision_idx
        row["semantics"] = self._semantic_prompt()
        with open(self.decisions_path, "a") as f:
            f.write(json.dumps(row) + "\n")

    # ---- semantics -----------------------------------------------------
    def _raw_frames(self) -> dict:
        out = {}
        for key in ("front", "left", "right"):
            msg = self.images.get(key)
            if msg is None:
                continue
            try:
                out[key] = self.bridge.imgmsg_to_cv2(
                    msg, desired_encoding="bgr8"
                )
            except Exception:
                pass
        return out

    def _floor_hit(self, u: float, v: float, cam_yaw: float):
        """Project an image pixel onto the floor plane z=0 (object base)."""
        if self.pose is None:
            return None
        f = (CAM_W / 2.0) / math.tan(CAM_HFOV / 2.0)
        yaw = self.pose.yaw + cam_yaw
        cx = self.pose.x + CAM_X * math.cos(self.pose.yaw)
        cy = self.pose.y + CAM_X * math.sin(self.pose.yaw)
        ru = (u - CAM_W / 2.0) / f
        dz = (CAM_H / 2.0 - v) / f
        if dz > -1e-3:
            return None
        dx = math.cos(yaw) + math.sin(yaw) * ru
        dy = math.sin(yaw) - math.cos(yaw) * ru
        t = -CAM_Z / dz
        return (cx + t * dx, cy + t * dy)

    def _add_semantic(self, label, x, y, score) -> None:
        for e in self.semantic_map:
            if e["label"] == label and math.hypot(
                e["x"] - x, e["y"] - y
            ) < 0.8:
                e["x"], e["y"] = x, y
                e["score"] = max(e["score"], score)
                return
        self.semantic_map.append(
            {"label": label, "x": x, "y": y, "score": score}
        )
        self.semantic_map = self.semantic_map[-80:]

    def _detect_semantics(self, raw: dict) -> dict:
        dets = {}
        for key, cam_yaw in (
            ("front", 0.0),
            ("left", math.pi / 2.0),
            ("right", -math.pi / 2.0),
        ):
            img = raw.get(key)
            if img is None:
                continue
            path = os.path.join(
                self.run_dir, "frames",
                f"{self.decision_idx:03d}_{key}_raw.jpg",
            )
            cv2.imwrite(path, img)
            query = urllib.parse.urlencode(
                {"image": path, "classes": "|".join(self.semantic_classes)}
            )
            try:
                with urllib.request.urlopen(
                    self.semantic_url + "?" + query, timeout=4.0
                ) as r:
                    payload = json.loads(r.read().decode())
            except Exception:
                continue
            key_dets = []
            for d in payload.get("detections", []):
                box = d.get("box") or [0, 0, 0, 0]
                hit = self._floor_hit(
                    (box[0] + box[2]) / 2.0, box[3], cam_yaw
                )
                out = dict(d)
                if hit is not None:
                    out["world"] = [hit[0], hit[1]]
                    self._add_semantic(
                        d["label"], hit[0], hit[1], d.get("score", 0.0)
                    )
                key_dets.append(out)
            dets[key] = key_dets
        self.last_dets = dets
        return dets

    def _semantic_objs(self) -> list[dict]:
        if self.pose is None or not self.semantic_map:
            return []
        rows = []
        for e in self.semantic_map:
            dx, dy = e["x"] - self.pose.x, e["y"] - self.pose.y
            dist = math.hypot(dx, dy)
            fwd = dx * math.cos(self.pose.yaw) + dy * math.sin(self.pose.yaw)
            right = dx * math.sin(self.pose.yaw) - dy * math.cos(self.pose.yaw)
            rows.append(
                {"label": e["label"], "fwd": fwd, "right": right,
                 "dist": dist, "score": e["score"]}
            )
        rows.sort(key=lambda r: r["dist"])
        return rows[:12]

    def _semantic_prompt(self) -> list[str]:
        if self.pose is None or not self.semantic_map:
            return []
        rows = []
        for e in self.semantic_map:
            dx, dy = e["x"] - self.pose.x, e["y"] - self.pose.y
            dist = math.hypot(dx, dy)
            rel_f = dx * math.cos(self.pose.yaw) + dy * math.sin(self.pose.yaw)
            rel_r = dx * math.sin(self.pose.yaw) - dy * math.cos(self.pose.yaw)
            rows.append(
                (dist, e["label"], e["x"], e["y"],
                 math.degrees(math.atan2(rel_r, rel_f)))
            )
        # The instruction's own nouns get priority: the old "10 nearest"
        # list was always full of nearby couches and hid the barstools the
        # subtask was looking for.
        instr = (self.instruction or "").lower()
        focus = [
            w for w in (
                "barstool", "stool", "bar counter", "counter", "bar",
                "fireplace", "couch", "sofa", "dining table", "table",
                "chair", "cabinet", "television",
            )
            if w in instr
        ]

        def prio(label: str) -> int:
            return 0 if any(w in label.lower() for w in focus) else 1

        rows.sort(key=lambda r: (prio(r[1]), r[0]))
        return [
            "%s at (%.2f, %.2f), %.1f m, bearing %+.0f deg"
            % (lab, x, y, dist, bearing)
            for dist, lab, x, y, bearing in rows[:15]
        ]

    # ---- rendering -----------------------------------------------------
    def _mark_explored(self, pose) -> None:
        """Raycast the observed area so walls occlude the explored mask."""
        ox, oy, res, nx, ny = self._spec
        floor = self.graph.floor
        n_rays = 360
        max_d = EXPLORE_RADIUS_M
        for k in range(n_rays):
            a = 2.0 * math.pi * k / n_rays
            ca, sa = math.cos(a), math.sin(a)
            d = 0.15
            while d <= max_d:
                x = pose.x + d * ca
                y = pose.y + d * sa
                i = int((x - ox) / res)
                j = int((y - oy) / res)
                if not (0 <= i < nx and 0 <= j < ny):
                    break
                if not floor[j, i]:
                    break
                self.explored[ny - 1 - j, i] = True
                d += res
        if self.start_pose is None:
            self.start_pose = (pose.x, pose.y)

    def _explored_at(self, x: float, y: float) -> bool:
        ox, oy, res, nx, ny = self._spec
        i = int((x - ox) / res)
        j = int((y - oy) / res)
        if 0 <= i < nx and 0 <= j < ny:
            return bool(self.explored[ny - 1 - j, i])
        return False

    def _bev_view(self):
        """Fit the image to the explored map extent (like the HSGM map)."""
        s = BEV_SIZE
        rows, cols = np.nonzero(self.explored)
        if rows.size == 0:
            yaw = self.pose.yaw
            return (
                self.pose.x + FORWARD_BIAS_M * math.cos(yaw),
                self.pose.y + FORWARD_BIAS_M * math.sin(yaw),
                s / (2.0 * BEV_HALF_M),
            )
        ox, oy, res, nx, ny = self._spec
        xs = ox + (cols.astype(np.float64) + 0.5) * res
        ys = oy + ((ny - 1 - rows).astype(np.float64) + 0.5) * res
        pad = 1.5
        minx, maxx = float(xs.min()) - pad, float(xs.max()) + pad
        miny, maxy = float(ys.min()) - pad, float(ys.max()) + pad
        w = max(1e-3, maxx - minx)
        h = max(1e-3, maxy - miny)
        scale = min(s / w, s / h)
        return (minx + maxx) / 2.0, (miny + maxy) / 2.0, scale

    def _bev_base(self) -> PILImage.Image:
        """Accumulated agent-centric map, rotated so heading points up.

        The robot sits below the image centre (forward bias, like HSGM) and
        only cells in the persistent explored mask are drawn; everything else
        is dark unknown, with a yellow explored/unknown frontier.
        """
        s = BEV_SIZE
        cx, cy, scale = self._bev_view()
        u, v = np.meshgrid(np.arange(s), np.arange(s))
        f = (s / 2.0 - v) / scale
        r = (u - s / 2.0) / scale
        yaw = self.pose.yaw
        wx = cx + f * math.cos(yaw) + r * math.sin(yaw)
        wy = cy + f * math.sin(yaw) - r * math.cos(yaw)
        ox, oy, res, nx, ny = self._spec
        i = np.clip(((wx - ox) / res).astype(np.int32), 0, nx - 1)
        j = np.clip(((wy - oy) / res).astype(np.int32), 0, ny - 1)
        rows = ny - 1 - j
        vals = self._map_arr[rows, i]
        expl = self.explored[rows, i]
        inside = (
            (wx >= ox) & (wx < ox + nx * res)
            & (wy >= oy) & (wy < oy + ny * res)
        )
        rgb = np.zeros((s, s, 3), dtype=np.uint8)
        rgb[:, :] = (20, 22, 24)                      # unexplored (dark)
        rgb[expl & (vals >= 240)] = (168, 172, 172)   # explored navigable
        rgb[expl & (vals < 100)] = (96, 102, 104)     # buffer
        rgb[expl & (vals >= 180) & (vals < 240)] = (10, 10, 10)  # obstacle
        rgb[~inside] = (14, 16, 18)
        free = expl & (vals >= 240)
        unk = ~expl
        front = np.zeros_like(free)
        front[1:, :] |= free[1:, :] & unk[:-1, :]
        front[:-1, :] |= free[:-1, :] & unk[1:, :]
        front[:, 1:] |= free[:, 1:] & unk[:, :-1]
        front[:, :-1] |= free[:, :-1] & unk[:, 1:]
        rgb[front] = (228, 200, 60)                   # explored frontier
        return PILImage.fromarray(rgb)

    def _bev_px(self, wx: float, wy: float) -> tuple[float, float]:
        s = BEV_SIZE
        cx, cy, scale = self._bev_view()
        yaw = self.pose.yaw
        dx, dy = wx - cx, wy - cy
        f = dx * math.cos(yaw) + dy * math.sin(yaw)
        r = dx * math.sin(yaw) - dy * math.cos(yaw)
        return s / 2.0 + r * scale, s / 2.0 - f * scale

    def render_bev(self, decision) -> str | None:
        if self.pose is None:
            return None
        img = self._bev_base()
        d = ImageDraw.Draw(img)
        s = BEV_SIZE
        if len(self.trail) > 1:
            pts = [self._bev_px(x, y) for x, y in self.trail]
            for k in range(0, len(pts) - 1, 2):
                d.line([pts[k], pts[k + 1]], fill=(235, 110, 100), width=2)
        acc = self.planner.acc
        acc_by_id = {n.id: n for n in acc.nodes}
        for a, b in acc.edges:
            na, nb = acc_by_id.get(a), acc_by_id.get(b)
            if not na or not nb:
                continue
            d.line([self._bev_px(na.x, na.y), self._bev_px(nb.x, nb.y)],
                   fill=(70, 86, 96), width=1)
        for n in acc.nodes:
            u, v = self._bev_px(n.x, n.y)
            if 0 <= u < s and 0 <= v < s:
                col = (220, 60, 60) if n.visited else (150, 170, 180)
                d.ellipse([u - 2, v - 2, u + 2, v + 2], fill=col)
        visited = list(self.planner.visited)
        for w in self.planner.last_waypoints:
            u, v = self._bev_px(w.x, w.y)
            if not (0 <= u < s and 0 <= v < s):
                continue
            seen = any(
                math.hypot(w.x - vx, w.y - vy) < 0.5 for vx, vy in visited
            )
            col = (220, 60, 60) if seen else (245, 200, 60)
            d.ellipse([u - 10, v - 10, u + 10, v + 10], fill=col,
                      outline=(20, 20, 20))
            d.text((u - 4, v - 6), str(w.id), fill=(10, 10, 10))
        for e in self.semantic_map:
            if not self._explored_at(e["x"], e["y"]):
                continue
            u, v = self._bev_px(e["x"], e["y"])
            if 8 <= u < s - 8 and 8 <= v < s - 8:
                d.text((u + 6, v - 16), e["label"], fill=(120, 220, 255))
        # Robot arrow pointing up (below centre due to the forward bias).
        rx, ry = self._bev_px(self.pose.x, self.pose.y)
        d.polygon([(rx, ry - 14), (rx - 9, ry + 9), (rx + 9, ry + 9)],
                  fill=(235, 40, 40))
        if self.start_pose is not None:
            sx, sy = self._bev_px(*self.start_pose)
            if 0 <= sx < s and 0 <= sy < s:
                d.ellipse([sx - 4, sy - 4, sx + 4, sy + 4],
                          outline=(245, 245, 245))
                d.text((sx + 6, sy - 12), "START", fill=(230, 230, 230))
        if self.planner.goal_xyz is not None:
            gx, gy = self._bev_px(*self.planner.goal_xyz)
            _, _, gscale = self._bev_view()
            gr = 3.0 * gscale
            d.ellipse([gx - gr, gy - gr, gx + gr, gy + gr],
                      outline=(239, 107, 90), width=2)
            d.text((gx + 4, gy - 6), "GOAL", fill=(239, 107, 90))
        # 1 m range ring (HSGM's blue arc) around the agent.
        rx, ry = self._bev_px(self.pose.x, self.pose.y)
        _, _, rscale = self._bev_view()
        rr = 1.0 * rscale
        d.ellipse([rx - rr, ry - rr, rx + rr, ry + rr],
                  outline=(70, 150, 255), width=2)
        d.text((s - 46, 60), "UP", fill=(220, 220, 220))
        d.polygon([(s - 36, 72), (s - 46, 88), (s - 26, 88)],
                  fill=(220, 220, 220))
        d.rectangle([8, s - 44, 470, s - 10], fill=(20, 22, 24))
        d.text((14, s - 40), "Top-Down Map (you face up)",
               fill=(240, 240, 240))
        d.text((14, s - 29),
               "gray=explored black=obstacle yellow=frontier dark=unknown",
               fill=(180, 180, 180))
        # Turn action markers on the map sides (HSGM draws L/R/B too).
        d.ellipse([6, s // 2 - 18, 42, s // 2 + 18], fill=(30, 32, 34),
                  outline=(230, 230, 230))
        d.text((18, s // 2 - 7), "L", fill=(240, 240, 240))
        d.ellipse([s - 42, s // 2 - 18, s - 6, s // 2 + 18], fill=(30, 32, 34),
                  outline=(230, 230, 230))
        d.text((s - 30, s // 2 - 7), "R", fill=(240, 240, 240))
        d.ellipse([s // 2 - 18, 6, s // 2 + 18, 42], fill=(30, 32, 34),
                  outline=(230, 230, 230))
        d.text((s // 2 - 6, 18), "B", fill=(240, 240, 240))
        path = os.path.join(
            self.run_dir, "frames", f"{self.decision_idx:03d}_bev.jpg"
        )
        img.save(path, quality=90)
        return path

    def _project(self, wx, wy, cam_yaw: float):
        """World point -> (u, v) in the camera image (Gazebo convention)."""
        yaw = self.pose.yaw + cam_yaw
        cx = self.pose.x + CAM_X * math.cos(self.pose.yaw)
        cy = self.pose.y + CAM_X * math.sin(self.pose.yaw)
        dx, dy = wx - cx, wy - cy
        fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
        right = dx * math.sin(yaw) - dy * math.cos(yaw)
        up = 0.0 - CAM_Z
        if fwd <= 0.35:
            return None
        f = (CAM_W / 2.0) / math.tan(CAM_HFOV / 2.0)
        u = CAM_W / 2.0 + f * right / fwd
        v = CAM_H / 2.0 - f * up / fwd
        return u, v

    def annotate(self, img_bgr, cam_yaw: float, dets=None):
        img = PILImage.fromarray(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB))
        d = ImageDraw.Draw(img)
        for det in dets or []:
            box = det.get("box")
            if not box:
                continue
            x1, y1, x2, y2 = box
            d.rectangle([x1, y1, x2, y2], outline=(80, 220, 255), width=2)
            d.text((x1 + 2, max(0, y1 - 12)), det.get("label", ""),
                   fill=(80, 220, 255))
        for w in self.planner.last_waypoints:
            p = self._project(w.x, w.y, cam_yaw)
            if p is None:
                continue
            u, v = p
            if not (12 <= u <= CAM_W - 12 and 12 <= v <= CAM_H - 12):
                continue
            d.ellipse([u - 11, v - 11, u + 11, v + 11], fill=(245, 200, 60),
                      outline=(20, 20, 20))
            d.text((u - 4, v - 6), str(w.id), fill=(10, 10, 10))
        for label, (x, y) in (
            ("L", (46, CAM_H * 0.62)),
            ("R", (CAM_W - 46, CAM_H * 0.62)),
            ("B", (CAM_W / 2.0, 34)),
        ):
            d.ellipse([x - 16, y - 16, x + 16, y + 16], fill=(30, 32, 34),
                      outline=(230, 230, 230))
            d.text((x - 4, y - 6), label, fill=(240, 240, 240))
        return cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)

    def save_frames(self, raw: dict, dets: dict) -> list[str]:
        paths = []
        for key, cam_yaw in (
            ("front", 0.0),
            ("left", math.pi / 2.0),
            ("right", -math.pi / 2.0),
        ):
            img = raw.get(key)
            if img is None:
                continue
            # HSGM: candidate numbers/L-R-B only on the front view; the
            # side views get a plain "Left View"/"Right View" label.
            if key == "front":
                out = self.annotate(img, cam_yaw, dets.get(key))
            else:
                out = self._label_view(
                    img, "Left View" if key == "left" else "Right View"
                )
            path = os.path.join(
                self.run_dir, "frames", f"{self.decision_idx:03d}_{key}.jpg"
            )
            cv2.imwrite(path, out)
            raw_path = os.path.join(
                self.run_dir, "frames",
                f"{self.decision_idx:03d}_{key}_raw.jpg",
            )
            if not os.path.exists(raw_path):
                cv2.imwrite(raw_path, img)
            paths.append(path)
        return paths

    @staticmethod
    def _label_view(img, text: str):
        out = img.copy()
        cv2.putText(out, text, (max(8, out.shape[1] - 170), 34),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2,
                    cv2.LINE_AA)
        return out

    # ---- execution -----------------------------------------------------
    def _clamp_to_free(self, x: float, y: float) -> tuple[float, float]:
        spec = self.graph.spec

        def free(px: float, py: float) -> bool:
            i, j = spec.world_to_cell(px, py)
            return spec.in_bounds(i, j) and bool(self.graph.floor[j, i])

        if free(x, y):
            return x, y
        d = math.hypot(x - self.pose.x, y - self.pose.y)
        if d < 1e-6:
            return x, y
        for step in range(1, 25):
            t = step * 0.05
            nx = x + (self.pose.x - x) / d * t
            ny = y + (self.pose.y - y) / d * t
            if free(nx, ny):
                self.get_logger().warn(
                    "goal outside free space; clamped %.2f m toward robot" % t
                )
                return nx, ny
        return x, y

    def send_goal(self, decision) -> None:
        x, y, _ = decision.target_xyz
        x, y = self._clamp_to_free(x, y)
        yaw = math.atan2(y - self.pose.y, x - self.pose.x)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.active = "nav"
        self.navigating = True
        self.pending_target = decision.waypoint_id
        self.pending_xyz = (float(x), float(y))
        self.nav_start = time.time()
        self.nav_move_ref = (self.pose.x, self.pose.y)
        self.nav_move_t = time.time()
        self.goal_handle = None
        self.publish_status("navigating", waypoint_id=decision.waypoint_id)
        self.nav_client.send_goal_async(goal).add_done_callback(
            self.on_goal_response
        )

    def send_turn(self, turn: str) -> None:
        angle = {"L": math.pi / 2.0, "R": -math.pi / 2.0,
                 "B": math.pi}.get(turn)
        if angle is None:
            return
        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        self.active = "spin"
        self.navigating = True
        self.pending_turn = turn
        self.nav_start = time.time()
        self.nav_move_ref = (self.pose.x, self.pose.y)
        self.nav_move_t = time.time()
        self.spin_handle = None
        self.publish_status("turning", turn=turn)
        self.spin_client.send_goal_async(goal).add_done_callback(
            self.on_spin_response
        )

    def on_goal_response(self, future) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            self.navigating = False
            self.planner.on_nav_result(False, f"goal_error:{exc}")
            return
        if not handle.accepted:
            self.navigating = False
            self.planner.on_nav_result(False, "goal_rejected")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_spin_response(self, future) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            self.navigating = False
            self.planner.on_turn_result(self.pending_turn or "?", False)
            return
        if not handle.accepted:
            self.navigating = False
            self.planner.on_turn_result(self.pending_turn or "?", False)
            return
        self.spin_handle = handle
        handle.get_result_async().add_done_callback(self.on_spin_result)

    def on_result(self, future) -> None:
        self.goal_handle = None
        try:
            result = future.result()
            ok = result.status == GoalStatus.STATUS_SUCCEEDED
            reason = "succeeded" if ok else f"nav_status_{result.status}"
        except Exception as exc:
            ok = False
            reason = f"result_error:{exc}"
        if ok and self.last_plan is not None:
            path = os.path.join(
                self.run_dir, "nav_paths", f"{self.decision_idx:03d}.json"
            )
            with open(path, "w") as f:
                json.dump(
                    {
                        "poses": [
                            {"x": p.pose.position.x, "y": p.pose.position.y}
                            for p in self.last_plan.poses
                        ]
                    },
                    f,
                )
        # Guard against inconsistent BT/action results: trust the robot pose.
        if self.pose is not None and self.pending_xyz is not None:
            dist = math.hypot(
                self.pose.x - self.pending_xyz[0],
                self.pose.y - self.pending_xyz[1],
            )
            if dist <= 0.45:
                ok, reason = True, f"pose_within_{dist:.2f}m"
            elif ok and dist > 0.8:
                ok, reason = False, f"result_success_but_far_{dist:.2f}m"
        self.pending_xyz = None
        self.planner.on_nav_result(ok, reason)
        self.navigating = False
        self.publish_status("nav_result", ok=ok, reason=reason)

    def on_spin_result(self, future) -> None:
        self.spin_handle = None
        try:
            ok = future.result().status == GoalStatus.STATUS_SUCCEEDED
        except Exception:
            ok = False
        self.planner.on_turn_result(self.pending_turn or "?", ok)
        self.navigating = False
        self.pending_turn = None
        self.publish_status("turn_result", ok=ok)

    # ---- main loop -----------------------------------------------------
    def finish(self, outcome: str) -> None:
        self.done = True
        self.write_meta()
        self.publish_status("done" if outcome == "success_stop" else "failed")

    def _recover_stall(self, why: str) -> None:
        if self.active == "nav" and self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
        elif self.active == "spin" and self.spin_handle is not None:
            try:
                self.spin_handle.cancel_goal_async()
            except Exception:
                pass
        for client in (self.clear_local, self.clear_global):
            if client.service_is_ready():
                client.call_async(Empty.Request())
        self._backup()
        was_nav = self.active == "nav"
        self.navigating = False
        self.goal_handle = None
        self.spin_handle = None
        self.pending_xyz = None
        if was_nav:
            self.planner.on_nav_result(False, "stalled")
        else:
            self.planner.on_turn_result(self.pending_turn or "?", False)
        self.publish_status("nav_stalled", waypoint_id=self.pending_target)
        self.get_logger().warn("nav watchdog: %s; cleared costmaps and backing up" % why)

    def _backup(self) -> None:
        if self.backup_active or not self.backup_client.server_is_ready():
            return
        self.backup_active = True
        goal = BackUp.Goal()
        goal.target.x = -0.35
        goal.speed = 0.1
        goal.time_allowance.sec = 8
        fut = self.backup_client.send_goal_async(goal)
        fut.add_done_callback(self._on_backup_sent)

    def _on_backup_sent(self, future) -> None:
        handle = future.result()
        if handle is None or not handle.accepted:
            self.backup_active = False
            return
        handle.get_result_async().add_done_callback(self._on_backup_done)

    def _on_backup_done(self, _future) -> None:
        self.backup_active = False

    def tick(self) -> None:
        if self.done:
            return
        if not self.started:
            if not self.instruction or self.pose is None or self.images["front"] is None:
                return
            if not self.nav_client.wait_for_server(timeout_sec=0.0):
                return
            self.planner.start(self.instruction, self.pose)
            self.started = True
            self.write_meta()
            self.publish_status("planning")
            return
        if self.navigating:
            if (self.active == "nav" and self.nav_move_ref is not None
                    and self.pose is not None):
                moved = math.hypot(
                    self.pose.x - self.nav_move_ref[0],
                    self.pose.y - self.nav_move_ref[1],
                )
                if moved > 0.1:
                    self.nav_move_ref = (self.pose.x, self.pose.y)
                    self.nav_move_t = time.time()
                elif (self.nav_move_t
                      and time.time() - self.nav_move_t > 15.0):
                    self._recover_stall(
                        "no movement for %.0f s"
                        % (time.time() - self.nav_move_t)
                    )
                    return
            if self.nav_start and time.time() - self.nav_start > self.max_node_nav_s:
                if self.active == "nav" and self.goal_handle is not None:
                    try:
                        self.goal_handle.cancel_goal_async()
                    except Exception:
                        pass
                elif self.active == "spin" and self.spin_handle is not None:
                    try:
                        self.spin_handle.cancel_goal_async()
                    except Exception:
                        pass
                self.navigating = False
                self.goal_handle = None
                self.spin_handle = None
                self.pending_xyz = None
                if self.active == "nav":
                    self.planner.on_nav_result(False, "nav_timeout")
                else:
                    self.planner.on_turn_result(self.pending_turn or "?", False)
                self.publish_status("nav_timeout", waypoint_id=self.pending_target)
            return
        st = self.planner.status()
        if st["outcome"] in ("success_stop", "failed", "timeout"):
            self.finish(st["outcome"])
            return
        now = time.time()
        if now - self.last_decide < 1.0:
            return
        self.last_decide = now
        self._mark_explored(self.pose)
        self.planner.preview_waypoints(self.pose)
        raw = self._raw_frames()
        dets = self._detect_semantics(raw)
        frames = self.save_frames(raw, dets)
        if self.vlnce_views:
            # Reference node-graph interface: 3 raw RGB views + JSON graph,
            # no BEV image.
            self.planner.include_map = False
            self.planner.semantic_objs = self._semantic_objs()
        else:
            self.planner.include_map = True
            self.planner.semantic_objs = []
        self.planner.semantic_notes = self._semantic_prompt()
        bev = self.render_bev(None)
        if bev and not self.vlnce_views:
            frames.append(bev)
        decision = self.planner.decide(
            self.pose,
            frames[0] if frames else None,
            image_paths=frames or None,
        )
        self.log_decision(decision)
        self.decision_idx += 1
        if decision.action == "goto":
            self.publish_status("decided", waypoint_id=decision.waypoint_id)
            self.send_goal(decision)
        elif decision.action == "turn":
            self.send_turn(decision.turn or "B")
        elif decision.action == "subgoal":
            self.publish_status("subgoal_done",
                                subgoal_index=decision.subgoal_index)
        elif decision.action == "stop":
            self.finish("success_stop")
        else:
            self.publish_status("failed", reason=decision.reason)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
