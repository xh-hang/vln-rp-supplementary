"""Write odom.csv and evaluate the run against the episode goal (eval only)."""

from __future__ import annotations

import json
import math
import os
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

_REPO = os.environ.get(
    "NAVCORE_ROOT", os.path.expanduser("~/workspace/matterport3D2world")
)
if _REPO not in sys.path:
    sys.path.insert(0, _REPO)

from navcore.metrics import (  # noqa: E402
    final_distance,
    max_speed,
    path_length,
    success_flags,
)
from navcore.models import Pose2D  # noqa: E402


def _yaw_from_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class StatusNode(Node):
    def __init__(self):
        super().__init__("nav_status_node")
        self.declare_parameter("run_dir", "/tmp/go2_llm_nav_run")
        self.declare_parameter("goal_json", "")
        self.run_dir = str(self.get_parameter("run_dir").value)
        os.makedirs(self.run_dir, exist_ok=True)
        self.odom_file = open(os.path.join(self.run_dir, "odom.csv"), "w")
        self.odom_file.write("t,x,y,yaw\n")
        self.t0 = time.time()
        self.samples: list[tuple[float, Pose2D]] = []
        self.last = None
        self.written = False
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(String, "/nav_status", self.on_status, 10)
        self.create_timer(0.1, self.flush)

    def on_odom(self, msg: Odometry) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0:
            stamp = time.time()
        p = msg.pose.pose.position
        pose = Pose2D(p.x, p.y, _yaw_from_quat(msg.pose.pose.orientation))
        self.last = (stamp, pose)

    def flush(self) -> None:
        if self.last is None or self.odom_file.closed:
            return
        t, p = self.last
        self.odom_file.write(f"{t:.3f},{p.x:.4f},{p.y:.4f},{p.yaw:.4f}\n")
        self.odom_file.flush()
        if not self.samples or self.samples[-1][0] != t:
            self.samples.append((t, p))

    def on_status(self, msg: String) -> None:
        try:
            status = json.loads(msg.data)
        except Exception:
            return
        if status.get("state") not in ("done", "failed") or self.written:
            return
        self.written = True
        self.flush()
        goal = None
        goal_json = str(self.get_parameter("goal_json").value)
        if goal_json and os.path.exists(goal_json):
            try:
                goal = json.load(open(goal_json))
            except Exception:
                goal = None
        poses = [p for _, p in self.samples]
        dist = None
        if goal and poses:
            gx, gy, gz = goal["goal_xyz"]
            dist = final_distance(poses[-1], (gx, gy, gz))
        stopped = status.get("state") == "done" and status.get(
            "outcome"
        ) == "success_stop"
        flags = success_flags(dist, stopped) if dist is not None else {
            "r2r_success": False,
            "strict_success": False,
        }
        metrics = {
            "episode_id": goal.get("episode_id") if goal else None,
            "outcome": status.get("outcome"),
            "stopped": stopped,
            "final_dist_m": dist,
            "r2r_success": flags["r2r_success"],
            "strict_success": flags["strict_success"],
            "path_length_m": path_length(poses) if poses else None,
            "max_speed_mps": max_speed(self.samples) if self.samples else None,
            "wall_s": round(time.time() - self.t0, 2),
            "decisions": status.get("decisions"),
        }
        with open(os.path.join(self.run_dir, "metrics.json"), "w") as f:
            json.dump(metrics, f, indent=2)
        self.get_logger().info(f"metrics: {metrics}")
        self.odom_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = StatusNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
