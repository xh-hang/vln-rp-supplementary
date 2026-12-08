#!/usr/bin/env python3
"""Send a sequence of NavigateToPose goals to test basic Nav2 navigation.

Run on the rental server with ROS2 sourced and the same ROS_DOMAIN_ID as the
launch, e.g.:

  python3 scripts/manual_nav_test.py --out /tmp/basic_nav/goals.jsonl

Goals are (name, x, y, yaw); yaw None means face the travel direction.
"""

from __future__ import annotations

import argparse
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "unknown",
    GoalStatus.STATUS_ACCEPTED: "accepted",
    GoalStatus.STATUS_EXECUTING: "executing",
    GoalStatus.STATUS_CANCELING: "canceling",
    GoalStatus.STATUS_SUCCEEDED: "succeeded",
    GoalStatus.STATUS_CANCELED: "canceled",
    GoalStatus.STATUS_ABORTED: "aborted",
}

DEFAULT_GOALS = [
    ("n37_forward", 2.667, -2.975, None),
    ("n30_left", 1.867, -3.375, None),
    ("n28_right", 3.467, -3.775, None),
    ("n3_open_room", 1.967, -0.175, None),
    ("n68_room_north", 0.267, 2.225, None),
    ("n52_other_room", -2.933, -0.175, None),
]


def yaw_of_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class ManualTester(Node):
    def __init__(self) -> None:
        super().__init__("manual_nav_test")
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.pose = None
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

    def on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, yaw_of_quat(q))

    def wait(self, seconds: float) -> bool:
        deadline = time.time() + seconds
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.client.server_is_ready() and self.pose is not None:
                return True
        return self.client.server_is_ready() and self.pose is not None

    def send_with_retry(self, goal, name: str = "", wait_s: float = 60.0):
        """Nav2's action server exists before bt_navigator is active and
        rejects goals until activation; retry until the acceptance deadline."""
        deadline = time.time() + wait_s
        attempt = 0
        while time.time() < deadline:
            attempt += 1
            print("    send#%d %s t=%.2f" % (attempt, name, time.time()),
                  flush=True)
            future = self.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            handle = future.result()
            accepted = bool(handle and handle.accepted)
            print("    send#%d %s accepted=%s done=%s"
                  % (attempt, name, accepted, future.done()), flush=True)
            if accepted:
                return handle
            t = time.time()
            while time.time() - t < 2.0:
                rclpy.spin_once(self, timeout_sec=0.1)
        return None

    def run_goal(self, name, x, y, yaw, timeout_s) -> dict:
        rclpy.spin_once(self, timeout_sec=0.1)
        start = self.pose
        if yaw is None:
            if start is not None:
                yaw = math.atan2(y - start[1], x - start[0])
            else:
                yaw = 0.0
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        t0 = time.time()
        handle = self.send_with_retry(goal, name, wait_s=60.0)
        if handle is None:
            return {
                "name": name, "goal": [x, y, yaw], "status": "rejected",
                "elapsed_s": round(time.time() - t0, 2),
                "start": start, "end": self.pose,
                "dist_to_goal": None,
            }

        result_future = handle.get_result_async()
        last_log = 0.0
        status = "timeout"
        while time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.1)
            if result_future.done():
                status = STATUS_NAMES.get(
                    result_future.result().status, "unknown"
                )
                print("    result %s status=%s t=%.2f"
                      % (name, status, time.time() - t0), flush=True)
                break
            now = time.time()
            if now - last_log >= 5.0 and self.pose is not None:
                last_log = now
                d = math.hypot(self.pose[0] - x, self.pose[1] - y)
                print(
                    "  %-16s t=%5.1fs pose=(%.2f,%.2f) dist=%.2f"
                    % (name, now - t0, self.pose[0], self.pose[1], d),
                    flush=True,
                )
        if status == "timeout":
            try:
                handle.cancel_goal_async()
            except Exception:
                pass

        end = self.pose
        dist = None
        if end is not None:
            dist = math.hypot(end[0] - x, end[1] - y)
        return {
            "name": name,
            "goal": [round(x, 3), round(y, 3), round(yaw, 3)],
            "status": status,
            "elapsed_s": round(time.time() - t0, 2),
            "start": [round(v, 3) for v in start] if start else None,
            "end": [round(v, 3) for v in end] if end else None,
            "dist_to_goal": round(dist, 3) if dist is not None else None,
        }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--goals", default="")
    ap.add_argument("--goals-file", default="")
    ap.add_argument("--out", default="/tmp/basic_nav/goals.jsonl")
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--wait-server", type=float, default=60.0)
    ap.add_argument("--start-index", type=int, default=0)
    ap.add_argument("--only", default="")
    args = ap.parse_args()

    goals = list(DEFAULT_GOALS)
    if args.goals_file:
        goals = [
            (g["name"], g["x"], g["y"], g.get("yaw"))
            for g in json.load(open(args.goals_file))
        ]
    elif args.goals:
        goals = []
        for part in args.goals.split(";"):
            name, x, y = part.split(",")
            goals.append((name, float(x), float(y), None))
    if args.only:
        names = {s.strip() for s in args.only.split(",")}
        goals = [g for g in goals if g[0] in names]
    goals = goals[args.start_index:]

    rclpy.init()
    node = ManualTester()
    print("waiting for /navigate_to_pose ...", flush=True)
    if not node.wait(args.wait_server):
        print("action server not available", flush=True)
        rclpy.shutdown()
        raise SystemExit(1)
    print("server ready; %d goals" % len(goals), flush=True)

    results = []
    with open(args.out, "w") as f:
        for name, x, y, yaw in goals:
            print("goal %s -> (%.2f, %.2f)" % (name, x, y), flush=True)
            row = node.run_goal(name, x, y, yaw, args.timeout)
            results.append(row)
            print("  result: %s" % json.dumps(row), flush=True)
            f.write(json.dumps(row) + "\n")
            f.flush()
            # Let the BT settle after success/abort before the next goal.
            settle = time.time()
            while time.time() - settle < 1.5:
                rclpy.spin_once(node, timeout_sec=0.1)

    ok = sum(1 for r in results if r["status"] == "succeeded")
    print("SUMMARY %d/%d succeeded" % (ok, len(results)), flush=True)
    for r in results:
        print(
            "  %-16s %-10s %5.1fs dist=%s"
            % (
                r["name"],
                r["status"],
                r["elapsed_s"],
                r["dist_to_goal"],
            ),
            flush=True,
        )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
