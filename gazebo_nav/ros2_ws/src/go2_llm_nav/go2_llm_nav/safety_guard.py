"""Safety guard: clear stale/phantom costmap obstacles when the robot wedges.

The offline map under-represents some furniture and the 2D lidar occasionally
reports a very close return. When that happens the DWB controller can report
"No valid trajectories" and the robot creeps in place. This node watches the
scan and odometry and clears both costmaps (which re-subscribes the static
map and drops stale marks) when:

  * the nearest scan return stays below a small clearance for a while, or
  * the robot is commanded to drive but odometry shows no translation.

It never publishes cmd_vel, so it cannot fight Nav2's controller.
"""

from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import BackUp
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty


class SafetyGuard(Node):
    def __init__(self) -> None:
        super().__init__("nav_safety_guard")
        self.declare_parameter("min_clearance", 0.15)
        self.declare_parameter("close_time_s", 2.5)
        self.declare_parameter("stuck_time_s", 12.0)
        self.declare_parameter("clear_cooldown_s", 8.0)
        self.min_clearance = float(
            self.get_parameter("min_clearance").value
        )
        self.close_time = float(self.get_parameter("close_time_s").value)
        self.stuck_time = float(self.get_parameter("stuck_time_s").value)
        self.cooldown = float(
            self.get_parameter("clear_cooldown_s").value
        )

        self.min_range = None
        self.cmd_vx = 0.0
        self.pose = None
        self.close_since = None
        self.ref_pose = None
        self.ref_t = None
        self.last_clear = 0.0

        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.clear_local = self.create_client(
            Empty, "/local_costmap/clear_entirely_local_costmap"
        )
        self.clear_global = self.create_client(
            Empty, "/global_costmap/clear_entirely_global_costmap"
        )
        self.backup_client = ActionClient(self, BackUp, "/backup")
        self.costmap = None
        self.lethal_since = None
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self.on_costmap, qos
        )
        self.backup_active = False
        self.create_timer(0.5, self.tick)
        self.get_logger().info(
            "safety guard: clearance %.2f m, stuck %.1f s"
            % (self.min_clearance, self.stuck_time)
        )

    def on_scan(self, msg: LaserScan) -> None:
        best = None
        for r in msg.ranges:
            if not math.isfinite(r) or r < 0.05 or r > msg.range_max:
                continue
            if best is None or r < best:
                best = r
        self.min_range = best

    def on_cmd(self, msg: Twist) -> None:
        self.cmd_vx = msg.linear.x

    def on_costmap(self, msg: OccupancyGrid) -> None:
        self.costmap = msg

    def _in_lethal(self) -> bool:
        if self.costmap is None or self.pose is None:
            return False
        info = self.costmap.info
        i = int((self.pose[0] - info.origin.position.x) / info.resolution)
        j = int((self.pose[1] - info.origin.position.y) / info.resolution)
        if not (0 <= i < info.width and 0 <= j < info.height):
            return False
        return int(self.costmap.data[j * info.width + i]) >= 99

    def on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)

    def _backup(self) -> None:
        if self.backup_active or not self.backup_client.server_is_ready():
            return
        self.backup_active = True
        goal = BackUp.Goal()
        goal.target.x = -0.35
        goal.target.y = 0.0
        goal.target.z = 0.0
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
        self.get_logger().warn("backup recovery finished")

    def _clear(self, why: str) -> None:
        now = time.time()
        if now - self.last_clear < self.cooldown:
            return
        self.last_clear = now
        self.close_since = None
        self.get_logger().warn("clearing costmaps: %s" % why)
        for client in (self.clear_local, self.clear_global):
            if client.service_is_ready():
                client.call_async(Empty.Request())

    def tick(self) -> None:
        now = time.time()
        if self.min_range is not None and self.min_range < self.min_clearance:
            if self.close_since is None:
                self.close_since = now
            elif now - self.close_since > self.close_time:
                self._clear("obstacle at %.2f m" % self.min_range)
        else:
            self.close_since = None

        if self.pose is None:
            return
        # A pose sitting in the static map's lethal space makes the global
        # planner abort ("Starting point in lethal space") and the robot
        # never moves; back out of the wall/void immediately.
        if self._in_lethal():
            if self.lethal_since is None:
                self.lethal_since = now
            elif now - self.lethal_since > 1.0:
                self._clear("robot pose in lethal costmap")
                self._backup()
                self.lethal_since = None
        else:
            self.lethal_since = None
        if self.ref_pose is None:
            self.ref_pose = self.pose
            self.ref_t = now
            return
        moved = math.hypot(
            self.pose[0] - self.ref_pose[0], self.pose[1] - self.ref_pose[1]
        )
        if moved > 0.05:
            self.ref_pose = self.pose
            self.ref_t = now
            return
        if (
            abs(self.cmd_vx) > 0.05
            and now - self.ref_t > self.stuck_time
        ):
            if moved < 0.04:
                self._clear("commanded %.2f m/s but moved %.2f m"
                            % (self.cmd_vx, moved))
                self._backup()
            self.ref_pose = self.pose
            self.ref_t = now
        elif abs(self.cmd_vx) <= 0.02 and now - self.ref_t > self.stuck_time:
            self.ref_pose = self.pose
            self.ref_t = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyGuard()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
