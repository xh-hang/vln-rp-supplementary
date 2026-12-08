"""Publish the offline Nav2 map on /map without nav2_map_server.

The map_server's lifecycle activation is unreliable on this host (Fast DDS
change_state timeouts), so the global costmap never received a map and planned
through unknown space. This node loads the PGM/YAML directly and publishes the
OccupancyGrid on a transient-local /map at 1 Hz (and periodically, so late
subscribers also get it).
"""

from __future__ import annotations

import os

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


class StaticMapPublisher(Node):
    def __init__(self) -> None:
        super().__init__("static_map_publisher")
        self.declare_parameter("map_yaml", "")
        yaml_path = str(self.get_parameter("map_yaml").value)
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        pgm = os.path.join(os.path.dirname(yaml_path), meta["image"])
        arr = np.array(Image.open(pgm).convert("L"))
        # OccupancyGrid row 0 is the minimum y; the PGM row 0 is the max y.
        arr = np.flipud(arr)
        data = np.full(arr.shape, -1, dtype=np.int8)   # 205 buffer -> unknown
        data[arr >= 240] = 0                            # 254 free
        data[arr < 100] = 100                           # 0 occupied

        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.info.resolution = float(meta["resolution"])
        msg.info.width = int(arr.shape[1])
        msg.info.height = int(arr.shape[0])
        msg.info.origin.position.x = float(meta["origin"][0])
        msg.info.origin.position.y = float(meta["origin"][1])
        msg.info.origin.orientation.w = 1.0
        msg.data = data.ravel().tolist()
        self.msg = msg
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(OccupancyGrid, "/map", qos)
        self.create_timer(1.0, self.publish)
        self.publish()
        self.get_logger().info(
            "static map %dx%d @ %.3f from %s"
            % (msg.info.width, msg.info.height, msg.info.resolution, pgm)
        )

    def publish(self) -> None:
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StaticMapPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
