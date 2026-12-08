"""Publish a dynamic map->odom transform on /tf.

The static_transform_publisher's /tf_static (transient local) was not being
delivered under the current Fast DDS setup, leaving the global costmap stuck
waiting for the map frame. Dynamic /tf uses the default volatile QoS, which
is delivered normally, so broadcast the identity map->odom here instead.
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class TfMapOdom(Node):
    def __init__(self) -> None:
        super().__init__("tf_map_odom")
        self.broadcaster = TransformBroadcaster(self)
        self.transform = TransformStamped()
        self.transform.header.frame_id = "map"
        self.transform.child_frame_id = "odom"
        self.transform.transform.rotation.w = 1.0
        # robot_state_publisher's fixed joints go out on /tf_static, which is
        # not delivered in this environment; the costmaps then drop every
        # scan (lidar_link has no transform). Broadcast the lidar offset on
        # the normal /tf alongside map->odom.
        self.lidar = TransformStamped()
        self.lidar.header.frame_id = "base_footprint"
        self.lidar.child_frame_id = "lidar_link"
        self.lidar.transform.translation.x = 0.15
        self.lidar.transform.translation.z = 0.50
        self.lidar.transform.rotation.w = 1.0
        self.create_timer(0.1, self.publish)

    def publish(self) -> None:
        stamp = self.get_clock().now().to_msg()
        self.transform.header.stamp = stamp
        self.lidar.header.stamp = stamp
        self.broadcaster.sendTransform(self.transform)
        self.broadcaster.sendTransform(self.lidar)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TfMapOdom()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
