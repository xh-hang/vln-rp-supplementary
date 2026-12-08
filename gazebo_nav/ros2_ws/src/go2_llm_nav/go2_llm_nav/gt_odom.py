"""Publish world-frame ground-truth odometry and odom->base_footprint TF."""

from __future__ import annotations

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class GtOdom(Node):
    def __init__(self):
        super().__init__("gt_odom")
        self.declare_parameter("model_name", "probe")
        self.pub = self.create_publisher(Odometry, "odom", 10)
        self.br = TransformBroadcaster(self)
        self.create_subscription(
            ModelStates, "/model_states", self.on_states, 10
        )

    def on_states(self, msg: ModelStates) -> None:
        model = str(self.get_parameter("model_name").value)
        if model not in msg.name:
            return
        idx = msg.name.index(model)
        pose = msg.pose[idx]
        twist = msg.twist[idx]
        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"
        odom.pose.pose = pose
        odom.twist.twist = twist
        self.pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_footprint"
        tf.transform.translation.x = pose.position.x
        tf.transform.translation.y = pose.position.y
        tf.transform.translation.z = pose.position.z
        tf.transform.rotation = pose.orientation
        self.br.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = GtOdom()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
