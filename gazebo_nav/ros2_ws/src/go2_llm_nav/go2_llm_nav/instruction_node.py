"""Publish the launch instruction once to /nav_instruction."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class InstructionNode(Node):
    def __init__(self):
        super().__init__("instruction_node")
        self.declare_parameter("instruction", "")
        self.pub = self.create_publisher(String, "/nav_instruction", 10)
        self.sent = False
        self.create_timer(1.0, self.tick)

    def tick(self):
        if self.sent:
            return
        text = str(self.get_parameter("instruction").value).strip()
        if not text:
            return
        self.pub.publish(String(data=text))
        self.sent = True
        self.get_logger().info(f"published instruction: {text[:80]}")


def main(args=None):
    rclpy.init(args=args)
    node = InstructionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
