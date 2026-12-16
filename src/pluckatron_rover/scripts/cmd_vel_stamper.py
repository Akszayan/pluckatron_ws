#!/usr/bin/env python3
"""Relay unstamped geometry_msgs/Twist on /cmd_vel to stamped TwistStamped on /platform/cmd_vel."""

from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node


class CmdVelStamper(Node):
    def __init__(self) -> None:
        super().__init__("cmd_vel_stamper")
        self._pub = self.create_publisher(TwistStamped, "/platform/cmd_vel", 10)
        self._sub = self.create_subscription(Twist, "/cmd_vel", self._on_twist, 10)

    def _on_twist(self, msg: Twist) -> None:
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "base_link"
        out.twist = msg
        self._pub.publish(out)


def main() -> None:
    rclpy.init()
    node = CmdVelStamper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
