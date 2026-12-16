#!/usr/bin/env python3
"""Drive and verify JSFarm Rover movement inside the Pluckatron Jasmine Farm Gazebo world."""

import math
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class RoverMovementTester(Node):
    def __init__(self) -> None:
        super().__init__("jsfarm_rover_movement_tester")
        self._cmd_pub = self.create_publisher(TwistStamped, "/platform/cmd_vel", 10)
        self.create_subscription(Odometry, "/platform/odom", self._on_odom, 10)
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.latest_odom: Odometry | None = None
        self.latest_js: JointState | None = None

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def _on_js(self, msg: JointState) -> None:
        self.latest_js = msg

    def wait_ready(self, timeout_s: float = 30.0) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_odom is not None and self.latest_js is not None:
                return True
        return False

    def drive_segment(self, vx: float, wz: float, duration_s: float, label: str) -> None:
        self.get_logger().info(f"[{label}] Sending vx={vx:+.2f} m/s, wz={wz:+.2f} rad/s for {duration_s:.1f}s")
        t0 = time.time()
        while time.time() - t0 < duration_s:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x = float(vx)
            msg.twist.angular.z = float(wz)
            self._cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

    def stop(self, duration_s: float = 0.8) -> None:
        self.drive_segment(0.0, 0.0, duration_s, "STOP")

    def snapshot(self) -> tuple[float, float, float, dict[str, float]]:
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.05)
        assert self.latest_odom is not None
        p = self.latest_odom.pose.pose.position
        yaw = quat_to_yaw(self.latest_odom.pose.pose.orientation)
        wheels = {}
        if self.latest_js is not None:
            for n, val in zip(self.latest_js.name, self.latest_js.position):
                wheels[n] = float(val)
        return float(p.x), float(p.y), float(yaw), wheels


def main() -> int:
    rclpy.init()
    node = RoverMovementTester()
    try:
        if not node.wait_ready(timeout_s=35.0):
            node.get_logger().error("Timed out waiting for /platform/odom and /joint_states")
            return 1

        x0, y0, yaw0, w0 = node.snapshot()
        print(f"START_ODOM: x={x0:+.3f}, y={y0:+.3f}, yaw={math.degrees(yaw0):+.1f} deg, wheels={ {k: round(v,2) for k,v in w0.items()} }", flush=True)

        node.drive_segment(0.65, 0.0, 5.0, "FORWARD_BETWEEN_COLUMNS")
        node.stop(0.6)
        x1, y1, yaw1, w1 = node.snapshot()
        d_fwd = math.hypot(x1 - x0, y1 - y0)
        print(f"AFTER_FWD: x={x1:+.3f}, y={y1:+.3f}, yaw={math.degrees(yaw1):+.1f} deg, dist={d_fwd:.3f}m", flush=True)

        node.drive_segment(-0.55, 0.0, 3.0, "REVERSE_IN_CORRIDOR")
        node.stop(0.6)
        x2, y2, yaw2, w2 = node.snapshot()
        d_rev = math.hypot(x2 - x1, y2 - y1)
        print(f"AFTER_REV: x={x2:+.3f}, y={y2:+.3f}, yaw={math.degrees(yaw2):+.1f} deg, dist={d_rev:.3f}m", flush=True)

        node.drive_segment(0.0, 0.90, 3.0, "TURN_CCW_IN_CORRIDOR")
        node.stop(0.6)
        x3, y3, yaw3, w3 = node.snapshot()
        dyaw = math.degrees(wrap_angle(yaw3 - yaw2))
        print(f"AFTER_TURN: x={x3:+.3f}, y={y3:+.3f}, yaw={math.degrees(yaw3):+.1f} deg, delta_yaw={dyaw:+.1f} deg", flush=True)

        node.drive_segment(0.0, -0.90, 3.0, "TURN_CW_REALIGN")
        node.stop(0.8)
        x4, y4, yaw4, w4 = node.snapshot()
        dyaw2 = math.degrees(wrap_angle(yaw4 - yaw3))
        print(f"AFTER_REALIGN: x={x4:+.3f}, y={y4:+.3f}, yaw={math.degrees(yaw4):+.1f} deg, delta_yaw2={dyaw2:+.1f} deg, wheels={ {k: round(v,2) for k,v in w4.items()} }", flush=True)

        ok = (d_fwd > 1.2) and (d_rev > 0.6) and (abs(dyaw) > 35.0) and (abs(dyaw2) > 35.0)
        print(f"MOVEMENT_VERIFIED={ok}", flush=True)
        return 0 if ok else 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
