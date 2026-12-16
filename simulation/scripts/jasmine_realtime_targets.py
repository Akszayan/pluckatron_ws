#!/usr/bin/env python3
"""Publishes realtime Gazebo bud/flower stem poses & targets onto ROS 2 topics."""

import json
import math
import threading

import gz.msgs10.pose_v_pb2 as pose_v_pb2
import gz.transport13 as gz_transport
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from std_msgs.msg import String


SHOULDER_WORLD = np.array([0.0, -0.21, 0.81])


def quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def rot_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)


class JasmineRealtimeTargets(Node):
    """Bridges live Gazebo Pose_V bud/flower stem poses into ROS 2 topics at 15 Hz."""

    def __init__(self):
        super().__init__("jasmine_realtime_targets")
        self._json_pub = self.create_publisher(String, "/jasmine_plant/realtime_targets", 10)
        self._pose_pub = self.create_publisher(PoseArray, "/jasmine_plant/bud_targets", 10)
        self.create_subscription(String, "/jasmine_plant/detached_events", self._on_detach, 20)

        self._lock = threading.Lock()
        self._detached = set()
        self._targets = {}

        self._gz_node = gz_transport.Node()
        self._gz_node.subscribe(
            pose_v_pb2.Pose_V,
            "/world/jasmine_plucking_world/pose/info",
            self._on_gz_poses,
        )
        self.create_timer(
            1.0 / 15.0,
            self._publish_realtime,
            clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.SYSTEM_TIME),
        )
        self.get_logger().info("Publishing realtime bud/flower stem poses on /jasmine_plant/realtime_targets and /jasmine_plant/bud_targets")

    def _on_detach(self, msg: String):
        for tok in msg.data.replace('"', " ").replace(",", " ").replace(":", " ").split():
            if tok.startswith("bud_") or tok.startswith("flower_"):
                with self._lock:
                    self._detached.add(tok)

    def _on_gz_poses(self, msg):
        p_plant = np.array([0.0, 0.16, 0.751])
        R_plant = np.eye(3)
        for p in msg.pose:
            if p.name == "jasmine_plant":
                p_plant = np.array([p.position.x, p.position.y, p.position.z])
                R_plant = quat_to_rot(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                break

        updated = {}
        for p in msg.pose:
            name = p.name
            if (name.startswith("bud_") or name.startswith("flower_")) and name.endswith("_link") and not name.endswith("_anchor_link"):
                iid = name[:-5]
                itype = "bud" if name.startswith("bud_") else "flower"
                R_loc = quat_to_rot(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                pos_loc = np.array([p.position.x, p.position.y, p.position.z])
                # Pinch target sits right across the sepal calyx cup base (z_local = +0.0055m) so bud+sepals drop cleanly
                stem_loc = pos_loc + R_loc @ np.array([0.0, 0.0, 0.0055])
                head_loc = pos_loc + R_loc @ np.array([0.0, 0.0, 0.0143])
                stem_w = p_plant + R_plant @ stem_loc
                head_w = p_plant + R_plant @ head_loc
                R_w = R_plant @ R_loc
                stem_axis = R_w[:, 2]
                quat_w = rot_to_quat(R_w)
                updated[iid] = {
                    "id": iid,
                    "type": itype,
                    "stem_xyz": [round(float(v), 5) for v in stem_w],
                    "head_xyz": [round(float(v), 5) for v in head_w],
                    "stem_axis": [round(float(v), 4) for v in stem_axis],
                    "quat_xyzw": [round(float(v), 5) for v in quat_w],
                    "dist": round(float(np.linalg.norm(stem_w - SHOULDER_WORLD)), 4),
                }

        if updated:
            with self._lock:
                self._targets.update(updated)

    def _publish_realtime(self):
        with self._lock:
            if not self._targets:
                return
            detached_snapshot = sorted(self._detached)
            items = []
            pa = PoseArray()
            pa.header.frame_id = "world"
            pa.header.stamp = self.get_clock().now().to_msg()

            for iid in sorted(self._targets.keys()):
                entry = dict(self._targets[iid])
                attached = iid not in self._detached
                entry["attached"] = attached
                items.append(entry)
                if attached and entry["type"] == "bud":
                    pose = Pose()
                    pose.position.x, pose.position.y, pose.position.z = entry["stem_xyz"]
                    qx, qy, qz, qw = entry["quat_xyzw"]
                    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qx, qy, qz, qw
                    pa.poses.append(pose)

        out = String()
        out.data = json.dumps({
            "count": len(items),
            "detached": detached_snapshot,
            "targets": items,
        }, separators=(",", ":"))
        self._json_pub.publish(out)
        self._pose_pub.publish(pa)


def main():
    rclpy.init()
    node = JasmineRealtimeTargets()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
