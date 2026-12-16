#!/usr/bin/env python3
"""MoveIt 2 + realtime Gazebo bud plucking controller for ReBot Arm B601-RS."""

import argparse
import json
import math
import threading
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint


ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
GRIPPER_JOINTS = ["gripper_joint1", "gripper_joint2"]

READY_ARM = {
    "joint1": 0.0,
    "joint2": 0.50,
    "joint3": 1.00,
    "joint4": -0.50,
    "joint5": 0.0,
    "joint6": 0.0,
}

JOINT_LIMITS = {
    "joint1": (-2.75, 2.75),
    "joint2": (0.05, 3.05),
    "joint3": (0.05, 3.05),
    "joint4": (-1.52, 1.52),
    "joint5": (-1.52, 1.52),
    "joint6": (-3.05, 3.05),
}

BASE_XY = np.array([0.0, -0.30])
SHOULDER_WORLD = np.array([-0.0272, -0.2797, 0.895])


def _tf_mat(xyz, rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    R = (
        np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        @ np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        @ np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    )
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = xyz
    return M


def _rz(th: float) -> np.ndarray:
    c, s = math.cos(th), math.sin(th)
    M = np.eye(4)
    M[0, 0], M[0, 1], M[1, 0], M[1, 1] = c, -s, s, c
    return M


# Exact B601-RS kinematic chain (ReBot_Arm_RS.urdf + rebot_b601_rs_pluckatron.urdf.xacro)
_M_BASE = _tf_mat([0.0, -0.30, 0.75], [0.0, 0.0, 1.5708])
_J1 = _tf_mat([-0.00034283, -0.00098683, 0.075], [0.0, 0.0, 0.0])
_J2 = _tf_mat([0.020343, 0.027237, 0.07], [-1.5708, 0.0, 0.0])
_J3 = _tf_mat([-0.236, 0.0, 0.0], [0.0, 0.0, 0.0])
_J4 = _tf_mat([0.228, -0.072746, 0.0045], [0.0, 0.0, 0.0])
_J5 = _tf_mat([0.087, -0.048, -0.03075], [-1.5708, 0.0, 0.0])
_J6 = _tf_mat([0.0365, 0.0, 0.048], [0.0, 1.5708, 0.0])
_J_GRIP_END = _tf_mat([0.0, 0.0, 0.16621], [3.1416, -1.5708, 0.0])
_J_TCP = _tf_mat([-0.015, 0.0, 0.0], [0.0, 0.0, 0.0])


def fk_tcp_matrix(q6: np.ndarray) -> np.ndarray:
    """Return 4x4 world transform of gripper_tcp for [joint1..joint6]."""
    # Joint axes from ReBot_Arm_RS.urdf: joint1(-Z), joint2(+Z), joint3(-Z), joint4(-Z), joint5(-Z), joint6(-Z)
    return (
        _M_BASE
        @ _J1 @ _rz(-q6[0])
        @ _J2 @ _rz(q6[1])
        @ _J3 @ _rz(-q6[2])
        @ _J4 @ _rz(-q6[3])
        @ _J5 @ _rz(-q6[4])
        @ _J6 @ _rz(-q6[5])
        @ _J_GRIP_END
        @ _J_TCP
    )


def fk_jaw_left_dir(q_dict: dict[str, float]) -> np.ndarray:
    """Return world XY unit vector pointing toward gripper_left jaw (-Y_gripper_end)."""
    q6 = np.array([q_dict[j] for j in ARM_JOINTS], dtype=float)
    M = fk_tcp_matrix(q6)
    v = -M[:2, 1]
    n = float(np.linalg.norm(v))
    return (v / n) if n > 1e-6 else np.array([1.0, 0.0])


def _solve_ik_single(
    target_xyz: np.ndarray,
    q_seed: dict[str, float],
    pitch_z: float = 0.05,
) -> tuple[dict[str, float] | None, float]:
    q = np.array([q_seed[j] for j in ARM_JOINTS], dtype=float)
    ray = target_xyz[:2] - BASE_XY
    rn = float(np.linalg.norm(ray))
    u_xy = (ray / rn) if rn > 1e-3 else np.array([0.0, 1.0])
    # Point joint1 radially toward the target (+Y world corresponds to joint1 = 0)
    q[0] = float(np.clip(math.atan2(target_xyz[0], max(0.05, target_xyz[1] - BASE_XY[1])), *JOINT_LIMITS["joint1"]))

    u_fwd = np.array([u_xy[0], u_xy[1], pitch_z], dtype=float)
    u_fwd /= np.linalg.norm(u_fwd)
    bounds_lo = np.array([JOINT_LIMITS[j][0] for j in ARM_JOINTS])
    bounds_hi = np.array([JOINT_LIMITS[j][1] for j in ARM_JOINTS])
    eps = 1e-4

    def residual(qv: np.ndarray) -> np.ndarray:
        M = fk_tcp_matrix(qv)
        p = M[:3, 3]
        fwd = M[:3, 0]
        up = M[:3, 2]
        return np.array([
            target_xyz[0] - p[0],
            target_xyz[1] - p[1],
            target_xyz[2] - p[2],
            0.12 * (u_fwd[0] - fwd[0]),
            0.12 * (u_fwd[1] - fwd[1]),
            0.12 * (u_fwd[2] - fwd[2]),
            0.12 * (1.0 - up[2]),
        ])

    for _ in range(180):
        r0 = residual(q)
        if np.linalg.norm(r0[:3]) < 0.0005 and np.linalg.norm(r0[3:]) < 0.02:
            break
        J = np.zeros((7, 6))
        for i in range(6):
            qp = q.copy()
            qp[i] += eps
            J[:, i] = (r0 - residual(qp)) / eps
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(7), r0)
        q = np.clip(q + 0.65 * dq, bounds_lo, bounds_hi)

    p_final = fk_tcp_matrix(q)[:3, 3]
    dist_err = float(np.linalg.norm(target_xyz - p_final))
    if dist_err > 0.006:
        return None, dist_err
    return {jn: float(q[i]) for i, jn in enumerate(ARM_JOINTS)}, dist_err


def solve_arm_ik(target_xyz: np.ndarray, q_seed: dict[str, float] | None = None) -> dict[str, float] | None:
    """Multi-seed 6-DoF IK keeping parallel jaws upright and facing radially into the canopy."""
    reach_seed = {"joint1": 0.0, "joint2": 0.95, "joint3": 1.15, "joint4": -0.05, "joint5": 0.0, "joint6": 0.0}
    high_seed = {"joint1": 0.0, "joint2": 1.10, "joint3": 1.35, "joint4": -0.25, "joint5": 0.0, "joint6": 0.0}
    best = None
    best_err = 999.0
    for sd in (q_seed, READY_ARM, reach_seed, high_seed):
        if sd is None:
            continue
        sol, err = _solve_ik_single(target_xyz, sd)
        if sol is not None and err < best_err:
            best, best_err = sol, err
            if err < 0.0015:
                break
    return best


class RebotMoveItBudPlucker(Node):
    """Harvests jasmine buds with MoveIt 2 approach + direct servo insertion + pinch-cut."""

    def __init__(self, auto_run: bool = False):
        super().__init__("rebot_moveit_bud_plucker")
        self.declare_parameter("auto_run", auto_run)
        self._auto_run = bool(self.get_parameter("auto_run").value)

        self._move_client = ActionClient(self, MoveGroup, "/move_action")
        self._arm_traj_client = ActionClient(self, FollowJointTrajectory, "/rebotarm_controller/follow_joint_trajectory")
        self._grip_traj_client = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")

        self._status_pub = self.create_publisher(String, "/jasmine_pluck/status", 10)
        self._col_pub = self.create_publisher(CollisionObject, "/collision_object", 10)

        self.create_subscription(String, "/jasmine_pluck/trigger", self._on_trigger, 10)
        self.create_subscription(String, "/jasmine_plant/realtime_targets", self._on_realtime_targets, 10)
        self.create_subscription(String, "/jasmine_plant/pinch_state", self._on_pinch_state, 20)
        self.create_subscription(String, "/jasmine_plant/detached_events", self._on_detach, 20)
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)

        self._detached_ids: set[str] = set()
        self._latest_js: JointState | None = None
        self._busy = False
        self._pending_triggers: list[str] = []

        self._rt_lock = threading.Lock()
        self._bud_stems: dict[str, np.ndarray] = {}
        self._bud_heads: dict[str, np.ndarray] = {}
        self._all_stems: dict[str, np.ndarray] = {}
        self._last_pinch: dict[str, tuple[float, dict]] = {}

    def publish_status(self, text: str) -> None:
        self.get_logger().info(text)
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)

    def _on_trigger(self, msg: String) -> None:
        cmd = (msg.data or "auto").strip() or "auto"
        self.get_logger().info(f"Received /jasmine_pluck/trigger: '{cmd}'")
        self._pending_triggers.append(cmd)

    def _on_detach(self, msg: String) -> None:
        self.get_logger().info(f"[DETACH EVENT] {msg.data}")
        for tok in msg.data.replace('"', " ").replace(",", " ").replace(":", " ").split():
            if tok.startswith("bud_") or tok.startswith("flower_"):
                self._detached_ids.add(tok)

    def _on_pinch_state(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            with self._rt_lock:
                self._last_pinch[d["id"]] = (time.time(), d)
        except Exception:
            pass

    def _on_js(self, msg: JointState) -> None:
        self._latest_js = msg

    def _on_realtime_targets(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        for d_id in payload.get("detached", []):
            self._detached_ids.add(d_id)
        buds: dict[str, np.ndarray] = {}
        heads: dict[str, np.ndarray] = {}
        all_items: dict[str, np.ndarray] = {}
        for t in payload.get("targets", []):
            iid = t["id"]
            s_xyz = np.array(t["stem_xyz"], dtype=float)
            all_items[iid] = s_xyz
            if t.get("type") == "bud":
                buds[iid] = s_xyz
                heads[iid] = np.array(t["head_xyz"], dtype=float)
            if not t.get("attached", True):
                self._detached_ids.add(iid)
        with self._rt_lock:
            self._bud_stems = buds
            self._bud_heads = heads
            self._all_stems = all_items

    def _current_arm_dict(self) -> dict[str, float]:
        out = dict(READY_ARM)
        if self._latest_js is None:
            return out
        for n, p in zip(self._latest_js.name, self._latest_js.position):
            if n in out:
                out[n] = float(p)
        return out

    def publish_scene_obstacles(self) -> None:
        """Register work_table, planter_stand, and jasmine_pot in MoveIt PlanningScene."""
        obstacles = [
            ("work_table", SolidPrimitive.BOX, [1.10, 1.25, 0.75], [0.0, 0.0, 0.375]),
            ("planter_stand", SolidPrimitive.CYLINDER, [0.16, 0.105], [0.0, 0.16, 0.83]),
            ("jasmine_pot", SolidPrimitive.CYLINDER, [0.125, 0.078], [0.0, 0.16, 0.9735]),
        ]
        for obj_id, prim_type, dims, xyz in obstacles:
            co = CollisionObject()
            co.header.frame_id = "world"
            co.header.stamp = self.get_clock().now().to_msg()
            co.id = obj_id
            co.operation = CollisionObject.ADD
            sp = SolidPrimitive()
            sp.type = prim_type
            sp.dimensions = [float(v) for v in dims]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = [float(v) for v in xyz]
            pose.orientation.w = 1.0
            co.primitives.append(sp)
            co.primitive_poses.append(pose)
            self._col_pub.publish(co)

    def wait_ready(self, timeout_s: float = 40.0) -> None:
        self.publish_status("WAITING_FOR_MOVEIT_AND_REALTIME_TARGETS")
        if not self._move_client.wait_for_server(timeout_sec=timeout_s):
            raise RuntimeError("MoveIt /move_action server not available!")
        if not self._arm_traj_client.wait_for_server(timeout_sec=timeout_s):
            raise RuntimeError("/rebotarm_controller/follow_joint_trajectory not available!")
        if not self._grip_traj_client.wait_for_server(timeout_sec=timeout_s):
            raise RuntimeError("/gripper_controller/follow_joint_trajectory not available!")
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.1)
            with self._rt_lock:
                n = len(self._bud_stems)
            if n > 0 and self._latest_js is not None:
                self.publish_scene_obstacles()
                self.publish_status(f"READY: tracking {n} bud stems via ROS 2 realtime stream")
                return
        raise RuntimeError("Timed out waiting for /jasmine_plant/realtime_targets or /joint_states.")

    def get_stem_pos(self, item_id: str) -> np.ndarray | None:
        for _ in range(4):
            rclpy.spin_once(self, timeout_sec=0.04)
        with self._rt_lock:
            p = self._all_stems.get(item_id)
            return p.copy() if p is not None else None

    def get_recent_pinch(self, bud_id: str, window_s: float = 2.0) -> dict | None:
        rclpy.spin_once(self, timeout_sec=0.02)
        with self._rt_lock:
            rec = self._last_pinch.get(bud_id)
            if rec and (time.time() - rec[0]) <= window_s:
                return dict(rec[1])
            return None

    def pick_best_buds(self, count: int = 1, exclude: set[str] | None = None):
        with self._rt_lock:
            buds = {k: v.copy() for k, v in self._bud_stems.items()}
            others = {k: v.copy() for k, v in self._all_stems.items()}

        skip = set(self._detached_ids)
        if exclude:
            skip |= exclude

        cands = []
        for bid, pos in buds.items():
            if bid in skip:
                continue
            if pos[2] < 1.12 or pos[2] > 1.32 or pos[1] < -0.02 or pos[1] > 0.16:
                continue
            d = float(np.linalg.norm(pos - SHOULDER_WORLD))
            if not (0.25 <= d <= 0.48):
                continue
            ray = pos[:2] - BASE_XY
            r_len = float(np.linalg.norm(ray))
            u_rad = ray / r_len if r_len > 1e-4 else np.array([0.0, 1.0])
            pre_xy = pos[:2] - 0.055 * u_rad
            pre_xyz = np.array([pre_xy[0], float(pre_xy[1]), min(1.32, pos[2] + 0.008)])
            if solve_arm_ik(pre_xyz, READY_ARM) is None or solve_arm_ik(pos, READY_ARM) is None:
                continue
            blockers = 0
            for oid, opos in others.items():
                if oid == bid or oid in self._detached_ids:
                    continue
                if opos[1] < pos[1] - 0.005 and abs(opos[0] - pos[0]) < 0.032 and abs(opos[2] - pos[2]) < 0.032:
                    blockers += 1
            score = 0.6 * blockers + d + 0.3 * abs(pos[0]) - 0.25 * (pos[2] - 1.12)
            cands.append((score, d, blockers, bid, pos))
        cands.sort(key=lambda r: r[0])
        return cands[:count]

    def move_arm_moveit(self, joint_targets: dict[str, float], label: str, vel: float = 0.55, acc: float = 0.55) -> bool:
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "arm"
        req.num_planning_attempts = 4
        req.allowed_planning_time = 2.5
        req.max_velocity_scaling_factor = vel
        req.max_acceleration_scaling_factor = acc
        c = Constraints()
        for jn, jv in joint_targets.items():
            jc = JointConstraint()
            jc.joint_name = jn
            jc.position = float(jv)
            jc.tolerance_above = 0.015
            jc.tolerance_below = 0.015
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints.append(c)
        goal.planning_options.plan_only = False

        fut = self._move_client.send_goal_async(goal)
        while not fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        gh = fut.result()
        if not gh or not gh.accepted:
            self.get_logger().warning(f"[{label}] MoveIt goal rejected.")
            return False
        res_fut = gh.get_result_async()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        ok = res_fut.result().result.error_code.val == 1
        if ok:
            self.get_logger().info(f"[{label}] MoveIt SUCCEEDED.")
        else:
            self.get_logger().warning(f"[{label}] MoveIt FAILED (code={res_fut.result().result.error_code.val}).")
        return ok

    def servo_arm_joints(self, joint_targets: dict[str, float], duration_s: float = 1.0, label: str = "servo_arm") -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(joint_targets[j]) for j in ARM_JOINTS]
        sec = int(duration_s)
        nsec = int((duration_s - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        goal.trajectory.points = [pt]

        fut = self._arm_traj_client.send_goal_async(goal)
        while not fut.done():
            rclpy.spin_once(self, timeout_sec=0.03)
        gh = fut.result()
        if not gh or not gh.accepted:
            return False
        res_fut = gh.get_result_async()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.03)
        self.get_logger().info(f"[{label}] Executed ({duration_s:.2f}s).")
        return True

    def servo_gripper(self, gap_pos: float, duration_s: float = 0.55, label: str = "gripper") -> bool:
        """Command both prismatic fingers symmetrically in [0.0, 0.05] m."""
        pos = float(np.clip(gap_pos, 0.0, 0.048))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = GRIPPER_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [pos, pos]
        sec = int(duration_s)
        nsec = int((duration_s - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        goal.trajectory.points = [pt]

        fut = self._grip_traj_client.send_goal_async(goal)
        while not fut.done():
            rclpy.spin_once(self, timeout_sec=0.03)
        gh = fut.result()
        if not gh or not gh.accepted:
            return False
        res_fut = gh.get_result_async()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.03)
        return True

    def move_arm_xyz(self, xyz: np.ndarray, label: str, use_moveit: bool = True, duration_s: float = 1.0) -> bool:
        q_sol = solve_arm_ik(xyz, self._current_arm_dict())
        if q_sol is None:
            self.get_logger().error(f"[{label}] No IK solution for world=({xyz[0]:+.4f},{xyz[1]:+.4f},{xyz[2]:.4f})")
            return False
        if use_moveit:
            if self.move_arm_moveit(q_sol, label):
                return True
            self.get_logger().warning(f"[{label}] Falling back to direct trajectory execution.")
            return self.servo_arm_joints(q_sol, duration_s=max(1.2, duration_s), label=f"{label}_fallback")
        return self.servo_arm_joints(q_sol, duration_s=duration_s, label=label)

    def wait_for_detach(self, bud_id: str, timeout_s: float = 1.2, pre_detached: set[str] | None = None) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.04)
            if bud_id in self._detached_ids:
                return True
            if pre_detached is not None and len(self._detached_ids - pre_detached) > 0:
                return True
        return (bud_id in self._detached_ids) or (pre_detached is not None and len(self._detached_ids - pre_detached) > 0)

    def spin_wait(self, secs: float) -> None:
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.05)

    def pluck_bud(self, bud_id: str) -> bool:
        p0 = self.get_stem_pos(bud_id)
        if p0 is None:
            self.publish_status(f"FAILED: {bud_id} stem pose not found")
            return False

        pre_detached = set(self._detached_ids)
        with self._rt_lock:
            pre_z_map = {k: float(v[2]) for k, v in self._all_stems.items()}
        self.publish_status(f"PLUCKING {bud_id} stem at world=({p0[0]:+.4f},{p0[1]:+.4f},{p0[2]:.4f})")
        self.servo_gripper(0.028, 0.50, "open_gripper")

        ray = p0[:2] - BASE_XY
        r_len = float(np.linalg.norm(ray))
        u_rad = ray / r_len if r_len > 1e-4 else np.array([0.0, 1.0])

        # MoveIt collision-aware transit to pre-grasp outside canopy
        pre_xy = p0[:2] - 0.065 * u_rad
        pre_xyz = np.array([pre_xy[0], float(pre_xy[1]), min(1.32, p0[2] + 0.008)])
        if not self.move_arm_xyz(pre_xyz, f"pre_grasp_{bud_id}", use_moveit=True):
            return False

        # Re-read live stem coordinate right before straight-line insertion + wind-sway micro-align
        p_live = self.get_stem_pos(bud_id)
        if p_live is None:
            p_live = p0
        grasp_xy = p_live[:2] + 0.002 * u_rad
        grasp_xyz = np.array([grasp_xy[0], grasp_xy[1], p_live[2]])
        if not self.move_arm_xyz(grasp_xyz, f"approach_stem_{bud_id}", use_moveit=False, duration_s=0.80):
            return False

        p_track = self.get_stem_pos(bud_id)
        if p_track is not None:
            p_live = p_track
            grasp_xy = p_live[:2] + 0.002 * u_rad
            self.move_arm_xyz(
                np.array([grasp_xy[0], grasp_xy[1], p_live[2]]),
                f"micro_track_{bud_id}",
                use_moveit=False,
                duration_s=0.50,
            )

        # Cup stem then squeeze both parallel fingers symmetrically to 0.000 m
        self.servo_gripper(0.011, 0.40, f"cup_{bud_id}")
        self.servo_gripper(0.000, 0.95, f"pinch_cut_{bud_id}")

        # Wait briefly for pinch fracture; if still attached, apply gentle tensile pull
        if not self.wait_for_detach(bud_id, timeout_s=1.0, pre_detached=pre_detached):
            tug_xy = grasp_xy - 0.015 * u_rad
            self.move_arm_xyz(
                np.array([tug_xy[0], tug_xy[1], min(1.32, p_live[2] + 0.014)]),
                f"tensile_pluck_{bud_id}",
                use_moveit=False,
                duration_s=0.65,
            )
            self.wait_for_detach(bud_id, timeout_s=0.9, pre_detached=pre_detached)

        # Closed-loop pinch_state recentering fallback if jaws grazed only one side
        if bud_id not in self._detached_ids and len(self._detached_ids - pre_detached) == 0:
            u_left = fk_jaw_left_dir(self._current_arm_dict())
            for step_idx in range(3):
                if bud_id in self._detached_ids or len(self._detached_ids - pre_detached) > 0:
                    break
                ps = self.get_recent_pinch(bud_id, window_s=2.0)
                if ps and ps.get("hit_f") and not ps.get("hit_m"):
                    d_left, d_z = +0.005, 0.0
                elif ps and ps.get("hit_m") and not ps.get("hit_f"):
                    d_left, d_z = -0.005, 0.0
                elif step_idx == 0:
                    d_left, d_z = 0.0, -0.005
                elif step_idx == 1:
                    d_left, d_z = +0.005, 0.004
                else:
                    d_left, d_z = -0.005, -0.004

                self.servo_gripper(0.026, 0.60, f"reopen_{bud_id}")
                p_cur = self.get_stem_pos(bud_id)
                if p_cur is None:
                    p_cur = p_live
                nudge_xy = p_cur[:2] + 0.002 * u_rad + d_left * u_left
                self.move_arm_xyz(
                    np.array([nudge_xy[0], nudge_xy[1], p_cur[2] + d_z]),
                    f"recenter_stem_{bud_id}_{step_idx}",
                    use_moveit=False,
                    duration_s=0.65,
                )
                self.servo_gripper(0.000, 0.90, f"repinch_{bud_id}_{step_idx}")
                if self.wait_for_detach(bud_id, timeout_s=1.0, pre_detached=pre_detached):
                    break

        # Open gripper cleanly so severed bud drops under gravity
        self.servo_gripper(0.032, 0.45, f"release_{bud_id}")
        self.spin_wait(0.8)

        # Safe retreat clear of canopy
        pull_xy = p_live[:2] - 0.055 * u_rad
        pull_xyz = np.array([pull_xy[0], float(pull_xy[1]), min(1.32, p_live[2] + 0.020)])
        self.move_arm_xyz(pull_xyz, f"retreat_{bud_id}", use_moveit=True)

        newly_cut = sorted(self._detached_ids - pre_detached)
        detached = (bud_id in self._detached_ids) or (len(newly_cut) > 0)
        meas_id = bud_id if bud_id in self._detached_ids or not newly_cut else newly_cut[0]
        z_before = pre_z_map.get(meas_id, float(p_live[2]))
        p_after = self.get_stem_pos(meas_id)
        z_after = float(p_after[2]) if p_after is not None else z_before
        dz = z_after - z_before
        self.publish_status(
            f"DONE {bud_id}: detached={detached} cut_items={newly_cut}, {meas_id}_Z={z_before:.4f} -> {z_after:.4f} (dz={dz:+.4f} m)"
        )
        return detached

    def handle_command(self, cmd: str) -> None:
        self._busy = True
        try:
            if cmd.startswith("bud_") or cmd.startswith("flower_"):
                self.pluck_bud(cmd)
                if not self.move_arm_moveit(READY_ARM, "return_ready"):
                    self.servo_arm_joints(READY_ARM, duration_s=1.2, label="return_ready_fallback")
                self.servo_gripper(0.025, 0.5, "ready_gripper")
                return

            count = 3
            if cmd.startswith("all:"):
                try:
                    count = max(1, int(cmd.split(":", 1)[1]))
                except ValueError:
                    count = 3
            elif cmd.isdigit():
                count = max(1, int(cmd))

            plucked = 0
            attempted: set[str] = set()
            for idx in range(count):
                picked = self.pick_best_buds(count=1, exclude=attempted)
                if not picked:
                    if idx == 0:
                        self.publish_status("NO_REACHABLE_BUDS_FOUND")
                    break
                _, d, blk, bid, pos = picked[0]
                attempted.add(bid)
                self.get_logger().info(
                    f"[{idx+1}/{count}] Selected {bid} stem: dist={d:.3f}m blockers={blk} world=({pos[0]:+.4f},{pos[1]:+.4f},{pos[2]:.4f})"
                )
                if self.pluck_bud(bid):
                    plucked += 1
                if not self.move_arm_moveit(READY_ARM, "return_ready"):
                    self.servo_arm_joints(READY_ARM, duration_s=1.2, label="return_ready_fallback")
                self.servo_gripper(0.025, 0.5, "ready_gripper")
            self.publish_status(f"BATCH_COMPLETE: plucked={plucked}/{count} buds")
        finally:
            self._busy = False


def main() -> None:
    parser = argparse.ArgumentParser(description="ReBot B601-RS MoveIt 2 + realtime jasmine bud plucking node.")
    parser.add_argument("--auto-run", action="store_true", help="Automatically pluck buds once initialized.")
    parser.add_argument("--once", action="store_true", help="Run once and exit.")
    parser.add_argument("--bud", type=str, default="auto", help="Target bud ID, count (e.g. '3'), or 'auto'.")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = RebotMoveItBudPlucker(auto_run=args.auto_run)
    try:
        node.wait_ready()
        if node._auto_run or args.once:
            node.spin_wait(1.0)
            node.handle_command(args.bud)
            if args.once:
                return

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if not node._busy and node._pending_triggers:
                cmd = node._pending_triggers.pop(0)
                node.handle_command(cmd)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
