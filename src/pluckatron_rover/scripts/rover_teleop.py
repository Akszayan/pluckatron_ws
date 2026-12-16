#!/usr/bin/env python3
"""Responsive keyboard / arrow-key teleop node for Pluckatron JSFarm Rover."""

import os
import select
import sys
import termios
import time
import tty
from typing import List

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter


# Key -> (linear_sign, angular_sign, label)
MOVE_BINDINGS = {
    "\x1b[A": (1.0, 0.0, "FORWARD (UP)"),
    "\x1bOA": (1.0, 0.0, "FORWARD (UP)"),
    "w": (1.0, 0.0, "FORWARD"),
    "i": (1.0, 0.0, "FORWARD"),
    "\x1b[B": (-1.0, 0.0, "REVERSE (DOWN)"),
    "\x1bOB": (-1.0, 0.0, "REVERSE (DOWN)"),
    "s": (-1.0, 0.0, "REVERSE"),
    ",": (-1.0, 0.0, "REVERSE"),
    "\x1b[D": (0.0, 1.0, "TURN LEFT"),
    "\x1bOD": (0.0, 1.0, "TURN LEFT"),
    "a": (0.0, 1.0, "TURN LEFT"),
    "j": (0.0, 1.0, "TURN LEFT"),
    "\x1b[C": (0.0, -1.0, "TURN RIGHT"),
    "\x1bOC": (0.0, -1.0, "TURN RIGHT"),
    "d": (0.0, -1.0, "TURN RIGHT"),
    "l": (0.0, -1.0, "TURN RIGHT"),
    "q": (1.0, 0.7, "ARC LEFT"),
    "u": (1.0, 0.7, "ARC LEFT"),
    "e": (1.0, -0.7, "ARC RIGHT"),
    "o": (1.0, -0.7, "ARC RIGHT"),
    " ": (0.0, 0.0, "STOP"),
    "k": (0.0, 0.0, "STOP"),
    "x": (0.0, 0.0, "STOP"),
}

HELP_BANNER = """
============================================================
  Pluckatron JSFarm Rover Teleoperation (/platform/cmd_vel)
------------------------------------------------------------
  Move (Hold or Latch) :  Arrow Keys  OR  W/A/S/D  OR  I/J/K/L
    Arc forward        :  Q (left arc) / E (right arc)
    Stop / Brake       :  Space / K / X
    Speed +/- 15%      :  + / -  (or ] / [)
    Toggle Hold/Latch  :  M  (LATCH = tap once to keep moving!)
    Quit               :  Ctrl+C
============================================================
"""


def _read_raw_fd(fd: int, timeout_s: float) -> bytes:
    """Read all immediately available bytes from fd without Python stdio buffering."""
    rlist, _, _ = select.select([fd], [], [], timeout_s)
    if not rlist:
        return b""
    chunks = [os.read(fd, 256)]
    # Drain any remaining bytes that arrived together (e.g. split escape seq).
    while True:
        more, _, _ = select.select([fd], [], [], 0.002)
        if not more:
            break
        chunk = os.read(fd, 256)
        if not chunk:
            break
        chunks.append(chunk)
    return b"".join(chunks)


def parse_key_tokens(raw: bytes) -> List[str]:
    """Decode raw stdin bytes into discrete key tokens, consuming escape sequences cleanly."""
    tokens: List[str] = []
    text = raw.decode("utf-8", errors="ignore")
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        if ch == "\x1b":
            if i + 2 < n and text[i + 1] in ("[", "O"):
                # Standard arrow keys: ESC [ A..D or ESC O A..D
                seq3 = text[i : i + 3]
                if text[i + 2] in ("A", "B", "C", "D"):
                    tokens.append(seq3)
                    i += 3
                    continue
                # Extended CSI sequences like ESC [ 1 ; 2 A or ESC [ ... ~
                j = i + 2
                while j < n and not ("@" <= text[j] <= "~"):
                    j += 1
                if j < n:
                    final = text[j]
                    if final in ("A", "B", "C", "D"):
                        tokens.append(f"\x1b[{final}")
                    i = j + 1
                    continue
            tokens.append("\x1b")
            i += 1
        else:
            tokens.append(ch.lower() if ch.isalpha() else ch)
            i += 1
    return tokens


class RoverTeleopNode(Node):
    """Publishes sim-time TwistStamped commands exclusively to /platform/cmd_vel."""

    def __init__(self) -> None:
        overrides = []
        if "use_sim_time" not in " ".join(sys.argv):
            overrides.append(Parameter("use_sim_time", Parameter.Type.BOOL, True))
        super().__init__("rover_teleop", parameter_overrides=overrides)

        self.declare_parameter("linear_speed", 0.55)
        self.declare_parameter("angular_speed", 0.90)
        self.declare_parameter("publish_rate_hz", 20.0)
        # Exceeds typical 500 ms desktop OS initial key-repeat delay so holding an arrow key never stutters.
        self.declare_parameter("deadman_timeout_s", 0.70)
        self.declare_parameter("latch_mode", False)

        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.angular_speed = float(self.get_parameter("angular_speed").value)
        self.rate_hz = max(10.0, float(self.get_parameter("publish_rate_hz").value))
        self.deadman_timeout = float(self.get_parameter("deadman_timeout_s").value)
        self.latch_mode = bool(self.get_parameter("latch_mode").value)

        self.stamped_pub = self.create_publisher(TwistStamped, "/platform/cmd_vel", 10)

        self.lin_sign = 0.0
        self.ang_sign = 0.0
        self.active_label = "STOP"
        self.last_cmd_wall_t = 0.0

    def publish_cmd(self, force_zero: bool = False) -> None:
        now_wall = time.monotonic()
        if force_zero:
            lin, ang = 0.0, 0.0
        elif not self.latch_mode and (now_wall - self.last_cmd_wall_t) > self.deadman_timeout:
            self.lin_sign = 0.0
            self.ang_sign = 0.0
            self.active_label = "IDLE (HOLD OR M=LATCH)"
            lin, ang = 0.0, 0.0
        else:
            lin = self.lin_sign * self.linear_speed
            ang = self.ang_sign * self.angular_speed

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(lin)
        msg.twist.angular.z = float(ang)
        self.stamped_pub.publish(msg)

    def handle_tokens(self, tokens: List[str]) -> bool:
        """Process a batch of decoded key tokens; returns False on Ctrl+C."""
        changed = False
        for key in tokens:
            if key == "\x03":
                return False
            if key == "m":
                self.latch_mode = not self.latch_mode
                self.last_cmd_wall_t = time.monotonic()
                changed = True
            elif key in ("+", "=", "]"):
                self.linear_speed = min(1.5, round(self.linear_speed * 1.15, 3))
                self.angular_speed = min(2.0, round(self.angular_speed * 1.15, 3))
                changed = True
            elif key in ("-", "_", "["):
                self.linear_speed = max(0.10, round(self.linear_speed / 1.15, 3))
                self.angular_speed = max(0.20, round(self.angular_speed / 1.15, 3))
                changed = True
            elif key in MOVE_BINDINGS:
                ls, as_, label = MOVE_BINDINGS[key]
                if ls == 0.0 and as_ == 0.0:
                    self.lin_sign = 0.0
                    self.ang_sign = 0.0
                    self.last_cmd_wall_t = 0.0
                else:
                    self.lin_sign = ls
                    self.ang_sign = as_
                    self.last_cmd_wall_t = time.monotonic()
                self.active_label = label
                changed = True

        if changed:
            self.print_status()
        return True

    def print_status(self) -> None:
        mode = "LATCH" if self.latch_mode else "HOLD "
        lin = self.lin_sign * self.linear_speed
        ang = self.ang_sign * self.angular_speed
        sys.stdout.write(
            f"\r[{mode}] {self.active_label:<22s} | max=({self.linear_speed:.2f} m/s, {self.angular_speed:.2f} rad/s) | cmd=({lin:+.2f}, {ang:+.2f})   "
        )
        sys.stdout.flush()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RoverTeleopNode()

    print(HELP_BANNER)
    if node.get_parameter("use_sim_time").value:
        # Process initial /clock tick cleanly so header stamps match Gazebo time immediately.
        deadline = time.monotonic() + 1.0
        while rclpy.ok() and node.get_clock().now().nanoseconds == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

    fd = sys.stdin.fileno()
    is_tty = os.isatty(fd)
    old_settings = termios.tcgetattr(fd) if is_tty else None
    period = 1.0 / node.rate_hz

    try:
        if is_tty:
            tty.setraw(fd)
        node.print_status()
        last_pub = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.005)
            raw = _read_raw_fd(fd, timeout_s=min(0.03, period * 0.5))
            if raw:
                tokens = parse_key_tokens(raw)
                if not node.handle_tokens(tokens):
                    break
            now = time.monotonic()
            if (now - last_pub) >= period:
                node.publish_cmd(force_zero=False)
                last_pub = now
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.publish_cmd(force_zero=True)
            time.sleep(0.03)
        if is_tty and old_settings is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        print("\nRover teleop stopped cleanly.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
