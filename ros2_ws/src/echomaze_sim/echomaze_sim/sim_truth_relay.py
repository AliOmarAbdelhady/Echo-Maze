"""sim_truth_relay.py - Gazebo ground-truth pose relay (sim-only, fixer #8 2026-11-18).

Why this exists: the Recover flow's "Use simulator position" must hand the owner
the Gazebo GROUND TRUTH, never /odom - the DiffDrive wheel odometry was measured
2.37 m off after heavy manual braking (matrix s_mix_run1_212958). The truth lives
on the gz transport topic /world/<world>/dynamic_pose/info (scene broadcaster,
gz.msgs.Pose_V, change-driven), which ros_gz_bridge cannot relay with the model
NAMES preserved (its Pose_V -> TFMessage conversion drops pose.name - verified
live 2026-11-18: child_frame_id arrives empty), and every named ROS type in the
bridge mappings lacks a gz Pose_V counterpart. So this relay streams the gz topic
as text (the same battle-tested parse as tests/browser_soak/
ground_truth_checker.py) and republishes the named model pose as a ROS
geometry_msgs/PoseStamped on /sim/ground_truth_pose.

Runs INSIDE the Gazebo container (needs the gz CLI; launched by scripts/e2e_up.sh
after the bridge). On real hardware nothing launches it, no publisher exists on
/sim/ground_truth_pose, and the ui_bridge endpoint reports unavailable - the
button never shows. The publisher is change-driven like its source; freshness is
the /clock heartbeat (see ui_bridge server.py), because a parked robot emits no
pose messages at all.
"""
from __future__ import annotations

import os
import re
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

WORLD = os.environ.get("ECHOMAZE_WORLD", "echomaze_world")
MODEL = os.environ.get("ECHOMAZE_ROBOT_MODEL", "echomaze_robot")
GZ_TOPIC = f"/world/{WORLD}/dynamic_pose/info"


def parse_model_pose(text: str, model_name: str = MODEL):
    """Extract {x, y, yaw} for model_name from gz Pose_V text.

    Only COMPLETE pose blocks count (position and orientation sections both
    closed): a half-streamed block would otherwise flash a wrong pose. Returns
    None when the model is absent or its block is still incomplete.
    """
    for chunk in re.split(r"(?m)^pose\s*\{", text):
        if not re.search(rf'name:\s*"{re.escape(model_name)}"', chunk):
            continue
        pos = re.search(r"position\s*\{([^}]*)\}", chunk)
        ori = re.search(r"orientation\s*\{([^}]*)\}", chunk)
        if not pos or not ori:
            return None  # block incomplete: wait for more stream

        def _val(section: str, key: str, default: float = 0.0) -> float:
            m = re.search(rf"\b{key}:\s*(-?[0-9.eE+-]+)", section)
            return float(m.group(1)) if m else default

        p = pos.group(1)
        o = ori.group(1)
        x, y = _val(p, "x"), _val(p, "y")
        qx, qy, qz, qw = (_val(o, k, 1.0 if k == "w" else 0.0) for k in ("x", "y", "z", "w"))
        yaw = math_atan2_yaw(qx, qy, qz, qw)
        return {"x": x, "y": y, "yaw": yaw}
    return None


def math_atan2_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    import math
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


class SimTruthRelay(Node):
    def __init__(self):
        super().__init__("sim_truth_relay")
        self.pub = self.create_publisher(PoseStamped, "/sim/ground_truth_pose", 10)
        self._gz_proc = None
        self._buf = ""
        self._lock = threading.Lock()
        self._reader = None
        self._spawn_gz()
        # Watchdog: restart the gz stream if it died (container/sim restarts).
        self.create_timer(2.0, self._watchdog)
        self.get_logger().info(f"sim_truth_relay: {GZ_TOPIC} ({MODEL}) -> /sim/ground_truth_pose")

    def _spawn_gz(self):
        try:
            self._gz_proc = subprocess.Popen(
                ["gz", "topic", "-e", "-t", GZ_TOPIC],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                bufsize=1,
            )
        except FileNotFoundError:
            self.get_logger().error("gz CLI not found; relay cannot run")
            self._gz_proc = None
            return
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    def _read_loop(self):
        assert self._gz_proc and self._gz_proc.stdout
        for line in self._gz_proc.stdout:
            with self._lock:
                self._buf += line
                # Bound the buffer: only the most recent window can hold live poses.
                if len(self._buf) > 65536:
                    self._buf = self._buf[-32768:]
                pose = parse_model_pose(self._buf, MODEL)
            if pose:
                self._publish(pose)
                with self._lock:
                    # Keep the tail: the current block may continue (id/other fields).
                    self._buf = self._buf[-512:]

    def _publish(self, pose):
        import math
        yaw = float(pose["yaw"])
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = MODEL
        msg.pose.position.x = float(pose["x"])
        msg.pose.position.y = float(pose["y"])
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.pub.publish(msg)

    def _watchdog(self):
        if self._gz_proc is None or self._gz_proc.poll() is not None:
            self.get_logger().warn("gz stream exited; restarting")
            self._spawn_gz()


def main():
    rclpy.init()
    node = SimTruthRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
