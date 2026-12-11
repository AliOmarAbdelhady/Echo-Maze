"""Hermetic fake robot side of the ROS graph for the contract suite.

Stands in for echomaze_bridge + echomaze_brain with the REAL interface names/types that the
echomaze_ui_bridge node consumes:
  services : /arm /disarm /estop (std_srvs/Trigger), /cmd_wheels (CmdWheels), /horn (std_srvs/SetBool),
             /maze/start /maze/stop (Trigger), /autonomy/set (SetAutonomy)
  topics   : /robot_state (String, firmware state), /maze/state (String, brain JSON)
Firmware-like rules: ARM only from DISARMED/FAULT_*; wheel commands only while ARMED;
the firmware state is published right after each accepted ARM/DISARM/ESTOP, so the UI
bridge learns ARMED from telemetry (not from the service ACK).
Run under the ROS environment with ROS_DOMAIN_ID=97 (the contract fixture does this).
"""
from __future__ import annotations
import json
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool, Trigger
from echomaze_interfaces.srv import CmdWheels, ConfigureMaze, Realign, SetAutonomy

ROWS, COLS = 8, 8


class FakeRobot(Node):
    def __init__(self):
        super().__init__("contract_fake_robot")
        self.fw_state = "DISARMED"
        self.mode, self.stage, self.goal = "MANUAL", "IDLE", None
        self.scan = None
        self.scan_path = None
        self.pose = {"row": 0, "col": 0, "heading": 0, "x": 0.0, "y": 0.0, "theta": 0.0, "inside_maze": True}
        # Brain pose-trust semantics (mirrors echomaze_brain's manual dead-reckon, 2026-11-18):
        # manual wheel motion beyond a nudge -> pose_known=false until /brain/realign.
        self.pose_known = True
        self.wheel_travel_au = 0.0
        self.wheel_cmds = []
        self.horn_cmds = []      # firmware-like: the horn works in every state (it is not motion)
        self.pub_state = self.create_publisher(String, "/robot_state", 10)
        self.pub_maze = self.create_publisher(String, "/maze/state", 10)
        # Sim ground-truth sources for /api/sim/pose (fixer #8, 2026-11-18): the real
        # ui_bridge must take the pose from Gazebo's /tf stream (model frame
        # "echomaze_robot"), NEVER from /odom - the DiffDrive odometry drifts metres
        # under braking. The fake publishes BOTH: the truth on /sim/ground_truth_pose and a deliberately
        # DRIFTED pose (+2.37 m, the measured live drift) on /odom, so the contract
        # test catches any regression back to the odom source.
        self.pub_tf = self.create_publisher(PoseStamped, "/sim/ground_truth_pose", 10)
        self.pub_clock = self.create_publisher(Clock, "/clock", 10)
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.create_service(Trigger, "/arm", self._arm)
        self.create_service(Trigger, "/disarm", self._disarm)
        self.create_service(Trigger, "/estop", self._estop)
        self.create_service(CmdWheels, "/cmd_wheels", self._wheels)
        self.create_service(SetBool, "/horn", self._horn)
        self.create_service(Trigger, "/maze/start", self._maze_start)
        self.create_service(Trigger, "/maze/stop", self._maze_stop)
        self.create_service(SetAutonomy, "/autonomy/set", self._autonomy)
        self.create_service(Realign, "/brain/realign", self._realign)
        self.create_service(ConfigureMaze, "/brain/configure", self._configure)
        self.geometry = {"rows": ROWS, "cols": COLS, "inner_mm": 350.0, "wall_mm": 15.0, "pitch_mm": 365.0}
        # Brain heading-frame lifecycle (mirrors echomaze_brain): a fresh DISARMED->ARM after the first ARM
        # invalidates the frame until /brain/realign (accepted only while DISARMED) re-declares it.
        self.frame_valid, self.ever_armed, self.disarmed_after_arm = True, False, False
        self.create_timer(0.1, self._publish)
        self.get_logger().info("contract_fake_robot ready")

    def _publish(self):
        self._publish_sim_sources()
        self.pub_state.publish(String(data=self.fw_state))
        maze_payload = {
            "mode": self.mode, "stage": self.stage, "goal": self.goal, "fault_reason": "",
            "pose": {**self.pose, "pose_known": self.pose_known},
            "maze": {"rows": ROWS, "cols": COLS, "cell_size_m": 0.35},
        }
        if getattr(self, "scan", None) is not None:
            maze_payload["scan"] = self.scan
        if getattr(self, "scan_path", None) is not None:
            maze_payload["scan_path"] = self.scan_path
        self.pub_maze.publish(String(data=json.dumps(maze_payload)))

    def _publish_sim_sources(self):
        """Truth (0.365, 0.73) facing N on /tf; the same pose +2.37 m drifted on /odom."""
        from builtin_interfaces.msg import Time as TimeMsg

        def _stamp():
            return TimeMsg(sec=int(time.time()), nanosec=0)

        pose = PoseStamped()
        pose.header.stamp = _stamp()
        pose.header.frame_id = "echomaze_robot"
        pose.pose.position.x = 0.365
        pose.pose.position.y = 0.73
        pose.pose.orientation.z = 0.7071067811865476   # yaw pi/2 = North
        pose.pose.orientation.w = 0.7071067811865476

        odom = Odometry()
        odom.header.stamp = pose.header.stamp
        odom.pose.pose.position.x = 0.365 + 2.37   # measured live drift (s_mix forensics)
        odom.pose.pose.position.y = 0.73
        odom.pose.pose.orientation.z = 1.0
        clock = Clock()
        clock.clock.sec = int(time.time())
        clock.clock.nanosec = int(time.time_ns() % 1_000_000_000)
        self.pub_tf.publish(pose)
        self.pub_clock.publish(clock)
        self.pub_odom.publish(odom)

    def _halt(self):
        self.mode, self.stage, self.goal = "MANUAL", "IDLE", None
        self.scan = None
        self.scan_path = None

    def _realign(self, req, res):
        if self.fw_state not in ("DISARMED", "ARMED"):   # mirrors the brain: always armed, placed while ARMED too
            res.success, res.message = False, (f"realign refused: the car is {self.fw_state}; "
                                               "check that it is switched on and connected, then try again")
        elif req.start_heading not in range(4) or not (0 <= req.start_row < ROWS and 0 <= req.start_col < COLS):
            res.success, res.message = False, "bad cell or heading"
        else:
            self.pose.update(row=req.start_row, col=req.start_col, heading=req.start_heading)
            self.pose_known, self.wheel_travel_au = True, 0.0
            self._halt()
            self.frame_valid, self.disarmed_after_arm = True, False
            self.ever_armed = self.fw_state == "ARMED"
            res.success, res.message = True, f"placed at ({req.start_row},{req.start_col}); pick a mission"
        return res

    def _configure(self, req, res):
        """Mirrors brain /brain/configure: rows=0 reads; limits 2..16 cells, inner 300..600, wall 3..50."""
        if req.rows > 0:
            if self.stage not in ("IDLE", "ARRIVED", "ESCAPED", "SCAN_COMPLETE", "SCAN_PAUSED", "FAULT"):
                res.success, res.message = False, "stop the current run before changing the maze"
                return res
            if not (2 <= req.rows <= 16 and 2 <= req.cols <= 16 and 300 <= req.inner_mm <= 600
                    and 3 <= req.wall_mm <= 50):
                res.success, res.message = False, "maze must be 2..16 cells, inside 300..600 mm, wall 3..50 mm"
                return res
            self.geometry = {"rows": int(req.rows), "cols": int(req.cols), "inner_mm": float(req.inner_mm),
                             "wall_mm": float(req.wall_mm), "pitch_mm": float(req.inner_mm + req.wall_mm)}
        res.success, res.message = True, json.dumps(self.geometry)
        return res

    def _arm(self, req, res):
        if self.fw_state == "ARMED":
            res.success, res.message = True, "Already armed"
        else:
            if self.ever_armed and self.disarmed_after_arm:
                self.frame_valid = False
            self.ever_armed, self.disarmed_after_arm = True, False
            self.fw_state = "ARMED"
            res.success, res.message = True, "Arm command transmitted"
        self._publish()
        return res

    def _disarm(self, req, res):
        if self.ever_armed:
            self.disarmed_after_arm = True
        self.fw_state = "DISARMED"
        self._halt()
        res.success, res.message = True, "Disarm command transmitted"
        self._publish()
        return res

    def _estop(self, req, res):
        self.fw_state = "FAULT_ESTOP"
        self._halt()
        res.success, res.message = True, "E-STOP command transmitted"
        self._publish()
        return res

    def _wheels(self, req, res):
        ok = self.fw_state == "ARMED"
        if ok:
            self.wheel_cmds.append((req.left, req.right, req.ttl_ms))
            # 1 arbitrary unit ~= 1 mm of dead-reckoned travel (pwm*ttl scaled); a real
            # nudge stays under 40 units, a held arrow far exceeds it.
            self.wheel_travel_au += max(abs(req.left), abs(req.right)) * req.ttl_ms / 500.0
            if self.wheel_travel_au >= 40.0:
                self.pose_known = False
        res.success = ok
        res.message = "ok" if ok else f"firmware {self.fw_state}: wheels refused"
        return res

    def _horn(self, req, res):
        self.horn_cmds.append(bool(req.data))
        res.success, res.message = True, "Horn on" if req.data else "Horn off"
        return res

    def _maze_start(self, req, res):
        ok = self.fw_state == "ARMED"
        if ok:
            self.mode, self.stage = "ESCAPE", "ESCAPING"
        res.success, res.message = ok, "started" if ok else "not armed"
        return res

    def _maze_stop(self, req, res):
        self._halt()
        res.success, res.message = True, "stopped"
        return res

    def _autonomy(self, req, res):
        if req.mode not in ("MANUAL", "SCAN_STOP") and self.fw_state != "ARMED":
            res.success, res.message = False, "not armed"
            return res
        if req.mode not in ("MANUAL", "SCAN_STOP") and not self.frame_valid:
            res.success = False
            res.message = ("heading frame reset by fresh DISARMED->ARM; DISARM and place the robot (/brain/realign) "
                           "or restart echomaze_brain with start_heading matching the direction faced at ARM")
            return res
        if req.mode == "SCAN_STOP":
            self.mode = "SCAN"
            self.stage = "SCAN_PAUSED"
            if getattr(self, "scan", None) is None:
                self.scan = {
                    "coverage_pct": 25.0,
                    "frontier_count": 2,
                    "reachable_cells": 4,
                    "surveyed_cells": 1,
                    "known_edges": 8,
                    "wall_edges": 3,
                    "unreachable_cells": None,
                    "unreachable_edges": None,
                    "reason": None,
                }
            self._publish()
            res.success, res.message = True, "SCAN_PAUSED"
            return res

        self.mode = req.mode
        if req.mode == "ESCAPE":
            self.stage, self.goal = "ESCAPING", None
        elif req.mode == "A_TO_B":
            self.stage, self.goal = "NAVIGATING", {"row": req.goal_row, "col": req.goal_col}
        elif req.mode == "SCAN":
            self.stage, self.goal = "SCANNING", None
            if getattr(self, "scan", None) is None:
                self.scan = {
                    "coverage_pct": 25.0,
                    "frontier_count": 2,
                    "reachable_cells": 4,
                    "surveyed_cells": 1,
                    "known_edges": 8,
                    "wall_edges": 3,
                    "unreachable_cells": None,
                    "unreachable_edges": None,
                    "reason": None,
                }
        else:
            self.stage, self.goal = "IDLE", None
        res.success, res.message = True, f"{req.mode} accepted"
        return res


def main():
    rclpy.init()
    node = FakeRobot()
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
