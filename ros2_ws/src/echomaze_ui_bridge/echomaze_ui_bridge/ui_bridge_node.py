"""
ui_bridge_node.py
~~~~~~~~~~~~~~~~~
ROS 2 Node hosting the FastAPI / Uvicorn UI Bridge on port :8080.
Bridges ROS 2 topics and services to the canonical contract endpoints.
"""

from __future__ import annotations
import json
import math
import os
import signal
import threading
import time
import uvicorn

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, Range
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from echomaze_interfaces.srv import CmdWheels, ConfigureMaze, Realign, SetAutonomy

try:  # /agent/motion (AgentMotion.srv) is served by echomaze_brain._handle_agent_motion. The import stays
    # guarded: an echomaze_interfaces install without the service must not crash the bridge node; the agent's
    # motion tools then refuse with "brain motion service not available".
    from echomaze_interfaces.srv import AgentMotion
except ImportError:  # pragma: no cover - interop window only
    AgentMotion = None

from .server import app, state, apply_brain_state, apply_robot_state, sonar_mm


class EchoMazeUiBridgeNode(Node):
    def __init__(self):
        super().__init__("echomaze_ui_bridge_node")

        self.declare_parameter("port", 8080)
        self.port = int(os.environ.get("PORT", self.get_parameter("port").get_parameter_value().integer_value))

        self.get_logger().info(f"Initializing echomaze_ui_bridge on port {self.port}")

        # Attach self to state
        state.ros_node = self

        # Publishers

        # Subscriptions
        self.sub_battery = self.create_subscription(BatteryState, "/battery_state", self._on_battery, 10)
        self.sub_range_front = self.create_subscription(Range, "/range/front", self._on_range_front, 10)
        self.sub_range_left = self.create_subscription(Range, "/range/left", self._on_range_left, 10)
        self.sub_range_right = self.create_subscription(Range, "/range/right", self._on_range_right, 10)
        self.sub_state = self.create_subscription(String, "/robot_state", self._on_robot_state, 10)
        # Firmware-APPLIED manual wheels PWM + blocked reason from the bridge
        # (honest HUD, design decision 2026-11-18: the requested PWM was shown as
        # if applied while the firmware held the motors at 0 during the wedge hold).
        self.sub_manual_wheels = self.create_subscription(String, "/manual_wheels", self._on_manual_wheels, 20)
        self.sub_maze_state = self.create_subscription(String, "/maze/state", self._on_maze_state, 10)
        self.sub_map = self.create_subscription(OccupancyGrid, "/map", self._on_map, 10)
        # Sim-only GROUND TRUTH for the Recover flow's "Use simulator position"
        # (fixer #8, 2026-11-18): the previous source, /odom, is the Gazebo
        # DiffDrive plugin's wheel-integrated odometry - measured 2.37 m of
        # drift after heavy manual braking (matrix s_mix_run1_212958
        # forensics) - so the button offered a lying position exactly when the
        # owner needs it. (The bridged ROS /tf turned out to carry the same
        # DiffDrive odom->base_footprint TF, i.e. the same drift.) The truth is
        # Gazebo's scene-broadcaster pose publisher
        # /world/echomaze_world/dynamic_pose/info, relayed by
        # echomaze_sim/sim_truth_relay.py (running in the Gazebo container,
        # launched by scripts/e2e_up.sh) as PoseStamped on /sim/ground_truth_pose
        # - the ros_gz_bridge Pose_V->TFMessage conversion drops model names, so
        # the dedicated relay is the only name-preserving path. On real hardware
        # nothing publishes /sim/ground_truth_pose, state.sim_pose stays None and
        # the endpoint reports unavailable - the button never shows (sim-only, as
        # before). The publisher is CHANGE-DRIVEN (a parked robot sends nothing),
        # so freshness = the /clock heartbeat: a fresh clock with no new pose
        # means the robot has not moved - the last pose IS the truth.
        self.sub_sim_truth = self.create_subscription(PoseStamped, "/sim/ground_truth_pose", self._on_sim_truth, 20)
        self.sub_sim_clock = self.create_subscription(Clock, "/clock", self._on_sim_clock, 10)

        # Service clients
        self.cli_arm = self.create_client(Trigger, "/arm")
        self.cli_disarm = self.create_client(Trigger, "/disarm")
        self.cli_estop = self.create_client(Trigger, "/estop")
        self.cli_cmd_wheels = self.create_client(CmdWheels, "/cmd_wheels")
        self.cli_horn = self.create_client(SetBool, "/horn")
        self.cli_maze_start = self.create_client(Trigger, "/maze/start")
        self.cli_maze_stop = self.create_client(Trigger, "/maze/stop")
        self.cli_autonomy = self.create_client(SetAutonomy, "/autonomy/set")
        self.cli_realign = self.create_client(Realign, "/brain/realign")
        self.cli_configure = self.create_client(ConfigureMaze, "/brain/configure")
        # Agent cell-accurate motion (see the assistant design). echomaze_brain serves it: the same guards and the
        # same /execute_primitive path the Navigator uses. While the brain node is down the client simply never
        # becomes ready and the agent's motion tools refuse with a clear "brain motion service not available"
        # instead of moving blind.
        self.cli_agent_motion = (
            self.create_client(AgentMotion, "/agent/motion") if AgentMotion is not None else None
        )

    def call_arm(self):
        if self.cli_arm.service_is_ready():
            return self.cli_arm.call_async(Trigger.Request())
        return None

    def call_disarm(self):
        if self.cli_disarm.service_is_ready():
            return self.cli_disarm.call_async(Trigger.Request())
        return None

    def call_estop(self):
        if self.cli_estop.service_is_ready():
            return self.cli_estop.call_async(Trigger.Request())
        return None

    def call_maze_start(self):
        if self.cli_maze_start.service_is_ready():
            self.cli_maze_start.call_async(Trigger.Request())

    def call_maze_stop(self):
        if self.cli_maze_stop.service_is_ready():
            self.cli_maze_stop.call_async(Trigger.Request())

    def call_autonomy(self, mode: str, goal_row: int = 0, goal_col: int = 0):
        """Returns a ROS future (result has .success/.message) or None when the brain is absent."""
        if not self.cli_autonomy.service_is_ready():
            return None
        request = SetAutonomy.Request()
        request.mode = str(mode)
        request.goal_row = int(goal_row)
        request.goal_col = int(goal_col)
        return self.cli_autonomy.call_async(request)

    def call_horn(self, on: bool):
        """Returns a ROS future (result has .success/.message) or None when the bridge /horn service is absent."""
        if not self.cli_horn.service_is_ready():
            return None
        request = SetBool.Request()
        request.data = bool(on)
        return self.cli_horn.call_async(request)

    def call_realign(self, row: int, col: int, heading: int):
        """Returns a ROS future (result has .success/.message) or None when the brain service is absent."""
        if not self.cli_realign.service_is_ready():
            return None
        request = Realign.Request()
        request.start_row, request.start_col, request.start_heading = int(row), int(col), int(heading)
        return self.cli_realign.call_async(request)

    def call_configure(self, rows: int = 0, cols: int = 0, inner_mm: float = 0.0, wall_mm: float = 0.0):
        """Brain /brain/configure. rows=0 only reads the current maze. Future or None when absent."""
        if not self.cli_configure.service_is_ready():
            return None
        request = ConfigureMaze.Request()
        request.rows, request.cols = int(rows), int(cols)
        request.inner_mm, request.wall_mm = float(inner_mm), float(wall_mm)
        return self.cli_configure.call_async(request)

    def call_agent_motion(self, primitive_type: int, param: int = 0):
        """Agent cell-accurate motion -> brain /agent/motion (AgentMotion.srv).
        Returns a ROS future (result has .success/.message/.ticks_traveled) or
        None while the brain's service is not up (tests inject a fake node)."""
        if self.cli_agent_motion is None or not self.cli_agent_motion.service_is_ready():
            return None
        request = AgentMotion.Request()
        request.primitive_type = int(primitive_type)
        request.param = int(param)
        return self.cli_agent_motion.call_async(request)

    def call_cmd_wheels(self, left: int, right: int, ttl_ms: int):
        if not self.cli_cmd_wheels.service_is_ready():
            return False
        request = CmdWheels.Request()
        request.left = int(left)
        request.right = int(right)
        request.ttl_ms = int(ttl_ms)
        self.cli_cmd_wheels.call_async(request)
        return True

    def _on_battery(self, msg: BatteryState):
        state.battery_mv = int(msg.voltage * 1000)
        state.battery_pct = round(msg.percentage * 100.0, 1)

    # All three sonars: a missing echo is reported as 0 ("no reading"), never the last value.
    # Freezing the last mm made the side sonars look minutes late on the real car (2026-12-08):
    # a sensor facing open space kept showing whatever it last saw. See server.sonar_mm.
    def _on_range_front(self, msg: Range):
        state.front_range_mm = sonar_mm(msg.range, msg.max_range)

    def _on_range_left(self, msg: Range):
        state.left_range_mm = sonar_mm(msg.range, msg.max_range)

    def _on_range_right(self, msg: Range):
        state.right_range_mm = sonar_mm(msg.range, msg.max_range)

    def _on_robot_state(self, msg: String):
        apply_robot_state(msg.data)

    def _on_manual_wheels(self, msg: String):
        """Bridge's firmware-applied wheels snapshot (JSON: l, r, blocked, age_ms).
        Malformed frames leave the previous snapshot alone; 'l'/'r' ints and a
        string 'blocked' are required before the UI trusts the channel."""
        try:
            data = json.loads(msg.data)
            if not isinstance(data.get("l"), int) or not isinstance(data.get("r"), int):
                return
            state.pwm_applied = data
            state.pwm_source = "firmware_applied"
        except (ValueError, AttributeError):
            pass

    def _on_sim_clock(self, msg: Clock):
        state.sim_clock_t = time.time()

    def _on_sim_truth(self, msg: PoseStamped):
        q = msg.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        state.sim_pose = {
            "t": time.time(),
            "x": float(msg.pose.position.x),
            "y": float(msg.pose.position.y),
            "yaw": yaw,
        }

    def _on_map(self, msg: OccupancyGrid):
        state.map_payload = {
            "width": int(msg.info.width),
            "height": int(msg.info.height),
            "resolution": float(msg.info.resolution),
            "origin": {
                "x": float(msg.info.origin.position.x),
                "y": float(msg.info.origin.position.y),
                "theta": 0.0,
            },
            "data": [int(value) for value in msg.data],
            "stats": {
                "total_cells": len(msg.data),
                "free_cells": sum(value == 0 for value in msg.data),
                "occupied_cells": sum(value > 50 for value in msg.data),
                "unknown_cells": sum(value < 0 for value in msg.data),
            },
        }

    def _on_maze_state(self, msg: String):
        try:
            import json
            apply_brain_state(json.loads(msg.data))
        except Exception as exc:  # malformed brain JSON must never kill the node
            self.get_logger().warn(f"bad /maze/state payload: {exc}")


def main(args=None):
    # We own SIGINT/SIGTERM (scripts/e2e_down.sh sends SIGTERM). With rclpy's default handler a SIGTERM shut the
    # context down under rclpy.spin(), which then raised an uncaught ExternalShutdownException (or RCLError, or a
    # failed create_* when it arrived during start-up): traceback and exit 1 on most stops. The handler only sets
    # an event; teardown is ordered: HTTP server (the only other thread using our clients) -> executor -> node ->
    # rclpy context.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()

    def _on_signal(signum, frame):
        stop.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _on_signal)
    node = None
    executor = None
    ui_server = None
    server_thread = None
    try:
        node = EchoMazeUiBridgeNode()

        # Start Uvicorn in background thread
        ui_server = uvicorn.Server(uvicorn.Config(
            app=app,
            host="0.0.0.0",
            port=node.port,
            log_level="warning",
            access_log=False,
        ))
        server_thread = threading.Thread(target=ui_server.run, daemon=True, name="uvicorn_server")
        server_thread.start()

        executor = SingleThreadedExecutor()     # what rclpy.spin(node) used
        executor.add_node(node)
        while not stop.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if ui_server is not None and server_thread is not None:
            stop_ui_server(ui_server, server_thread)
        if executor is not None:
            executor.shutdown(timeout_sec=5.0)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def stop_ui_server(server: uvicorn.Server, server_thread: threading.Thread):
    """Stop HTTP/WebSocket handling before tearing down the ROS node."""
    server.should_exit = True
    if server_thread.is_alive():
        server_thread.join(timeout=5.0)
    if server_thread.is_alive():
        server.force_exit = True
        server_thread.join(timeout=5.0)


if __name__ == "__main__":
    main()
