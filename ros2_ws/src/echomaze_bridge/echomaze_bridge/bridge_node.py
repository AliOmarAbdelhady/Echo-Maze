"""
bridge_node.py
~~~~~~~~~~~~~~
Authoritative ROS 2 bridge node for EchoMaze speaking protocol v2 over TCP.
Publishes standard sensor topics (IMU, Range x3, BatteryState, Diagnostics, RobotState)
and provides services/actions for arming, disarming, estop, teleop, and primitives.
"""

from __future__ import annotations
from datetime import datetime, timezone
import json
import math
import sys
import threading
import time
import traceback
from typing import Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, Imu, Range
from std_msgs.msg import Header, String
from std_srvs.srv import SetBool, Trigger

from echomaze_interfaces.action import ExecutePrimitive
from echomaze_interfaces.msg import CellObs
from echomaze_interfaces.srv import CmdWheels

from echomaze_proto.constants import RobotState
from echomaze_proto.messages import (
    CellObsMsg,
    PrimitiveDoneMsg,
    PrimitiveFailedMsg,
    TelemetryMsg,
)
from .tcp_client import EchoMazeTcpClient


def euler_to_quaternion(yaw_rad: float) -> tuple[float, float, float, float]:
    half = yaw_rad * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def geometry_from_json(text: str) -> Optional[tuple[int, int]]:
    """(inner_mm, pitch_mm) from the brain's latched /maze/geometry JSON, or None if unusable.

    The firmware range check (cell_geometry.h) is the authority; this only rejects garbage.
    """
    try:
        d = json.loads(text)
        inner = int(round(float(d["inner_mm"])))
        pitch = int(round(float(d["pitch_mm"])))
    except (ValueError, TypeError, KeyError):
        return None
    if inner <= 0 or pitch < inner:
        return None
    return inner, pitch


FAULT_FLAG_OBSTACLE = 0x02  # TelemetryMsg.fault_flags bit (PROTOCOL.md)


def applied_wheels_snapshot(cmd, rejection, fault_flags, now, grace_ms=150.0):
    """Firmware-APPLIED wheels PWM estimate for the manual path (design decision
    2026-11-18: never show the requested value as if applied).

    Sources of truth, all observable at the bridge:
      - a rejection (ERROR ref CMD_WHEELS) newer than the last command means the
        firmware REFUSED it: motors 0, blocked="refused";
      - the telemetry OBSTACLE fault flag with a forward command inside its TTL:
        the manual sonar gate zeroes output silently mid-lease: motors 0,
        blocked="obstacle";
      - a command inside its TTL with neither: applied = the commanded pair;
      - anything older than TTL+grace: the wheels watchdog has cut the motors.

    The obstacle flag only ever blocks FORWARD, so reverse/turn commands still
    report the commanded (applied) values.
    """
    if not cmd:
        return {"l": 0, "r": 0, "blocked": "", "age_ms": None}
    age_ms = max(0.0, (now - cmd["t"]) * 1000.0)
    # The manual gate blocks net FORWARD motion only; a pivot turn (l = -r) or a
    # reverse command is never zeroed by the obstacle flag.
    forward = (cmd["l"] + cmd["r"]) > 0
    refused = bool(rejection and rejection["t"] > cmd["t"])
    expired = age_ms > cmd["ttl_ms"] + grace_ms
    if refused:
        return {"l": 0, "r": 0, "blocked": "refused", "age_ms": round(age_ms, 1)}
    if forward and (fault_flags & FAULT_FLAG_OBSTACLE) and not expired:
        return {"l": 0, "r": 0, "blocked": "obstacle", "age_ms": round(age_ms, 1)}
    if expired:
        return {"l": 0, "r": 0, "blocked": "", "age_ms": round(age_ms, 1)}
    return {"l": cmd["l"], "r": cmd["r"], "blocked": "", "age_ms": round(age_ms, 1)}


class EchoMazeBridgeNode(Node):
    def __init__(self, host: Optional[str] = None, port: Optional[int] = None):
        super().__init__("echomaze_bridge")

        # Declare parameters
        self.declare_parameter("host", "echomaze.local")
        self.declare_parameter("port", 5000)
        self.declare_parameter("reconnect_min_backoff", 0.5)
        self.declare_parameter("reconnect_max_backoff", 5.0)
        self.declare_parameter("wheel_track", 0.16)
        self.declare_parameter("max_speed_mps", 0.5)
        # Heartbeat to the firmware (its link watchdog timeout is 200 ms): default 20 Hz.
        self.declare_parameter("heartbeat_hz", 20.0)
        # What paces that heartbeat: "wall" (hardware; default) or "firmware" (Gazebo stack only, set by
        # scripts/e2e_up.sh). See HEARTBEAT_CLOCKS in tcp_client.py.
        self.declare_parameter("heartbeat_clock", "wall")
        # /robot_state is re-published at this rate (latest firmware state) so UIs never lag telemetry.
        self.declare_parameter("state_publish_hz", 20.0)
        # Horn lease per /horn on=true call (protocol v2.4 CMD_HORN). The apps repeat on=true every 150 ms
        # while the button is held, so 400 ms survives two lost repeats and a lost release ends within 400 ms.
        self.declare_parameter("horn_ttl_ms", 400)
        # Owner decision 2026-12-09: the car is always armed. The firmware boots DISARMED and drops to FAULT_LINK
        # when its 200 ms link watchdog fires (motors stop); the bridge sends ARM again from those two states,
        # at most once per auto_arm_retry_s. FAULT_ESTOP (latched) and sensor faults are never cleared here:
        # a mission tap clears an E-STOP (gateway _ensure_armed).
        self.declare_parameter("always_armed", True)
        self.declare_parameter("auto_arm_retry_s", 1.0)

        self.host = host if host is not None else self.get_parameter("host").get_parameter_value().string_value
        self.port = port if port is not None else self.get_parameter("port").get_parameter_value().integer_value
        min_backoff = self.get_parameter("reconnect_min_backoff").get_parameter_value().double_value
        max_backoff = self.get_parameter("reconnect_max_backoff").get_parameter_value().double_value
        self.wheel_track = self.get_parameter("wheel_track").get_parameter_value().double_value
        self.max_speed_mps = self.get_parameter("max_speed_mps").get_parameter_value().double_value
        self.heartbeat_hz = self.get_parameter("heartbeat_hz").get_parameter_value().double_value
        self.heartbeat_clock = self.get_parameter("heartbeat_clock").get_parameter_value().string_value
        self.horn_ttl_ms = int(self.get_parameter("horn_ttl_ms").get_parameter_value().integer_value)
        self.always_armed = bool(self.get_parameter("always_armed").value)
        self.auto_arm_retry_s = float(self.get_parameter("auto_arm_retry_s").value)
        self._last_auto_arm = float("-inf")
        self.auto_arm_count = 0

        self.get_logger().info(f"Initializing echomaze_bridge targeting {self.host}:{self.port}")

        # Callback groups
        self.cb_group = ReentrantCallbackGroup()

        # Publishers
        self.pub_imu = self.create_publisher(Imu, "/imu", 10)
        self.pub_range_front = self.create_publisher(Range, "/range/front", 10)
        self.pub_range_left = self.create_publisher(Range, "/range/left", 10)
        self.pub_range_right = self.create_publisher(Range, "/range/right", 10)
        self.pub_battery = self.create_publisher(BatteryState, "/battery_state", 10)
        self.pub_diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.pub_robot_state = self.create_publisher(String, "/robot_state", 10)
        self.pub_cell_obs = self.create_publisher(CellObs, "/cell_obs", 10)
        # Manual teleop mirror: every /cmd_wheels (ui_bridge teleop with lease+TTL; the ONLY
        # manual path) is echoed here as a Twist so observers (the brain's pose tracker)
        # can dead-reckon manual driving without tapping the service. Autonomy motion
        # (primitives) NEVER appears on this topic. Conversion matches ui_bridge
        # _apply_teleop: pwm 255 <-> max_speed_mps, differential over wheel_track.
        self.pub_manual_drive = self.create_publisher(Twist, "/manual/drive", 20)
        # Firmware-APPLIED wheels PWM + blocked reason (JSON String), republished with
        # every telemetry frame. The requested command alone is NOT what the motors do
        # (the manual obstacle gate / BAD_STATE refusals zero it) and the UI must never
        # display requested-as-applied again (design decision 2026-11-18).
        self.pub_manual_wheels = self.create_publisher(String, "/manual_wheels", 20)

        # Services
        self.srv_arm = self.create_service(Trigger, "/arm", self._handle_arm, callback_group=self.cb_group)
        self.srv_disarm = self.create_service(Trigger, "/disarm", self._handle_disarm, callback_group=self.cb_group)
        self.srv_estop = self.create_service(Trigger, "/estop", self._handle_estop, callback_group=self.cb_group)
        self.srv_cmd_wheels = self.create_service(CmdWheels, "/cmd_wheels", self._handle_cmd_wheels, callback_group=self.cb_group)
        # Horn: data=true sounds it for horn_ttl_ms (renewed by every call), data=false stops it. Any robot state.
        self.srv_horn = self.create_service(SetBool, "/horn", self._handle_horn, callback_group=self.cb_group)

        # NO /cmd_vel subscription. /cmd_vel is the sim_adapter's OUTPUT to Gazebo (it republishes the firmware's own
        # motor PWM as a Twist). Listening to it fed the firmware's motor output back to it as CMD_WHEELS: ~20
        # BAD_STATE errors per stack while DISARMED and a possible extra drive after a primitive (E2E 2026-11-16).
        # Wheel commands come ONLY from /cmd_wheels (ui_bridge teleop with lease + TTL).

        # Action Server for ExecutePrimitive
        self.action_server = ActionServer(
            self,
            ExecutePrimitive,
            "/execute_primitive",
            execute_callback=self._execute_primitive_callback,
            cancel_callback=self._cancel_primitive,
            callback_group=self.cb_group,
        )

        # State tracking
        self.last_state_str = "DISARMED"
        self.is_connected = False
        self.last_fault_flags = 0
        # Owner's cell size (brain /brain/configure -> latched /maze/geometry). Sent to the firmware
        # as SET_GEOMETRY (protocol v2.3) on every handshake and on every change, so the car's
        # travel time, front stop and centring always match the maze the planner uses.
        self._geometry: Optional[tuple[int, int]] = None
        self._geometry_lock = threading.Lock()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.sub_geometry = self.create_subscription(String, "/maze/geometry", self._on_geometry, latched)

        # Initialize TCP Client
        self.client = EchoMazeTcpClient(
            host=self.host,
            port=self.port,
            heartbeat_hz=self.heartbeat_hz,
            heartbeat_clock=self.heartbeat_clock,
            min_backoff_s=min_backoff,
            max_backoff_s=max_backoff,
            on_telemetry=self._on_telemetry,
            on_cell_obs=self._on_cell_obs,
            on_connection_change=self._on_connection_change,
        )
        self.client.start()
        hz = max(1.0, self.get_parameter("state_publish_hz").get_parameter_value().double_value)
        self._state_timer = self.create_timer(1.0 / hz, self._republish_state)

    def _republish_state(self):
        if self.is_connected or self.client.is_connected:
            msg = String()
            msg.data = self.last_state_str
            self.pub_robot_state.publish(msg)

    def emergency_close(self):
        """SIGINT/SIGTERM: DISARM + close TCP first (robot stops within ms), ROS shutdown afterwards."""
        self.client.emergency_close()

    def destroy_node(self):
        self.client.stop()
        super().destroy_node()

    def _on_connection_change(self, connected: bool):
        self.is_connected = connected
        self.get_logger().info(f"Robot connection status: {'CONNECTED' if connected else 'DISCONNECTED'}")
        if connected:
            self._push_geometry()

    def _on_geometry(self, msg: String):
        geom = geometry_from_json(msg.data)
        if geom is None:
            self.get_logger().warning(f"Ignoring unusable /maze/geometry: {msg.data!r}")
            return
        with self._geometry_lock:
            self._geometry = geom
        self._push_geometry()

    def _push_geometry(self) -> bool:
        with self._geometry_lock:
            geom = self._geometry
        if geom is None or not self.client.is_connected:
            return False
        if not self.client.supports_geometry:
            self.get_logger().warning("Firmware predates protocol v2.3: cell size stays at its compiled default")
            return False
        ok = self.client.send_geometry(*geom)
        self.get_logger().info(f"SET_GEOMETRY inner={geom[0]} mm pitch={geom[1]} mm -> {'sent' if ok else 'FAILED'}")
        return ok

    def _on_telemetry(self, t: TelemetryMsg):
        now = self.get_clock().now().to_msg()

        # 1. IMU
        imu_msg = Imu()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = "imu_link"

        yaw_rad = math.radians(t.yaw / 100.0)
        qx, qy, qz, qw = euler_to_quaternion(yaw_rad)
        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw

        imu_msg.angular_velocity.z = math.radians(t.gyro_z / 100.0)
        imu_msg.linear_acceleration.x = (t.accel_x / 1000.0) * 9.80665
        imu_msg.linear_acceleration.y = (t.accel_y / 1000.0) * 9.80665
        self.pub_imu.publish(imu_msg)

        # 2. Ranges (Front, Left, Right)
        # Helper to make range msg
        def make_range(frame_id: str, dist_mm: int) -> Range:
            r = Range()
            r.header.stamp = now
            r.header.frame_id = frame_id
            r.radiation_type = Range.ULTRASOUND
            r.field_of_view = 0.26  # ~15 deg
            r.min_range = 0.02
            r.max_range = 4.0
            if dist_mm == 0xFFFF or dist_mm < 0:
                r.range = float("inf")
            else:
                r.range = dist_mm / 1000.0
            return r

        self.pub_range_front.publish(make_range("sonar_front", t.front_range_mm))

        left_dist = getattr(t, "left_range_mm", getattr(t, "left_ir", 0))
        self.pub_range_left.publish(make_range("sonar_left", left_dist))

        right_dist = getattr(t, "right_range_mm", getattr(t, "right_ir", 0))
        self.pub_range_right.publish(make_range("sonar_right", right_dist))

        # 3. BatteryState
        bat = BatteryState()
        bat.header.stamp = now
        bat.voltage = t.battery_mv / 1000.0
        # 2S LiPo: nominal 7.4V, empty 6.0V, full 8.4V
        pct = max(0.0, min(1.0, (bat.voltage - 6.0) / 2.4))
        bat.percentage = pct
        bat.present = True
        self.pub_battery.publish(bat)

        # 4. Robot State
        state_names = {
            RobotState.DISARMED: "DISARMED",
            RobotState.ARMED: "ARMED",
            RobotState.FAULT_LINK: "FAULT_LINK",
            RobotState.FAULT_SENSOR: "FAULT_SENSOR",
            RobotState.FAULT_ESTOP: "FAULT_ESTOP",
        }
        state_str = state_names.get(t.state, f"UNKNOWN_{t.state}")
        self.last_state_str = state_str
        self._maybe_auto_arm(state_str)
        state_msg = String()
        state_msg.data = state_str
        self.pub_robot_state.publish(state_msg)

        # 4b. Firmware-applied manual wheels (honest PWM for the UI; see
        # applied_wheels_snapshot). Published with telemetry so the UI never lags.
        self.last_fault_flags = t.fault_flags
        snap = applied_wheels_snapshot(
            self.client.last_wheels_command(), self.client.wheels_rejection(),
            self.last_fault_flags, time.monotonic(),
        )
        wheels_msg = String()
        wheels_msg.data = json.dumps(snap)
        self.pub_manual_wheels.publish(wheels_msg)

        # 5. Diagnostics
        diag_arr = DiagnosticArray()
        diag_arr.header.stamp = now
        diag_status = DiagnosticStatus()
        diag_status.name = "echomaze_hardware"
        diag_status.hardware_id = "ESP32-WROOM-32"
        diag_status.level = DiagnosticStatus.OK if t.state in (RobotState.ARMED, RobotState.DISARMED) else DiagnosticStatus.ERROR
        diag_status.message = state_str
        diag_status.values = [
            KeyValue(key="uptime_ms", value=str(t.t_ms)),
            KeyValue(key="fault_flags", value=f"0x{t.fault_flags:02X}"),
            KeyValue(key="battery_mv", value=str(t.battery_mv)),
            KeyValue(key="front_range_mm", value=str(t.front_range_mm)),
            KeyValue(key="left_range_mm", value=str(left_dist)),
            KeyValue(key="right_range_mm", value=str(right_dist)),
        ]
        diag_arr.status.append(diag_status)
        self.pub_diagnostics.publish(diag_arr)

    def _on_cell_obs(self, obs: CellObsMsg):
        msg = CellObs()
        msg.cell_x = obs.cell_x
        msg.cell_y = obs.cell_y
        msg.heading = obs.heading
        msg.walls = obs.walls
        msg.confidence_left = obs.confidence_left
        msg.confidence_front = obs.confidence_front
        msg.confidence_right = obs.confidence_right
        self.pub_cell_obs.publish(msg)

    AUTO_ARM_STATES = ("DISARMED", "FAULT_LINK")

    def _maybe_auto_arm(self, state_str: str) -> bool:
        """Keep the car armed: ARM from DISARMED (boot) or FAULT_LINK (link watchdog), rate-limited."""
        if not self.always_armed or state_str not in self.AUTO_ARM_STATES:
            return False
        now = time.monotonic()
        if now - self._last_auto_arm < self.auto_arm_retry_s:
            return False
        self._last_auto_arm = now
        ok = self.client.send_arm(session_id=int(time.time()) & 0xFFFFFFFF)
        if ok:
            self.auto_arm_count += 1
            self.get_logger().info(f"always armed: car was {state_str}, ARM sent")
        return ok

    def _handle_arm(self, request, response):
        ok = self.client.send_arm(session_id=int(time.time()) & 0xFFFFFFFF)
        response.success = ok
        if ok:
            response.message = "Arm command transmitted"
        elif self.client.protocol_error:
            response.message = self.client.protocol_error
        else:
            response.message = "Compatible firmware handshake incomplete; require EchoMaze protocol v2.2 or newer"
        return response

    def _handle_disarm(self, request, response):
        ok = self.client.send_disarm(reason=0)
        response.success = ok
        response.message = "Disarm command transmitted" if ok else "Failed to transmit disarm command"
        return response

    def _handle_estop(self, request, response):
        ok = self.client.send_estop(source=0)
        response.success = ok
        response.message = "ESTOP command transmitted" if ok else "Failed to transmit ESTOP"
        return response

    def _handle_cmd_wheels(self, request, response):
        if self.last_state_str != "ARMED":
            # Nothing may send wheel commands while the robot is not ARMED (firmware answers BAD_STATE anyway).
            response.success = False
            response.message = f"wheel command refused: robot state is {self.last_state_str}, not ARMED"
            return response
        ok = self.client.send_cmd_wheels(request.left, request.right, request.ttl_ms)
        # Mirror the manual command for pose observers (zeros included: they end a drive).
        t = Twist()
        scale = self.max_speed_mps / 255.0
        t.linear.x = 0.5 * (request.left + request.right) * scale
        t.angular.z = (request.right - request.left) * scale / self.wheel_track
        self.pub_manual_drive.publish(t)
        response.success = ok
        response.message = "Wheels command sent" if ok else "Failed to send wheels command"
        return response

    def _handle_horn(self, request, response):
        if not self.client.is_connected:
            response.success = False
            response.message = "horn refused: robot not connected"
            return response
        if not self.client.supports_horn:
            response.success = False
            response.message = "horn unavailable: firmware has no buzzer (needs protocol v2.4 and PIN_BUZZER wired)"
            return response
        ok = self.client.send_horn(bool(request.data), self.horn_ttl_ms)
        response.success = ok
        response.message = ("Horn on" if request.data else "Horn off") if ok else "Failed to send horn command"
        return response

    def _cancel_primitive(self, goal_handle):
        if goal_handle.request.primitive_type == 5:  # STOP is already stationary
            return CancelResponse.REJECT
        return CancelResponse.ACCEPT

    def _execute_primitive_callback(self, goal_handle):
        req = goal_handle.request
        self.get_logger().info(f"Executing primitive {req.primitive_type} (param={req.param}, req_id={req.request_id})")

        res_dict = self.client.execute_primitive_sync(
            request_id=req.request_id,
            primitive_type=req.primitive_type,
            param=req.param,
            timeout=15.0,
            cancel_requested=(lambda: goal_handle.is_cancel_requested) if req.primitive_type != 5 else None,
        )

        result = ExecutePrimitive.Result()
        result.success = res_dict.get("success", False)
        result.request_id = req.request_id
        result.primitive_type = req.primitive_type
        result.ticks_traveled = res_dict.get("ticks_traveled", 0)
        result.reason = res_dict.get("reason", 0)

        if result.success:
            goal_handle.succeed()
        elif res_dict.get("cancelled"):
            goal_handle.canceled()
        else:
            goal_handle.abort()

        return result


class _MultiThreadedSpin:
    """rclpy-module-like adapter: spins the node on a MultiThreadedExecutor.

    The ExecutePrimitive action callback blocks until PRIMITIVE_DONE (up to 15 s). On the default
    SingleThreadedExecutor that starves /arm, /disarm, /estop and /cmd_wheels for the whole move (E2E S10:
    ARM answered 504 while a primitive ran; the ESTOP service could not run until the move ended).
    """

    def __init__(self, num_threads: int = 4):
        self.num_threads = num_threads

    def ok(self):
        return rclpy.ok()

    def spin(self, node):
        from rclpy.executors import MultiThreadedExecutor
        executor = MultiThreadedExecutor(num_threads=self.num_threads)
        executor.add_node(node)
        try:
            executor.spin()
        finally:
            executor.shutdown()


def run_spin_worker(node, rclpy_module=None, stderr=None) -> None:
    """Spins node, catching expected shutdown while catching and safely reporting unexpected runtime exceptions."""
    if rclpy_module is None:
        rclpy_module = _MultiThreadedSpin()
    if stderr is None:
        stderr = sys.stderr
    try:
        from rclpy.executors import ExternalShutdownException
    except ImportError:
        ExternalShutdownException = type("ExternalShutdownException", (Exception,), {})

    try:
        rclpy_module.spin(node)
    except ExternalShutdownException:
        pass
    except Exception as exc:
        is_ok = True
        try:
            is_ok = rclpy_module.ok()
        except Exception:
            is_ok = False
        if not is_ok:
            pass
        else:
            ts = datetime.now(timezone.utc).isoformat()
            stderr.write(f"[{ts}] [ERROR] bridge_node: Unexpected runtime exception in rclpy.spin: {exc}\n")
            traceback.print_exc(file=stderr)
            try:
                node.emergency_close()
            except Exception as close_exc:
                stderr.write(f"[{ts}] [ERROR] bridge_node: Emergency close failed during spin error recovery: {close_exc}\n")


def main(args=None):
    import signal
    from rclpy.signals import SignalHandlerOptions

    # We own SIGINT/SIGTERM. Block them in every thread and consume them in the MAIN thread with
    # sigtimedwait, while rclpy spins in a worker: on a signal the robot is told to stop FIRST
    # (DISARM, heartbeats off, TCP closed) and only then ROS is shut down. No traceback.
    sigs = {signal.SIGINT, signal.SIGTERM}
    signal.pthread_sigmask(signal.SIG_BLOCK, sigs)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = EchoMazeBridgeNode()

    def _spin():
        run_spin_worker(node)

    spin_thread = threading.Thread(target=_spin, daemon=True, name="rclpy_spin")
    spin_thread.start()
    try:
        while spin_thread.is_alive():
            if signal.sigtimedwait(sigs, 0.05) is not None:
                node.emergency_close()          # 1. DISARM + close the socket right now
                break
    finally:
        try:
            if rclpy.ok():
                rclpy.shutdown()                # 2. then tear down ROS
        except Exception:
            pass
        spin_thread.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:
            pass


if __name__ == "__main__":
    main()
