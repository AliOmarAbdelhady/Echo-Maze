#!/usr/bin/env python3
"""
sim_adapter.py - Bridge Node connecting Gazebo ROS 2 simulation with Virtual ESP32 firmware.

Architecture:
    Brain (ROS 2) <-> Bridge (ROS 2/TCP) <-> TCP:5000 <-> Virtual ESP32 Firmware (native)
                                                                 |
                                                          UDP:6000 (HAL)
                                                                 |
                                                                 v
                                                            sim_adapter
                                                                 |
                                                        ROS 2 Topics (/cmd_vel,
                                                              /range_*, /imu)
                                                                 |
                                                                 v
                                                          Gazebo Harmonic Sim
"""

from __future__ import annotations

import json
import math
import os
import select
import socket
import struct
import sys
import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, LaserScan
try:
    from rosgraph_msgs.msg import Clock
except ImportError:
    Clock = None

from echomaze_sim.motor_model import TTMotorModel
import time

from echomaze_sim.sim_hal_wire import PriorityTracker, motor_flags, pack_sensor, parse_motor
from echomaze_sim.sonar_emulator import (
    FirmwareTimedSonarEmulator,
    SequentialSonarEmulator,
    SonarFaultInjector,
    SonarFaultProfile,
    SONAR_ORIGIN_INSET_M,
    nose_range_m,
)

# firmware_pacing (see SimAdapterNode._firmware_allows_datagram): sensor datagrams are paid for with firmware
# loop iterations. At most FW_CREDIT_MAX datagrams may be prepaid; unsolicited datagrams (no firmware loop seen
# for FW_KEEPALIVE_S) run up a debt of at most FW_CREDIT_MIN that later iterations repay before new sends.
FW_CREDIT_MAX = 1
FW_CREDIT_MIN = -4
FW_KEEPALIVE_S = 0.100


class SimAdapterNode(Node):
    """Bridges Gazebo ROS 2 sensor/actuator topics with native firmware via UDP port 6000."""

    def __init__(self):
        super().__init__('sim_adapter_node')

        # Declare parameters
        self.declare_parameter('firmware_host', '127.0.0.1')
        self.declare_parameter('firmware_port', 6000)
        self.declare_parameter('adapter_port', 6001)
        self.declare_parameter('telemetry_rate_hz', 50.0)
        self.declare_parameter('battery_mv', 7400)
        # Sonar timing model: 'firmware' (alias 'firmware_timed') reproduces the real ESP32 sonar schedule (DEFAULT);
        # 'legacy' = old fixed 30 ms clock (stays available explicitly).
        self.declare_parameter('sonar_model', os.environ.get('ECHOMAZE_SONAR_MODEL', 'firmware'))
        self.declare_parameter('sonar_hal_median', True)          # firmware HAL median-of-3 (esp32_sonar.cpp SonarChannel)
        self.declare_parameter('sonar_priority_mode', 'auto')     # auto | firmware | off (see sim_hal_wire.PriorityTracker)
        self.declare_parameter('sonar_trace_path', '')                  # JSONL per-measurement trace (firmware-timed model); live-settable
        # Gazebo sonar origin sits this far behind the chassis face (must match models/echomaze_robot/model.sdf; see
        # sonar_emulator.nose_range_m and test_sonar_near_field.py which checks the SDF).
        self.declare_parameter('sonar_origin_inset_m', SONAR_ORIGIN_INSET_M)
        self.declare_parameter('sonar_tick_hz', 200.0)            # event resolution of the firmware-timed model
        # Firmware pacing (2026-11-27): native_sim consumes ONE sensor datagram per control-loop iteration and
        # sends one motor datagram per iteration. The adapter emits a datagram on every 50 Hz tick and on every
        # completed sonar measurement (67-83/s), so whenever the firmware loop ran slower than that the socket
        # queue grew until the kernel buffer was full and the firmware read sensor state seconds old (traced
        # 2026-11-27: 2356 ms under the browser harness -> watchdog clock jumps and turns running open-loop).
        # With pacing on, every motor datagram grants one sensor datagram: the firmware never gets more
        # datagrams than loop iterations. Off = the old unsolicited stream.
        self.declare_parameter('firmware_pacing', True)
        # Test fault injection (live-settable): see _on_sonar_fault_parameters
        self.declare_parameter('fault.front_blackout_ms', 0.0)            # >0: 100% front dropout for this long, starting now
        self.declare_parameter('fault.front_blackout_on_step_ms', 0.0)    # >0: arm; blackout starts when a >=100 mm range drop appears
        self.declare_parameter('fault.speed_scale', 1.0)                  # multiplies the commanded linear speed (0.5..1.5); NOT a plant change

        self.fw_host = self.get_parameter('firmware_host').get_parameter_value().string_value
        self.fw_port = self.get_parameter('firmware_port').get_parameter_value().integer_value
        self.adapter_port = self.get_parameter('adapter_port').get_parameter_value().integer_value
        rate_hz = self.get_parameter('telemetry_rate_hz').get_parameter_value().double_value
        self.battery_mv = self.get_parameter('battery_mv').get_parameter_value().integer_value

        # Models
        self.motor_model = TTMotorModel()
        self.sonar_faults = self._create_sonar_fault_injector()
        self.sonar_origin_inset_m = float(self.get_parameter('sonar_origin_inset_m').value)
        self.sonar_model = self.get_parameter('sonar_model').get_parameter_value().string_value
        if self.sonar_model == 'firmware':
            self.sonar_model = 'firmware_timed'
        if self.sonar_model == 'firmware_timed':
            self.sonar_emulator = FirmwareTimedSonarEmulator(
                fault_injector=self.sonar_faults,
                hal_median=bool(self.get_parameter('sonar_hal_median').value),
            )
        elif self.sonar_model == 'legacy':
            self.sonar_emulator = SequentialSonarEmulator(
                dead_time_sec=0.030,
                fault_injector=self.sonar_faults,
            )
        else:
            raise ValueError(f"sonar_model must be 'firmware_timed' or 'legacy', got {self.sonar_model!r}")
        self._trace_file = None
        self._set_trace_path(self.get_parameter('sonar_trace_path').get_parameter_value().string_value)
        self.priority = PriorityTracker(self.get_parameter('sonar_priority_mode').get_parameter_value().string_value)
        self.last_triplet = (400, 400, 400)
        # Fault: stall rotation only (motors driven, chassis yaw suppressed) so the
        # firmware turn-timeout failure path can be exercised. Live-settable.
        self.turn_stall = bool(self.declare_parameter('fault.turn_stall', False).value)
        self.speed_scale = 1.0
        self.add_on_set_parameters_callback(self._on_sonar_fault_parameters)

        # State cache
        self.current_heading_cdeg: int = 0
        self.current_gyro_z: int = 0
        self.last_pwm_l: int = 0
        self.last_pwm_r: int = 0
        self.firmware_pacing = bool(self.get_parameter('firmware_pacing').value)
        self._fw_credits = FW_CREDIT_MAX
        self._fw_last_motor_rx = float('-inf')

        # ROS 2 Publishers & Subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        latest_qos = 1
        try:
            from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
            latest_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            )
        except Exception:
            latest_qos = 1

        self.front_scan_sub = self.create_subscription(
            LaserScan, '/range_front', self._front_scan_cb, 10
        )
        self.left_scan_sub = self.create_subscription(
            LaserScan, '/range_left', self._left_scan_cb, 10
        )
        self.right_scan_sub = self.create_subscription(
            LaserScan, '/range_right', self._right_scan_cb, 10
        )
        self.imu_sub = self.create_subscription(
            Imu, '/imu', self._imu_cb, latest_qos
        )
        self.current_sim_time_ms: int = 0
        if Clock is not None:
            self.clock_sub = self.create_subscription(
                Clock, '/clock', self._clock_cb, latest_qos
            )

        # UDP Socket setup
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        try:
            self.sock.bind(('127.0.0.1', self.adapter_port))
            self.get_logger().info(f"SimAdapter bound to UDP 127.0.0.1:{self.adapter_port}")
        except Exception as e:
            # If port 6001 is busy, let OS choose port
            self.sock.bind(('127.0.0.1', 0))
            bound_port = self.sock.getsockname()[1]
            self.get_logger().info(f"SimAdapter bound to ephemeral UDP 127.0.0.1:{bound_port}")

        self.fw_addr = (self.fw_host, self.fw_port)
        self.get_logger().info(f"Targeting firmware HAL at UDP {self.fw_host}:{self.fw_port}")

        # Timer loop for sending telemetry & polling motor PWM
        timer_period = 1.0 / rate_hz
        self.timer = self.create_timer(timer_period, self._tick)
        if self.sonar_model == 'firmware_timed':
            # Event-resolution timer: a completed measurement is sent to the firmware immediately, like the ESP32
            # control task noticing the echo, instead of waiting for the next 50 Hz telemetry tick.
            self.sonar_timer = self.create_timer(1.0 / float(self.get_parameter('sonar_tick_hz').value), self._sonar_tick)

    def _set_trace_path(self, path):
        """(Re)open the per-measurement sonar trace; '' closes it. Rows carry host epoch time so runners can align them."""
        if self._trace_file is not None:
            try: self._trace_file.close()
            except OSError: pass
            self._trace_file = None
        if self.sonar_model == 'firmware_timed':
            self.sonar_emulator.trace_cb = None
        if path and self.sonar_model == 'firmware_timed':
            self._trace_file = open(path, 'a', buffering=1)
            off = time.time() - time.monotonic()
            def cb(rec, f=self._trace_file, off=off):
                rec = dict(rec); rec['te'] = round(rec['t_proc'] + off, 4)
                try: f.write(json.dumps(rec, separators=(',', ':')) + '\n')
                except (ValueError, OSError): pass
            self.sonar_emulator.trace_cb = cb

    def _create_sonar_fault_injector(self) -> SonarFaultInjector:
        seed = self.declare_parameter('sonar.random_seed', 0).value
        profiles = {}
        defaults = {
            'noise_sigma_m': 0.0,
            'dropout_probability': 0.0,
            'stuck_value_m': -1.0,
            'spike_probability': 0.0,
            'spike_delta_m': 0.0,
        }
        for sensor in SonarFaultInjector.SENSOR_NAMES:
            values = {}
            for field, default in defaults.items():
                name = f'sonar.{sensor}.{field}'
                values[field] = self.declare_parameter(name, default).value
            profiles[sensor] = SonarFaultProfile(**values)
        return SonarFaultInjector(profiles=profiles, seed=seed)

    def _on_sonar_fault_parameters(self, parameters):
        updates = []
        new_seed = None
        probability_fields = {'dropout_probability', 'spike_probability'}
        known_fields = {
            'noise_sigma_m', 'dropout_probability', 'stuck_value_m',
            'spike_probability', 'spike_delta_m',
        }

        new_turn_stall = None
        pending_fault = {}
        pending_battery = None
        pending_trace = None
        for parameter in parameters:
            if parameter.name == 'sonar_trace_path':
                if type(parameter.value) is not str:
                    return SetParametersResult(successful=False, reason='sonar_trace_path must be a string')
                if parameter.value and self.sonar_model != 'firmware_timed':
                    return SetParametersResult(successful=False, reason='sonar_trace_path needs sonar_model=firmware_timed')
                pending_trace = parameter.value
                continue
            if parameter.name == 'battery_mv':
                # S6: the value used to be read once at start-up and live changes were silently ignored.
                if type(parameter.value) is not int or not 3000 <= parameter.value <= 12600:
                    return SetParametersResult(successful=False, reason='battery_mv must be an integer within 3000..12600')
                pending_battery = parameter.value
                continue
            if parameter.name in ('fault.front_blackout_ms', 'fault.front_blackout_on_step_ms', 'fault.speed_scale'):
                value = parameter.value
                if type(value) not in (int, float) or not math.isfinite(float(value)):
                    return SetParametersResult(successful=False, reason=f'{parameter.name} must be a finite number')
                value = float(value)
                if parameter.name == 'fault.speed_scale' and not 0.5 <= value <= 1.5:
                    return SetParametersResult(successful=False, reason='fault.speed_scale must be within 0.5..1.5')
                if parameter.name != 'fault.speed_scale' and not 0.0 <= value <= 10000.0:
                    return SetParametersResult(successful=False, reason=f'{parameter.name} must be within 0..10000 ms')
                if self.sonar_model != 'firmware_timed' and parameter.name != 'fault.speed_scale' and value > 0:
                    return SetParametersResult(successful=False, reason='front blackout needs sonar_model=firmware_timed')
                pending_fault[parameter.name] = value
                continue
            if parameter.name == 'fault.turn_stall':
                if type(parameter.value) is not bool:
                    return SetParametersResult(successful=False, reason='fault.turn_stall must be a bool')
                new_turn_stall = parameter.value
                continue
            if parameter.name == 'sonar.random_seed':
                if type(parameter.value) is not int:
                    return SetParametersResult(successful=False, reason='sonar.random_seed must be an integer')
                new_seed = parameter.value
                continue

            parts = parameter.name.split('.')
            if len(parts) != 3 or parts[0] != 'sonar':
                continue
            _, sensor, field = parts
            if sensor not in SonarFaultInjector.SENSOR_NAMES or field not in known_fields:
                return SetParametersResult(successful=False, reason=f'unknown sonar fault parameter: {parameter.name}')
            value = parameter.value
            if type(value) not in (int, float) or not math.isfinite(float(value)):
                return SetParametersResult(successful=False, reason=f'{parameter.name} must be a finite number')
            value = float(value)
            if field in probability_fields and not 0.0 <= value <= 1.0:
                return SetParametersResult(successful=False, reason=f'{parameter.name} must be between 0 and 1')
            if field == 'noise_sigma_m' and value < 0.0:
                return SetParametersResult(successful=False, reason=f'{parameter.name} must be non-negative')
            if field == 'stuck_value_m' and value < -1.0:
                return SetParametersResult(successful=False, reason=f'{parameter.name} must be -1 (disabled) or non-negative')
            updates.append((sensor, field, value))

        for sensor, field, value in updates:
            setattr(self.sonar_faults.profiles[sensor], field, value)
        if new_seed is not None:
            self.sonar_faults.set_seed(new_seed)
        if new_turn_stall is not None:
            self.turn_stall = new_turn_stall
        if pending_trace is not None:
            try:
                self._set_trace_path(pending_trace)
            except OSError as e:
                return SetParametersResult(successful=False, reason=f'cannot open sonar trace: {e}')
        if pending_battery is not None:
            self.battery_mv = pending_battery      # used by the next sensor datagram (vbat) and the motor model
        now = time.monotonic()
        for name, value in pending_fault.items():
            if name == 'fault.speed_scale':
                self.speed_scale = value
            elif name == 'fault.front_blackout_ms':
                if value > 0: self.sonar_emulator.blackout.start(now, value)
            elif name == 'fault.front_blackout_on_step_ms':
                self.sonar_emulator.blackout.arm_on_step(value)
        return SetParametersResult(successful=True)

    def _extract_min_range(self, msg: LaserScan) -> Optional[float]:
        """Nearest valid range from the chassis face in metres (None = no echo); see sonar_emulator.nose_range_m."""
        return nose_range_m(msg.ranges, msg.range_min, msg.range_max, self.sonar_origin_inset_m)

    def _front_scan_cb(self, msg: LaserScan):
        r = self._extract_min_range(msg)
        self.sonar_emulator.update_raw_range("front", r)

    def _left_scan_cb(self, msg: LaserScan):
        r = self._extract_min_range(msg)
        self.sonar_emulator.update_raw_range("left", r)

    def _right_scan_cb(self, msg: LaserScan):
        r = self._extract_min_range(msg)
        self.sonar_emulator.update_raw_range("right", r)

    def _clock_cb(self, msg: Clock):
        self.current_sim_time_ms = int(msg.clock.sec * 1000 + msg.clock.nanosec // 1_000_000)

    def _imu_cb(self, msg: Imu):
        # Quaternion to Yaw
        q = msg.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw_rad = math.atan2(siny_cosp, cosy_cosp)

        # Yaw in centidegrees (-18000 to +18000)
        yaw_deg = math.degrees(yaw_rad)
        self.current_heading_cdeg = int(yaw_deg * 100.0)

        # Angular velocity around Z in centidegrees/s
        gyro_z_dps = math.degrees(msg.angular_velocity.z)
        # The SIM_HAL packet carries gyro rate as signed int16 centidegrees/sec.
        # Clamp to its representable range so a transient Gazebo impulse cannot
        # kill the adapter with struct.error and silently stop sensor telemetry.
        self.current_gyro_z = max(-32768, min(32767, int(gyro_z_dps * 100.0)))

    def _note_firmware_iteration(self):
        """One motor datagram = one finished firmware control-loop iteration = credit for one sensor datagram."""
        self._fw_last_motor_rx = time.monotonic()
        self._fw_credits = min(FW_CREDIT_MAX, self._fw_credits + 1)

    def _firmware_allows_datagram(self) -> bool:
        """firmware_pacing: may this sensor datagram go out now?

        The firmware reads one datagram per loop iteration. A datagram is sent only against a credit earned
        by a finished iteration, so its socket queue stays at most one or two datagrams deep. Credits may go
        negative (unsolicited sends below) and are then repaid before anything else is sent, which drains a
        queue left over from a stall. While no firmware loop is seen at all (firmware not up yet, or gone),
        the adapter streams unsolicited like it always did, so a starting firmware learns the peer address
        (`sendOutputs` needs one datagram first)."""
        if not self.firmware_pacing:
            return True
        if time.monotonic() - self._fw_last_motor_rx > FW_KEEPALIVE_S:
            self._fw_credits = max(FW_CREDIT_MIN, self._fw_credits - 1)
            return True
        if self._fw_credits < 1:
            return False
        self._fw_credits -= 1
        return True

    def _poll_motor_datagrams(self):
        """Receive the firmware's motor PWM datagrams: apply them to /cmd_vel and grant pacing credit."""
        while True:
            try:
                data, _ = self.sock.recvfrom(64)
            except BlockingIOError:
                return
            except Exception as e:
                self.get_logger().warn(f"Error receiving motor UDP packet: {e}")
                return
            if len(data) >= 4:
                # Packet layout: [pwm_l (int16 LE), pwm_r (int16 LE)] (+ optional flags byte, bit0 = front priority)
                pwm_l, pwm_r, prio_flag = parse_motor(data)
                self.priority.update(time.monotonic(), pwm_l, pwm_r, prio_flag)
                self.priority.update_flags(motor_flags(data))
                self.last_pwm_l = pwm_l
                self.last_pwm_r = pwm_r

                # Compute chassis Twist using TT motor model
                v_batt = self.battery_mv / 1000.0
                v_x, omega_z = self.motor_model.diff_drive_kinematics(pwm_l, pwm_r, v_batt)
                v_x *= self.speed_scale   # fault.speed_scale test injection (1.0 = unchanged)

                if self.turn_stall:
                    omega_z = 0.0  # rotation stalled; translation unaffected
                twist = Twist()
                twist.linear.x = float(v_x)
                twist.angular.z = float(omega_z)
                self.cmd_vel_pub.publish(twist)
                self._note_firmware_iteration()

    def _tick(self):
        """Execute one simulation cycle: receive motor PWM, transmit sensor telemetry."""
        self._poll_motor_datagrams()

        # 2. Advance sonar emulator and transmit the periodic telemetry datagram
        self._send_sensor_datagram()

    def _advance_sonar(self):
        now = time.monotonic()
        if self.sonar_model == 'firmware_timed':
            self.sonar_emulator.set_front_priority(self.priority.priority(now))
            self.sonar_emulator.set_front_only(self.priority.front_only)
        self.last_triplet = self.sonar_emulator.step(now)

    def _send_sensor_datagram(self):
        # A withheld datagram costs nothing: the next one carries the newest state (see _firmware_allows_datagram).
        if not self._firmware_allows_datagram():
            return False
        self._advance_sonar()
        f_mm, l_mm, r_mm = self.last_triplet
        # Telemetry packet for firmware (see SIM_HAL.md). The firmware-timed model appends front_gen, which only
        # increments on a NEW valid front measurement; legacy firmware ignores trailing bytes.
        front_gen = self.sonar_emulator.front_gen if self.sonar_model == 'firmware_timed' else None
        sim_time_ms = self.current_sim_time_ms if self.current_sim_time_ms > 0 else None
        telemetry_bytes = pack_sensor(f_mm, l_mm, r_mm, self.current_heading_cdeg, self.current_gyro_z,
                                      self.battery_mv, front_gen, sim_time_ms)
        try:
            self.sock.sendto(telemetry_bytes, self.fw_addr)
            return True
        except Exception as e:
            self.get_logger().debug(f"Failed to send telemetry UDP: {e}")
            return False

    def _sonar_tick(self):
        # Poll the motor socket here too (not only at 50 Hz): a firmware iteration that finished since the
        # last tick reopens pacing within one sonar tick, so a new measurement still goes out immediately.
        self._poll_motor_datagrams()
        self._advance_sonar()
        if self.sonar_emulator.pop_new_sample():
            self._send_sensor_datagram()

    def destroy_node(self):
        try:
            if hasattr(self, 'sock') and self.sock is not None:
                self.sock.close()
        except (AttributeError, OSError) as e:
            # Expected benign teardown conditions (e.g. already closed socket, EBADF)
            if hasattr(self, 'get_logger'):
                self.get_logger().debug(f"Benign socket close on destroy: {e}")
        except Exception as e:
            # Unexpected teardown exception: log diagnostic without masking super().destroy_node()
            if hasattr(self, 'get_logger'):
                self.get_logger().warning(f"Unexpected error closing socket during destroy_node: {e}")
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SimAdapterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
