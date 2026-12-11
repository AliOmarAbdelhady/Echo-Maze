"""
constants.py
~~~~~~~~~~~~
Canonical constants, message IDs, bitmasks, and enums for EchoMaze Wire Protocol v2.2.
Target: ESP32 Robot <-> Laptop ROS 2 Bridge over Wi-Fi TCP (Port 5000).
"""

from __future__ import annotations
from enum import IntEnum

# Protocol Version (v2.4; frame version remains the major byte). v2.3 adds SET_GEOMETRY (0x10) and CAP_GEOMETRY;
# v2.4 adds CMD_HORN (0x11) and CAP_HORN.
PROTOCOL_VERSION: int = 2
PROTOCOL_MINOR_VERSION: int = 4
PROTOCOL_VERSION_STR: str = "2.4"

# Delimiter Byte
DELIMITER_BYTE: int = 0x00

# TCP Port & Defaults
DEFAULT_TCP_PORT: int = 5000
MDNS_HOSTNAME: str = "echomaze.local"
HEARTBEAT_CADENCE_HZ: float = 10.0
HEARTBEAT_INTERVAL_MS: int = 100
WATCHDOG_TIMEOUT_MS: int = 350
TELEMETRY_CADENCE_HZ: float = 50.0


class MsgId(IntEnum):
    HELLO = 0x01
    HELLO_ACK = 0x02
    HEARTBEAT = 0x03
    ARM = 0x04
    DISARM = 0x05
    ESTOP = 0x06
    SET_MODE = 0x07
    CMD_WHEELS = 0x08
    CMD_PRIMITIVE = 0x09
    PRIMITIVE_DONE = 0x0A
    PRIMITIVE_FAILED = 0x0B
    TELEMETRY = 0x0C
    CELL_OBS = 0x0D
    LOG = 0x0E
    ERROR = 0x0F
    SET_GEOMETRY = 0x10      # v2.3: maze cell geometry chosen by the owner
    CMD_HORN = 0x11          # v2.4: hold-to-sound horn (buzzer) with a lease TTL


class Capability(IntEnum):
    ENCODERS = 1 << 0       # 0x0001: Wheel encoders present
    FRONT_SONAR = 1 << 1    # 0x0002: Front HC-SR04 ultrasonic rangefinder
    SIDE_SONAR = 1 << 2     # 0x0004: Left and right HC-SR04 ultrasonic rangefinders (v2.1)
    SIDE_IR = 1 << 2        # 0x0004: Backward compatibility alias
    IMU = 1 << 3            # 0x0008: MPU6050 6-DOF IMU
    BATTERY_MON = 1 << 4    # 0x0010: Battery voltage ADC monitoring
    PRIMITIVES = 1 << 5     # 0x0020: Onboard cell primitive executor
    SPEED_PID = 1 << 6      # 0x0040: Closed-loop wheel velocity control
    GEOMETRY = 1 << 7       # 0x0080: accepts SET_GEOMETRY (runtime cell size, v2.3)
    HORN = 1 << 8           # 0x0100: horn buzzer fitted, accepts CMD_HORN (v2.4)


class DriveMode(IntEnum):
    MANUAL_PWM = 0          # Direct signed PWM (-255..255)
    SPEED_CLOSED_LOOP = 1   # Linear/angular velocity PID control
    PRIMITIVE = 2           # Discrete Micromouse cell stepping


class PrimitiveType(IntEnum):
    FWD_CELL = 1            # Step forward n cells
    TURN_L90 = 2            # In-place turn left 90 deg
    TURN_R90 = 3            # In-place turn right 90 deg
    TURN_180 = 4            # In-place turn 180 deg
    STOP = 5                # Controlled brake and hold cell center
    RECENTRE = 6            # Brain-requested fore-aft re-centre against the front wall (no heading change)


class PrimitiveFailReason(IntEnum):
    OBSTACLE_BLOCKED = 1    # Wall unexpectedly detected ahead
    TIMEOUT = 2             # Execution deadline exceeded
    STALL_DETECTED = 3      # Motor stall / current spike
    DISARMED_ABORT = 4      # E-stop or disarm interrupted primitive
    IMU_YAW_ERROR = 5       # Gyro yaw failed to converge within tolerance
    LINK_LOST = 6           # Link watchdog tripped / TCP dropped mid-primitive (motors cut, re-ARM needed)
    TRAVEL_UNVERIFIED = 7   # FWD completed its time model without a valid front echo


class CellObsHeading(IntEnum):
    """CELL_OBS nearest cardinal relative to the ARM yaw reference, increasing CCW."""
    ARM_REFERENCE = 0
    CCW_90 = 1
    CCW_180 = 2
    CCW_270 = 3


class RobotState(IntEnum):
    DISARMED = 0            # Motors safe / power off
    ARMED = 1               # Motors energized / active control
    FAULT_LINK = 2          # 350 ms communication blackout
    FAULT_SENSOR = 3        # Critical sensor invalid / failed
    FAULT_ESTOP = 4         # Emergency stop latched


class FaultFlag(IntEnum):
    LINK_TIMEOUT = 1 << 0   # 0x01: Watchdog 350ms expired without command/heartbeat
    OBSTACLE = 1 << 1       # 0x02: Forward collision barrier violated (<150 mm)
    LOW_BATTERY = 1 << 2    # 0x04: Voltage dropped below cutoff (<7.0V)
    MOTOR_STALL = 1 << 3    # 0x08: Wheel stall detected
    IMU_FAILURE = 1 << 4    # 0x10: IMU I2C communication lost or reading saturated


class ErrorCode(IntEnum):
    BAD_STATE = 1           # Command rejected due to invalid state (e.g. motion while DISARMED)
    INVALID_PARAM = 2       # Out-of-range parameter or malformed field
    UNSUPPORTED = 3         # Requested feature not in capabilities bitmask
    BUSY = 4                # Primitive or motion already in progress
    LEASE_EXPIRED = 5       # Commanded motion lease expired


class CellObsWalls(IntEnum):
    """Bit meanings of CellObsMsg.walls."""
    WALL_LEFT = 1 << 0
    WALL_FRONT = 1 << 1
    WALL_RIGHT = 1 << 2
    UNKNOWN_LEFT = 1 << 3     # too few valid sonar readings to decide
    UNKNOWN_FRONT = 1 << 4
    UNKNOWN_RIGHT = 1 << 5
