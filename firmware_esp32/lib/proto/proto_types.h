#ifndef ECHOMAZE_PROTO_TYPES_H
#define ECHOMAZE_PROTO_TYPES_H

#include <stdint.h>
#include <stddef.h>

namespace echomaze {
namespace proto {

constexpr uint8_t PROTOCOL_VERSION = 2;
constexpr uint8_t PROTOCOL_MINOR_VERSION = 4;   // v2.3: SET_GEOMETRY (0x10) + GEOMETRY; v2.4: CMD_HORN (0x11) + HORN
constexpr uint8_t DELIMITER_BYTE = 0x00;
constexpr uint16_t DEFAULT_TCP_PORT = 5000;
constexpr uint32_t WATCHDOG_TIMEOUT_MS = 350;

enum class MsgId : uint8_t {
    HELLO = 0x01,
    HELLO_ACK = 0x02,
    HEARTBEAT = 0x03,
    ARM = 0x04,
    DISARM = 0x05,
    ESTOP = 0x06,
    SET_MODE = 0x07,
    CMD_WHEELS = 0x08,
    CMD_PRIMITIVE = 0x09,
    PRIMITIVE_DONE = 0x0A,
    PRIMITIVE_FAILED = 0x0B,
    TELEMETRY = 0x0C,
    CELL_OBS = 0x0D,
    LOG = 0x0E,
    ERROR = 0x0F,
    SET_GEOMETRY = 0x10,  // v2.3: owner maze cell geometry (inner + pitch, mm)
    CMD_HORN = 0x11       // v2.4: hold-to-sound horn (buzzer) with a lease TTL
};

enum class Capability : uint32_t {
    ENCODERS    = 1u << 0, // 0x0001
    FRONT_SONAR = 1u << 1, // 0x0002
    SIDE_SONAR  = 1u << 2, // 0x0004: Left and Right HC-SR04 sonar (v2.1)
    SIDE_IR     = 1u << 2, // 0x0004: Backward compatibility alias
    IMU         = 1u << 3, // 0x0008
    BATTERY_MON = 1u << 4, // 0x0010
    PRIMITIVES  = 1u << 5, // 0x0020
    SPEED_PID   = 1u << 6, // 0x0040
    GEOMETRY    = 1u << 7, // 0x0080: accepts SET_GEOMETRY (v2.3)
    HORN        = 1u << 8  // 0x0100: horn buzzer fitted, accepts CMD_HORN (v2.4)
};

enum class DriveMode : uint8_t {
    MANUAL_PWM = 0,
    SPEED_CLOSED_LOOP = 1,
    PRIMITIVE = 2
};

enum class PrimitiveType : uint8_t {
    FWD_CELL = 1,
    TURN_L90 = 2,
    TURN_R90 = 3,
    TURN_180 = 4,
    STOP = 5,
    // Added 2026-11-20 (batch-7 RCA A2, design question Q4): brain-requested fore-aft re-centre against the front wall.
    // Standing still, no heading change: measure the front echo, fold it onto the cell lattice and creep to the canonical
    // position in <= 80 mm closed-loop steps (cap 190 mm). Backward compatible: older firmware answers FAILED.
    RECENTRE = 6
};

enum class PrimitiveFailReason : uint8_t {
    OBSTACLE_BLOCKED = 1,
    TIMEOUT = 2,
    STALL_DETECTED = 3,
    DISARMED_ABORT = 4,
    IMU_YAW_ERROR = 5,
    LINK_LOST = 6,
    // Added 2026-11-19 (design requirement A, S-MIX run2: six blind DONEs advanced the
    // belief while the robot never moved): a FWD_CELL that produced NO valid front echo the
    // whole move must not complete as plain DONE - the travel is UNVERIFIED. Backward
    // compatible: a new value of the existing uint8 reason on PRIMITIVE_FAILED; the bridge
    // forwards the byte opaquely and pre-2026-11-19 brains only print "reason=7".
    TRAVEL_UNVERIFIED = 7
};

enum class RobotState : uint8_t {
    DISARMED = 0,
    ARMED = 1,
    FAULT_LINK = 2,
    FAULT_SENSOR = 3,
    FAULT_ESTOP = 4
};

enum class FaultFlag : uint8_t {
    LINK_TIMEOUT = 1u << 0, // 0x01
    OBSTACLE     = 1u << 1, // 0x02
    LOW_BATTERY  = 1u << 2, // 0x04
    MOTOR_STALL  = 1u << 3, // 0x08
    IMU_FAILURE  = 1u << 4  // 0x10
};

enum class ErrorCode : uint8_t {
    BAD_STATE = 1,
    INVALID_PARAM = 2,
    UNSUPPORTED = 3,
    BUSY = 4,
    LEASE_EXPIRED = 5
};

enum class LogLevel : uint8_t {
    DEBUG_LVL = 0,
    INFO_LVL = 1,
    WARN_LVL = 2,
    ERROR_LVL = 3
};

} // namespace proto
} // namespace echomaze

#endif // ECHOMAZE_PROTO_TYPES_H
