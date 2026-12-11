#ifndef ECHOMAZE_PROTO_MESSAGES_H
#define ECHOMAZE_PROTO_MESSAGES_H

#include "proto_types.h"
#include <string.h>

namespace echomaze {
namespace proto {

// ----------------------------------------------------------------------------
// Little-endian serialization helpers
// ----------------------------------------------------------------------------
inline void write_u16_le(uint8_t *dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFF);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

inline void write_i16_le(uint8_t *dst, int16_t v) {
    write_u16_le(dst, static_cast<uint16_t>(v));
}

inline void write_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFF);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

inline void write_i32_le(uint8_t *dst, int32_t v) {
    write_u32_le(dst, static_cast<uint32_t>(v));
}

inline uint16_t read_u16_le(const uint8_t *src) {
    return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
}

inline int16_t read_i16_le(const uint8_t *src) {
    return static_cast<int16_t>(read_u16_le(src));
}

inline uint32_t read_u32_le(const uint8_t *src) {
    return static_cast<uint32_t>(src[0]) |
           (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) |
           (static_cast<uint32_t>(src[3]) << 24);
}

inline int32_t read_i32_le(const uint8_t *src) {
    return static_cast<int32_t>(read_u32_le(src));
}

// ----------------------------------------------------------------------------
// Message Structs
// ----------------------------------------------------------------------------

struct HelloMsg {
    static constexpr MsgId ID = MsgId::HELLO;
    static constexpr size_t PAYLOAD_SIZE = 2;

    uint8_t client_version_major = 2;
    uint8_t client_version_minor = PROTOCOL_MINOR_VERSION;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct HelloAckMsg {
    static constexpr MsgId ID = MsgId::HELLO_ACK;
    static constexpr size_t PAYLOAD_SIZE = 7;

    uint8_t fw_version_major = 2;
    uint8_t fw_version_minor = PROTOCOL_MINOR_VERSION;
    uint8_t fw_version_patch = 0;
    uint32_t capabilities = 0x007F; // All capabilities

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct HeartbeatMsg {
    static constexpr MsgId ID = MsgId::HEARTBEAT;
    static constexpr size_t PAYLOAD_SIZE = 4;

    uint32_t t_ms = 0;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct ArmMsg {
    static constexpr MsgId ID = MsgId::ARM;
    static constexpr size_t PAYLOAD_SIZE = 4;

    uint32_t session_id = 1;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct DisarmMsg {
    static constexpr MsgId ID = MsgId::DISARM;
    static constexpr size_t PAYLOAD_SIZE = 1;

    uint8_t reason = 0;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct EstopMsg {
    static constexpr MsgId ID = MsgId::ESTOP;
    static constexpr size_t PAYLOAD_SIZE = 1;

    uint8_t source = 0;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct SetModeMsg {
    static constexpr MsgId ID = MsgId::SET_MODE;
    static constexpr size_t PAYLOAD_SIZE = 1;

    uint8_t mode = 0; // DriveMode::MANUAL_PWM

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct CmdWheelsMsg {
    static constexpr MsgId ID = MsgId::CMD_WHEELS;
    static constexpr size_t PAYLOAD_SIZE = 6;

    int16_t left = 0;
    int16_t right = 0;
    uint16_t ttl_ms = 350;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct CmdPrimitiveMsg {
    static constexpr MsgId ID = MsgId::CMD_PRIMITIVE;
    static constexpr size_t PAYLOAD_SIZE = 4;

    uint16_t request_id = 1;
    uint8_t primitive_type = static_cast<uint8_t>(PrimitiveType::FWD_CELL);
    uint8_t param = 1;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct PrimitiveDoneMsg {
    static constexpr MsgId ID = MsgId::PRIMITIVE_DONE;
    static constexpr size_t PAYLOAD_SIZE = 7;

    uint16_t request_id = 1;
    uint8_t primitive_type = static_cast<uint8_t>(PrimitiveType::FWD_CELL);
    int32_t ticks_traveled = 0;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct PrimitiveFailedMsg {
    static constexpr MsgId ID = MsgId::PRIMITIVE_FAILED;
    static constexpr size_t PAYLOAD_SIZE = 4;

    uint16_t request_id = 1;
    uint8_t primitive_type = static_cast<uint8_t>(PrimitiveType::FWD_CELL);
    uint8_t reason = static_cast<uint8_t>(PrimitiveFailReason::OBSTACLE_BLOCKED);

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct TelemetryMsg {
    static constexpr MsgId ID = MsgId::TELEMETRY;
    static constexpr size_t PAYLOAD_SIZE = 38;

    uint32_t t_ms = 0;
    int16_t gyro_z = 0;
    int16_t yaw = 0;
    int16_t accel_x = 0;
    int16_t accel_y = 0;
    uint16_t front_range_mm = 400; // 0xFFFF = invalid
    uint16_t left_range_mm = 400;  // 0xFFFF = invalid (v2.1 HC-SR04 left)
    uint16_t right_range_mm = 400; // 0xFFFF = invalid (v2.1 HC-SR04 right)
    int32_t enc_ticks_fl = 0;
    int32_t enc_ticks_fr = 0;
    int32_t enc_ticks_rl = 0;
    int32_t enc_ticks_rr = 0;
    uint16_t battery_mv = 7400;
    uint8_t state = 0; // RobotState::DISARMED
    uint8_t fault_flags = 0;

    // Backward compatibility aliases
    uint16_t left_ir() const { return left_range_mm; }
    uint16_t right_ir() const { return right_range_mm; }

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct CellObsMsg {
    static constexpr MsgId ID = MsgId::CELL_OBS;
    static constexpr size_t PAYLOAD_SIZE = 9;

    int16_t cell_x = 0;
    int16_t cell_y = 0;
    uint8_t heading = 0; // ARM-relative nearest cardinal index (0..3), increasing CCW
    uint8_t walls = 0;
    uint8_t confidence_left = 100;
    uint8_t confidence_front = 100;
    uint8_t confidence_right = 100;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct LogMsg {
    static constexpr MsgId ID = MsgId::LOG;
    static constexpr size_t MAX_TEXT_LEN = 256;

    uint8_t level = static_cast<uint8_t>(LogLevel::INFO_LVL);
    uint16_t text_length = 0;
    char text[MAX_TEXT_LEN] = {0};

    void setText(const char *str);
    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

struct ErrorMsg {
    static constexpr MsgId ID = MsgId::ERROR;
    static constexpr size_t PAYLOAD_SIZE = 4;

    uint8_t ref_msg_id = 0;
    uint16_t ref_seq = 0;
    uint8_t error_code = static_cast<uint8_t>(ErrorCode::BAD_STATE);

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

/** v2.3: maze cell geometry chosen by the owner (core/cell_geometry.h validates the limits). */
struct SetGeometryMsg {
    static constexpr MsgId ID = MsgId::SET_GEOMETRY;
    static constexpr size_t PAYLOAD_SIZE = 4;

    uint16_t inner_mm = 350;
    uint16_t pitch_mm = 365;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

/**
 * v2.4: horn (buzzer) on/off with a lease. on=1 sounds until ttl_ms passes or on=0 arrives; the client
 * re-sends on=1 while the button is held, so a lost release still ends the sound (core/horn.h).
 */
struct CmdHornMsg {
    static constexpr MsgId ID = MsgId::CMD_HORN;
    static constexpr size_t PAYLOAD_SIZE = 3;

    uint8_t on = 0;
    uint16_t ttl_ms = 400;

    size_t pack(uint8_t *dst, size_t cap) const;
    bool unpack(const uint8_t *src, size_t len);
};

} // namespace proto
} // namespace echomaze

#endif // ECHOMAZE_PROTO_MESSAGES_H
