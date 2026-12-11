#include "messages.h"

namespace echomaze {
namespace proto {

// HelloMsg
size_t HelloMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    dst[0] = client_version_major;
    dst[1] = client_version_minor;
    return PAYLOAD_SIZE;
}

bool HelloMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    client_version_major = src[0];
    client_version_minor = src[1];
    return true;
}

// HelloAckMsg
size_t HelloAckMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    dst[0] = fw_version_major;
    dst[1] = fw_version_minor;
    dst[2] = fw_version_patch;
    write_u32_le(dst + 3, capabilities);
    return PAYLOAD_SIZE;
}

bool HelloAckMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    fw_version_major = src[0];
    fw_version_minor = src[1];
    fw_version_patch = src[2];
    capabilities = read_u32_le(src + 3);
    return true;
}

// HeartbeatMsg
size_t HeartbeatMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    write_u32_le(dst, t_ms);
    return PAYLOAD_SIZE;
}

bool HeartbeatMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    t_ms = read_u32_le(src);
    return true;
}

// ArmMsg
size_t ArmMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    write_u32_le(dst, session_id);
    return PAYLOAD_SIZE;
}

bool ArmMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    session_id = read_u32_le(src);
    return true;
}

// DisarmMsg
size_t DisarmMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    dst[0] = reason;
    return PAYLOAD_SIZE;
}

bool DisarmMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    reason = src[0];
    return true;
}

// EstopMsg
size_t EstopMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    dst[0] = source;
    return PAYLOAD_SIZE;
}

bool EstopMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    source = src[0];
    return true;
}

// SetModeMsg
size_t SetModeMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    dst[0] = mode;
    return PAYLOAD_SIZE;
}

bool SetModeMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    mode = src[0];
    return true;
}

// CmdWheelsMsg
size_t CmdWheelsMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    write_i16_le(dst, left);
    write_i16_le(dst + 2, right);
    write_u16_le(dst + 4, ttl_ms);
    return PAYLOAD_SIZE;
}

bool CmdWheelsMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    left = read_i16_le(src);
    right = read_i16_le(src + 2);
    ttl_ms = read_u16_le(src + 4);
    return true;
}

// CmdPrimitiveMsg
size_t CmdPrimitiveMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    write_u16_le(dst, request_id);
    dst[2] = primitive_type;
    dst[3] = param;
    return PAYLOAD_SIZE;
}

bool CmdPrimitiveMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    request_id = read_u16_le(src);
    primitive_type = src[2];
    param = src[3];
    return true;
}

// PrimitiveDoneMsg
size_t PrimitiveDoneMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    write_u16_le(dst, request_id);
    dst[2] = primitive_type;
    write_i32_le(dst + 3, ticks_traveled);
    return PAYLOAD_SIZE;
}

bool PrimitiveDoneMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    request_id = read_u16_le(src);
    primitive_type = src[2];
    ticks_traveled = read_i32_le(src + 3);
    return true;
}

// PrimitiveFailedMsg
size_t PrimitiveFailedMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    write_u16_le(dst, request_id);
    dst[2] = primitive_type;
    dst[3] = reason;
    return PAYLOAD_SIZE;
}

bool PrimitiveFailedMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    request_id = read_u16_le(src);
    primitive_type = src[2];
    reason = src[3];
    return true;
}

// TelemetryMsg
size_t TelemetryMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    write_u32_le(dst, t_ms);
    write_i16_le(dst + 4, gyro_z);
    write_i16_le(dst + 6, yaw);
    write_i16_le(dst + 8, accel_x);
    write_i16_le(dst + 10, accel_y);
    write_u16_le(dst + 12, front_range_mm);
    write_u16_le(dst + 14, left_range_mm);
    write_u16_le(dst + 16, right_range_mm);
    write_i32_le(dst + 18, enc_ticks_fl);
    write_i32_le(dst + 22, enc_ticks_fr);
    write_i32_le(dst + 26, enc_ticks_rl);
    write_i32_le(dst + 30, enc_ticks_rr);
    write_u16_le(dst + 34, battery_mv);
    dst[36] = state;
    dst[37] = fault_flags;
    return PAYLOAD_SIZE;
}

bool TelemetryMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    t_ms = read_u32_le(src);
    gyro_z = read_i16_le(src + 4);
    yaw = read_i16_le(src + 6);
    accel_x = read_i16_le(src + 8);
    accel_y = read_i16_le(src + 10);
    front_range_mm = read_u16_le(src + 12);
    left_range_mm = read_u16_le(src + 14);
    right_range_mm = read_u16_le(src + 16);
    enc_ticks_fl = read_i32_le(src + 18);
    enc_ticks_fr = read_i32_le(src + 22);
    enc_ticks_rl = read_i32_le(src + 26);
    enc_ticks_rr = read_i32_le(src + 30);
    battery_mv = read_u16_le(src + 34);
    state = src[36];
    fault_flags = src[37];
    return true;
}

// CellObsMsg
size_t CellObsMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    write_i16_le(dst, cell_x);
    write_i16_le(dst + 2, cell_y);
    dst[4] = heading;
    dst[5] = walls;
    dst[6] = confidence_left;
    dst[7] = confidence_front;
    dst[8] = confidence_right;
    return PAYLOAD_SIZE;
}

bool CellObsMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    cell_x = read_i16_le(src);
    cell_y = read_i16_le(src + 2);
    heading = src[4];
    walls = src[5];
    confidence_left = src[6];
    confidence_front = src[7];
    confidence_right = src[8];
    return true;
}

// LogMsg
void LogMsg::setText(const char *str) {
    if (!str) {
        text_length = 0;
        text[0] = '\0';
        return;
    }
    size_t l = strlen(str);
    if (l >= MAX_TEXT_LEN) {
        l = MAX_TEXT_LEN - 1;
    }
    memcpy(text, str, l);
    text[l] = '\0';
    text_length = static_cast<uint16_t>(l);
}

size_t LogMsg::pack(uint8_t *dst, size_t cap) const {
    size_t needed = 3 + text_length;
    if (!dst || cap < needed) return 0;
    dst[0] = level;
    write_u16_le(dst + 1, text_length);
    if (text_length > 0) {
        memcpy(dst + 3, text, text_length);
    }
    return needed;
}

bool LogMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len < 3) return false;
    level = src[0];
    text_length = read_u16_le(src + 1);
    if (len < static_cast<size_t>(3 + text_length)) return false;
    size_t copy_len = text_length;
    if (copy_len >= MAX_TEXT_LEN) {
        copy_len = MAX_TEXT_LEN - 1;
    }
    memcpy(text, src + 3, copy_len);
    text[copy_len] = '\0';
    return true;
}

// ErrorMsg
size_t ErrorMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    dst[0] = ref_msg_id;
    write_u16_le(dst + 1, ref_seq);
    dst[3] = error_code;
    return PAYLOAD_SIZE;
}

bool ErrorMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    ref_msg_id = src[0];
    ref_seq = read_u16_le(src + 1);
    error_code = src[3];
    return true;
}

size_t SetGeometryMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    write_u16_le(dst, inner_mm);
    write_u16_le(dst + 2, pitch_mm);
    return PAYLOAD_SIZE;
}

bool SetGeometryMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    inner_mm = read_u16_le(src);
    pitch_mm = read_u16_le(src + 2);
    return true;
}

size_t CmdHornMsg::pack(uint8_t *dst, size_t cap) const {
    if (!dst || cap < PAYLOAD_SIZE) return 0;
    dst[0] = on ? 1 : 0;
    write_u16_le(dst + 1, ttl_ms);
    return PAYLOAD_SIZE;
}

bool CmdHornMsg::unpack(const uint8_t *src, size_t len) {
    if (!src || len != PAYLOAD_SIZE) return false;
    on = src[0];
    ttl_ms = read_u16_le(src + 1);
    return true;
}

} // namespace proto
} // namespace echomaze
