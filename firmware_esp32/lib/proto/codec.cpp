#include "codec.h"

namespace echomaze {
namespace proto {

size_t encode_frame(const Frame &frame, uint8_t *wire_out, size_t wire_cap) {
    if (!wire_out) return 0;
    if (frame.payload_len > MAX_PAYLOAD_SIZE) return 0;

    size_t raw_len = HEADER_SIZE + frame.payload_len + CRC_SIZE;
    uint8_t raw[MAX_RAW_FRAME_SIZE];

    raw[0] = frame.version;
    raw[1] = frame.msg_id;
    write_u16_le(raw + 2, frame.seq);

    if (frame.payload_len > 0) {
        memcpy(raw + 4, frame.payload, frame.payload_len);
    }

    // CRC16 calculated over [ver, msg_id, seq, payload]
    uint16_t crc = crc16_ccitt_false(raw, HEADER_SIZE + frame.payload_len);
    write_u16_le(raw + HEADER_SIZE + frame.payload_len, crc);

    // COBS encode
    if (wire_cap < raw_len + 2) return 0;
    size_t encoded_len = cobs_encode(raw, raw_len, wire_out);
    if (encoded_len == 0 || encoded_len + 1 > wire_cap) return 0;

    // Append 0x00 delimiter
    wire_out[encoded_len] = DELIMITER_BYTE;
    return encoded_len + 1;
}

bool decode_frame(const uint8_t *wire_in, size_t wire_len, Frame &frame_out) {
    if (!wire_in || wire_len == 0) return false;

    // Strip trailing delimiter(s) if present
    while (wire_len > 0 && wire_in[wire_len - 1] == DELIMITER_BYTE) {
        --wire_len;
    }
    if (wire_len == 0) return false;

    uint8_t raw[MAX_RAW_FRAME_SIZE];
    size_t raw_len = cobs_decode(wire_in, wire_len, raw, sizeof(raw));
    if (raw_len < MIN_RAW_FRAME_SIZE) {
        return false;
    }

    // Check version
    if (raw[0] != PROTOCOL_VERSION) {
        return false;
    }

    // Verify CRC16
    size_t data_len = raw_len - CRC_SIZE;
    uint16_t computed_crc = crc16_ccitt_false(raw, data_len);
    uint16_t received_crc = read_u16_le(raw + data_len);
    if (computed_crc != received_crc) {
        return false;
    }

    // Unpack fields
    frame_out.version = raw[0];
    frame_out.msg_id = raw[1];
    frame_out.seq = read_u16_le(raw + 2);
    frame_out.payload_len = static_cast<uint16_t>(data_len - HEADER_SIZE);

    if (frame_out.payload_len > 0) {
        memcpy(frame_out.payload, raw + 4, frame_out.payload_len);
    }

    return true;
}

void StreamParser::feed(uint8_t byte) {
    if (byte == DELIMITER_BYTE) {
        if (buf_len_ > 0 && !overflow_) {
            Frame frame;
            if (decode_frame(buf_, buf_len_, frame)) {
                if (cb_) {
                    cb_(frame, user_data_);
                }
            }
        }
        buf_len_ = 0;
        overflow_ = false;
    } else {
        if (!overflow_) {
            if (buf_len_ < sizeof(buf_)) {
                buf_[buf_len_++] = byte;
            } else {
                // Overflow: discard corrupt/oversized frame
                overflow_ = true;
                buf_len_ = 0;
            }
        }
    }
}

void StreamParser::feed(const uint8_t *data, size_t len) {
    if (!data) return;
    for (size_t i = 0; i < len; ++i) {
        feed(data[i]);
    }
}

} // namespace proto
} // namespace echomaze
