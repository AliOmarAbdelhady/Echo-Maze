#ifndef ECHOMAZE_PROTO_CODEC_H
#define ECHOMAZE_PROTO_CODEC_H

#include "proto_types.h"
#include "cobs.h"
#include "crc16.h"
#include "messages.h"
#include <string.h>

namespace echomaze {
namespace proto {

constexpr size_t MAX_PAYLOAD_SIZE = 1024;
constexpr size_t HEADER_SIZE = 4; // ver(1) + msg_id(1) + seq(2)
constexpr size_t CRC_SIZE = 2;    // crc16(2)
constexpr size_t MIN_RAW_FRAME_SIZE = HEADER_SIZE + CRC_SIZE; // 6
constexpr size_t MAX_RAW_FRAME_SIZE = HEADER_SIZE + MAX_PAYLOAD_SIZE + CRC_SIZE; // 1030
constexpr size_t MAX_WIRE_FRAME_SIZE = MAX_RAW_FRAME_SIZE + (MAX_RAW_FRAME_SIZE / 254) + 2; // ~1036

struct Frame {
    uint8_t version = PROTOCOL_VERSION;
    uint8_t msg_id = 0;
    uint16_t seq = 0;
    uint16_t payload_len = 0;
    uint8_t payload[MAX_PAYLOAD_SIZE] = {0};

    bool setPayload(const uint8_t *data, size_t len) {
        if (len > MAX_PAYLOAD_SIZE) return false;
        payload_len = static_cast<uint16_t>(len);
        if (len > 0 && data) {
            memcpy(payload, data, len);
        }
        return true;
    }
};

/**
 * Encodes a Frame into wire bytes:
 * Pre-COBS: [ver(1)] [msg_id(1)] [seq(2 LE)] [payload(N)] [crc16(2 LE)]
 * Wire: COBS_encode(Pre-COBS) + 0x00
 *
 * Returns number of wire bytes written (including delimiter), or 0 on error.
 */
size_t encode_frame(const Frame &frame, uint8_t *wire_out, size_t wire_cap);

/**
 * Decodes wire bytes into a Frame.
 * Input wire_in may optionally include the trailing 0x00 delimiter.
 * Validates version == PROTOCOL_VERSION and CRC16.
 *
 * Returns true if valid frame decoded, false on corruption/checksum failure.
 */
bool decode_frame(const uint8_t *wire_in, size_t wire_len, Frame &frame_out);

/**
 * Streaming parser that accumulates incoming bytes from TCP/serial,
 * identifies 0x00 delimiters, and parses frames without dynamic memory allocation.
 */
class StreamParser {
public:
    using FrameCallback = void (*)(const Frame &frame, void *user_data);

    StreamParser(FrameCallback cb = nullptr, void *user_data = nullptr)
        : cb_(cb), user_data_(user_data), buf_len_(0), overflow_(false) {}

    void setCallback(FrameCallback cb, void *user_data = nullptr) {
        cb_ = cb;
        user_data_ = user_data;
    }

    void reset() {
        buf_len_ = 0;
        overflow_ = false;
    }

    void feed(const uint8_t *data, size_t len);
    void feed(uint8_t byte);

private:
    FrameCallback cb_;
    void *user_data_;
    size_t buf_len_;
    bool overflow_;
    uint8_t buf_[MAX_WIRE_FRAME_SIZE];
};

} // namespace proto
} // namespace echomaze

#endif // ECHOMAZE_PROTO_CODEC_H
