#include "cobs.h"

namespace echomaze {
namespace proto {

size_t cobs_encode(const uint8_t *src, size_t len, uint8_t *dst) {
    if (!src || !dst) return 0;
    
    size_t read_idx = 0;
    size_t write_idx = 1;
    size_t code_idx = 0;
    uint8_t code = 1;

    while (read_idx < len) {
        uint8_t byte = src[read_idx++];
        if (byte == 0) {
            dst[code_idx] = code;
            code_idx = write_idx++;
            code = 1;
        } else {
            dst[write_idx++] = byte;
            code++;
            if (code == 0xFF) {
                dst[code_idx] = code;
                code_idx = write_idx++;
                code = 1;
            }
        }
    }
    dst[code_idx] = code;
    return write_idx;
}

size_t cobs_decode(const uint8_t *src, size_t len, uint8_t *dst, size_t dst_cap) {
    if (!src || !dst || len == 0) return 0;

    size_t read_idx = 0;
    size_t write_idx = 0;

    while (read_idx < len) {
        uint8_t code = src[read_idx++];
        if (code == 0) {
            return 0; // Invalid: unexpected zero byte inside COBS payload
        }

        for (uint8_t i = 1; i < code; ++i) {
            if (read_idx >= len || write_idx >= dst_cap) {
                return 0; // Truncation error or output buffer overflow
            }
            dst[write_idx++] = src[read_idx++];
        }

        if (code < 0xFF && read_idx < len) {
            if (write_idx >= dst_cap) {
                return 0;
            }
            dst[write_idx++] = 0;
        }
    }

    return write_idx;
}

} // namespace proto
} // namespace echomaze
