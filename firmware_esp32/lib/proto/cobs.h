#ifndef ECHOMAZE_PROTO_COBS_H
#define ECHOMAZE_PROTO_COBS_H

#include <stdint.h>
#include <stddef.h>

namespace echomaze {
namespace proto {

/**
 * Encodes data into Consistent Overhead Byte Stuffing (COBS).
 * Output buffer must be at least (len + len / 254 + 2) bytes.
 * Returns the number of encoded bytes written to dst.
 */
size_t cobs_encode(const uint8_t *src, size_t len, uint8_t *dst);

/**
 * Decodes COBS-encoded data (excluding the zero delimiter).
 * Returns the number of decoded bytes written to dst, or 0 on decode failure.
 */
size_t cobs_decode(const uint8_t *src, size_t len, uint8_t *dst, size_t dst_cap);

} // namespace proto
} // namespace echomaze

#endif // ECHOMAZE_PROTO_COBS_H
