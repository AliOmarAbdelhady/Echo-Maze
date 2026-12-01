#ifndef ECHOMAZE_PROTO_CRC16_H
#define ECHOMAZE_PROTO_CRC16_H

#include <stdint.h>
#include <stddef.h>

namespace echomaze {
namespace proto {

/**
 * Compute CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF, refin false, refout false, xorout 0x0000).
 * Verification vector: ASCII "123456789" produces 0x29B1.
 */
uint16_t crc16_ccitt_false(const uint8_t *data, size_t len, uint16_t init = 0xFFFF);

} // namespace proto
} // namespace echomaze

#endif // ECHOMAZE_PROTO_CRC16_H
