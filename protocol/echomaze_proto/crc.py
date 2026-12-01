"""
crc.py
~~~~~~
CRC16-CCITT-FALSE implementation for EchoMaze Wire Protocol v2.
Polynomial: 0x1021 (x^16 + x^12 + x^5 + 1)
Initial Value: 0xFFFF
Reflect In: False
Reflect Out: False
Xor Out: 0x0000
Check value for ASCII b"123456789": 0x29B1
"""

from __future__ import annotations

# Precomputed 256-entry lookup table for CRC16-CCITT-FALSE
_TABLE = []
for byte in range(256):
    curr = byte << 8
    for _ in range(8):
        if curr & 0x8000:
            curr = ((curr << 1) ^ 0x1021) & 0xFFFF
        else:
            curr = (curr << 1) & 0xFFFF
    _TABLE.append(curr)


def crc16_ccitt_false(data: bytes) -> int:
    """Computes CRC16-CCITT-FALSE over input bytes."""
    crc = 0xFFFF
    for b in data:
        crc = (((crc << 8) & 0xFF00) ^ _TABLE[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
    return crc
