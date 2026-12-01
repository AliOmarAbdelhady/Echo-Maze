"""
test_crc.py
~~~~~~~~~~~
Unit tests for CRC16-CCITT-FALSE calculation and rejection of corrupted frames.
"""

from __future__ import annotations
import pytest
from echomaze_proto import (
    crc16_ccitt_false, encode_frame, decode_frame, CrcMismatchError,
    HeartbeatMsg, CmdWheelsMsg,
)


def test_standard_crc16_vector():
    """Verify against official ITU-T CCITT FALSE standard check value."""
    # Standard ITU-T check value for ASCII "123456789" is 0x29B1
    check = crc16_ccitt_false(b"123456789")
    assert check == 0x29B1, f"Expected 0x29B1, got 0x{check:04X}"


def test_crc_rejection_on_payload_bit_flip():
    """Flipping a single bit in the message body must trigger CrcMismatchError."""
    msg = CmdWheelsMsg(left=150, right=150, ttl_ms=300)
    wire = encode_frame(msg, seq=42)

    # Decode raw pre-COBS buffer
    from echomaze_proto.cobs import cobs_decode, cobs_encode
    raw_frame = bytearray(cobs_decode(wire[:-1]))

    # Flip 1 bit in payload (byte offset 5 is inside `left` parameter)
    raw_frame[5] ^= 0x01

    # Re-encode with invalid CRC
    corrupt_wire = cobs_encode(raw_frame) + b"\x00"

    with pytest.raises(CrcMismatchError):
        decode_frame(corrupt_wire)


def test_crc_rejection_on_crc_byte_corruption():
    """Directly mutating the CRC bytes in the frame must trigger CrcMismatchError."""
    msg = HeartbeatMsg(t_ms=5000)
    wire = encode_frame(msg, seq=99)

    from echomaze_proto.cobs import cobs_decode, cobs_encode
    raw_frame = bytearray(cobs_decode(wire[:-1]))

    # Mutate the last byte (part of CRC16)
    raw_frame[-1] ^= 0x55

    corrupt_wire = cobs_encode(raw_frame) + b"\x00"

    with pytest.raises(CrcMismatchError):
        decode_frame(corrupt_wire)
