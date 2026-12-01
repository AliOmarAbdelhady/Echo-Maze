"""
test_framing_cobs.py
~~~~~~~~~~~~~~~~~~~~
Unit tests for COBS encoding boundaries, edge-case frame rejection,
heavy-zero packing, unknown message IDs, and uint16 sequence wraparound.
"""

from __future__ import annotations
import struct
import pytest
from echomaze_proto import (
    cobs_encode, cobs_decode, CobsDecodeError, encode_frame, decode_frame,
    TruncatedFrameError, VersionMismatchError, HeartbeatMsg, TelemetryMsg,
    crc16_ccitt_false,
)


def test_truncated_frames_rejection():
    """Frames shorter than the mandatory 6-byte header + CRC must be rejected."""
    # Empty frame
    with pytest.raises(TruncatedFrameError):
        decode_frame(b"")

    # Only delimiter
    with pytest.raises(TruncatedFrameError):
        decode_frame(b"\x00")

    # 4 bytes decoded (below 6 bytes minimum)
    short_raw = b"\x02\x01\x00\x01"
    short_cobs = cobs_encode(short_raw) + b"\x00"
    with pytest.raises(TruncatedFrameError):
        decode_frame(short_cobs)


def test_version_mismatch_rejection():
    """Frames with version != 2 must be rejected with VersionMismatchError."""
    # ver=1, msg_id=3, seq=10, crc
    invalid_ver = 1
    raw_header = struct.pack("<BBH", invalid_ver, 3, 10)
    raw_payload = b"\x00\x00\x00\x00"
    crc = crc16_ccitt_false(raw_header + raw_payload)
    raw_frame = raw_header + raw_payload + struct.pack("<H", crc)
    cobs_frame = cobs_encode(raw_frame) + b"\x00"

    with pytest.raises(VersionMismatchError):
        decode_frame(cobs_frame)


def test_cobs_heavy_zero_payload_packing():
    """Payloads consisting almost entirely of zero bytes must encode without zeros and decode identically."""
    # 64 bytes of zeros (worst-case for naive protocols)
    heavy_zeros = bytes(64)
    encoded = cobs_encode(heavy_zeros)

    assert 0 not in encoded, "COBS encoded buffer must not contain 0x00 bytes"
    decoded = cobs_decode(encoded)
    assert decoded == heavy_zeros


def test_zero_inside_cobs_payload_raises():
    """Encountering an unescaped 0x00 inside the COBS payload body must raise CobsDecodeError."""
    invalid_cobs = b"\x04\x01\x02\x00\x05"
    with pytest.raises(CobsDecodeError):
        cobs_decode(invalid_cobs)


def test_unknown_msg_id_handled_gracefully():
    """
    Unrecognized message IDs must be handled gracefully without crashing:
    decoder returns None for message instance, but preserves msg_id, seq, and raw payload.
    """
    unknown_id = 0xFE
    seq = 404
    payload = b"\xDE\xAD\xBE\xEF\x00\x01"

    ver = 2
    header = struct.pack("<BBH", ver, unknown_id, seq)
    body = header + payload
    crc = crc16_ccitt_false(body)
    raw_frame = body + struct.pack("<H", crc)

    wire = cobs_encode(raw_frame) + b"\x00"

    dec_seq, dec_msg, dec_id, dec_payload = decode_frame(wire)
    assert dec_seq == seq
    assert dec_id == unknown_id
    assert dec_msg is None, "Unknown message ID must return None for message instance"
    assert dec_payload == payload


def test_seq_uint16_wraparound():
    """Sequence counter must wrap smoothly across the 65535 -> 0 boundary."""
    msg = HeartbeatMsg(t_ms=100)

    wire_max = encode_frame(msg, seq=65535)
    seq_max, _, _, _ = decode_frame(wire_max)
    assert seq_max == 65535

    wire_wrapped = encode_frame(msg, seq=0)
    seq_wrapped, _, _, _ = decode_frame(wire_wrapped)
    assert seq_wrapped == 0
