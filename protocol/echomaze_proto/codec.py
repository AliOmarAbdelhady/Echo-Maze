"""
codec.py
~~~~~~~~
Frame encoding, decoding, validation, and streaming reassembly for EchoMaze Wire Protocol v2.
Frame layout before COBS:
  [ver: uint8 (2)] [msg_id: uint8] [seq: uint16 LE] [payload: N bytes] [crc16: uint16 LE]
Framed wire output:
  cobs_encode(ver + msg_id + seq + payload + crc16) + b'\\x00'
"""

from __future__ import annotations
import struct
from typing import Generator, Optional, Tuple, Type
from .constants import PROTOCOL_VERSION, DELIMITER_BYTE, MsgId
from .crc import crc16_ccitt_false
from .cobs import cobs_encode, cobs_decode, CobsDecodeError
from .messages import BaseMessage, MESSAGE_REGISTRY


class ProtocolError(ValueError):
    """Base error for protocol framing or verification failures."""
    pass


class VersionMismatchError(ProtocolError):
    """Raised when frame version does not match PROTOCOL_VERSION."""
    pass


class CrcMismatchError(ProtocolError):
    """Raised when CRC16 verification fails."""
    pass


class TruncatedFrameError(ProtocolError):
    """Raised when frame is shorter than the minimum header + CRC length."""
    pass


HEADER_FORMAT = "<BBH"
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)  # 4 bytes: ver (1B), msg_id (1B), seq (2B)
CRC_SIZE = 2                                  # 2 bytes
MIN_FRAME_RAW_SIZE = HEADER_SIZE + CRC_SIZE    # 6 bytes minimum


def encode_frame(msg: BaseMessage, seq: int) -> bytes:
    """
    Encodes a message into a wire-ready delimiter-terminated COBS frame.
    Pre-COBS layout: [ver: u8] [msg_id: u8] [seq: u16] [payload] [crc16: u16]
    """
    ver = PROTOCOL_VERSION & 0xFF
    msg_id = int(msg.MSG_ID) & 0xFF
    seq_u16 = seq & 0xFFFF
    payload = msg.pack()

    header = struct.pack(HEADER_FORMAT, ver, msg_id, seq_u16)
    body = header + payload

    crc = crc16_ccitt_false(body)
    crc_bytes = struct.pack("<H", crc)

    raw_frame = body + crc_bytes
    return cobs_encode(raw_frame) + bytes([DELIMITER_BYTE])


def decode_frame(raw_cobs_with_or_without_delim: bytes) -> Tuple[int, Optional[BaseMessage], int, bytes]:
    """
    Decodes and validates a COBS frame.
    Returns:
        (seq: int, message: Optional[BaseMessage], msg_id: int, payload: bytes)
    If msg_id is unrecognized, message will be None (allowing unknown message handling).
    Raises:
        CobsDecodeError: if COBS format is invalid.
        TruncatedFrameError: if frame is under 6 bytes.
        VersionMismatchError: if ver != PROTOCOL_VERSION.
        CrcMismatchError: if CRC16 check fails.
    """
    # Strip optional trailing 0x00 delimiter
    data = raw_cobs_with_or_without_delim
    if data.endswith(b"\x00"):
        data = data[:-1]

    if len(data) == 0:
        raise TruncatedFrameError("Empty frame data")

    decoded = cobs_decode(data)
    if len(decoded) < MIN_FRAME_RAW_SIZE:
        raise TruncatedFrameError(f"Decoded frame length {len(decoded)} < minimum {MIN_FRAME_RAW_SIZE}")

    # Extract CRC
    payload_and_header = decoded[:-CRC_SIZE]
    received_crc = struct.unpack("<H", decoded[-CRC_SIZE:])[0]
    expected_crc = crc16_ccitt_false(payload_and_header)

    if received_crc != expected_crc:
        raise CrcMismatchError(
            f"CRC16 mismatch: received 0x{received_crc:04X}, computed 0x{expected_crc:04X}"
        )

    # Unpack header
    ver, msg_id_raw, seq = struct.unpack_from(HEADER_FORMAT, payload_and_header, 0)
    if ver != PROTOCOL_VERSION:
        raise VersionMismatchError(f"Protocol version mismatch: expected {PROTOCOL_VERSION}, got {ver}")

    payload = payload_and_header[HEADER_SIZE:]

    # Resolve message type from registry
    try:
        msg_id_enum = MsgId(msg_id_raw)
        msg_cls: Optional[Type[BaseMessage]] = MESSAGE_REGISTRY.get(msg_id_enum)
    except ValueError:
        msg_cls = None

    if msg_cls is not None:
        message_instance = msg_cls.unpack(payload)
    else:
        message_instance = None

    return seq, message_instance, msg_id_raw, payload


class StreamParser:
    """
    Buffers incoming TCP byte streams and yields complete, valid COBS frames
    demarcated by 0x00 byte boundaries.
    Resilient to arbitrary chunk boundaries, packet fragmentation, and concatenated packets.
    """

    def __init__(self, max_buffer_size: int = 65536):
        self._buffer = bytearray()
        self.max_buffer_size = max_buffer_size

    def feed(self, chunk: bytes) -> Generator[bytes, None, None]:
        """
        Feeds a chunk of incoming TCP bytes into the parser buffer.
        Yields raw COBS frame bytes (without the 0x00 delimiter).
        """
        self._buffer.extend(chunk)

        if len(self._buffer) > self.max_buffer_size:
            # Prevent memory overflow: drop leading junk until next 0x00
            zero_idx = self._buffer.find(b"\x00")
            if zero_idx != -1:
                self._buffer = self._buffer[zero_idx + 1:]
            else:
                self._buffer.clear()
            return

        while True:
            try:
                zero_idx = self._buffer.index(0x00)
            except ValueError:
                break

            frame = bytes(self._buffer[:zero_idx])
            del self._buffer[:zero_idx + 1]

            if len(frame) > 0:
                yield frame

    def clear(self):
        """Clears the internal parse buffer."""
        self._buffer.clear()
