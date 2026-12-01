"""
cobs.py
~~~~~~~
Standard Consistent Overhead Byte Stuffing (COBS) encoding and decoding.
Transforms any binary payload into a sequence containing NO zero (0x00) bytes.
The zero byte is then reserved exclusively as the unambiguous frame delimiter.
"""

from __future__ import annotations


class CobsDecodeError(ValueError):
    """Raised when COBS decoding encounters corrupted or truncated data."""
    pass


def cobs_encode(data: bytes) -> bytes:
    """
    Encodes binary data using standard COBS algorithm.
    Guarantees the returned bytes contain NO 0x00 bytes.
    """
    dest = bytearray()
    dest.append(0)
    code_ptr = 0
    code = 1

    for byte in data:
        if byte == 0:
            dest[code_ptr] = code
            code_ptr = len(dest)
            dest.append(0)
            code = 1
        else:
            dest.append(byte)
            code += 1
            if code == 0xFF:
                dest[code_ptr] = code
                code_ptr = len(dest)
                dest.append(0)
                code = 1

    dest[code_ptr] = code
    return bytes(dest)


def cobs_decode(data: bytes) -> bytes:
    """
    Decodes standard COBS-encoded binary data.
    Raises CobsDecodeError on corrupted code pointer or truncation.
    """
    dest = bytearray()
    idx = 0
    length = len(data)

    if length == 0:
        return b""

    while idx < length:
        code = data[idx]
        if code == 0:
            raise CobsDecodeError("Zero byte encountered inside COBS payload")
        idx += 1

        for _ in range(code - 1):
            if idx >= length:
                raise CobsDecodeError("Truncated COBS frame: unexpected end of data")
            dest.append(data[idx])
            idx += 1

        if code < 0xFF and idx < length:
            dest.append(0)

    return bytes(dest)
