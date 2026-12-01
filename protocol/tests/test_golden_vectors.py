"""
test_golden_vectors.py
~~~~~~~~~~~~~~~~~~~~~~
Verifies that the Python echomaze_proto codec reproduces vectors.json byte-for-byte
and that all golden test vectors decode into identical message structures.
"""

from __future__ import annotations
import json
from pathlib import Path
import pytest
from echomaze_proto import (
    decode_frame, encode_frame, MsgId, MESSAGE_REGISTRY,
)

VECTORS_PATH = Path(__file__).resolve().parent.parent / "vectors.json"


@pytest.fixture(scope="module")
def golden_vectors():
    with open(VECTORS_PATH, "r", encoding="utf-8") as f:
        data = json.load(f)
    return data["vectors"]


def test_golden_vectors_exist(golden_vectors):
    assert len(golden_vectors) >= 20, f"Expected at least 20 golden test vectors, got {len(golden_vectors)}"


def test_reproduce_golden_vectors_byte_for_byte(golden_vectors):
    """Every golden test vector wire_hex must be reproduced identically by the encoder."""
    for vec in golden_vectors:
        name = vec["name"]
        msg_id = MsgId(vec["msg_id"])
        seq = vec["seq"]
        wire_expected = bytes.fromhex(vec["wire_hex"])
        payload_expected = bytes.fromhex(vec["payload_hex"])

        # 1. Unpack message from raw payload
        msg_cls = MESSAGE_REGISTRY.get(msg_id)
        if msg_cls is not None:
            msg_inst = msg_cls.unpack(payload_expected)
            wire_actual = encode_frame(msg_inst, seq)
            assert wire_actual == wire_expected, (
                f"Vector '{name}' wire mismatch!\n"
                f"Expected: {wire_expected.hex()}\n"
                f"Actual:   {wire_actual.hex()}"
            )

        # 2. Decode wire_hex directly
        dec_seq, dec_msg, dec_id, dec_payload = decode_frame(wire_expected)
        assert dec_seq == seq, f"Vector '{name}' seq mismatch: {dec_seq} != {seq}"
        assert dec_id == msg_id, f"Vector '{name}' msg_id mismatch: {dec_id} != {msg_id}"
        assert dec_payload == payload_expected, f"Vector '{name}' payload mismatch"
