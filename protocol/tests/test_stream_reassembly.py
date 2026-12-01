"""
test_stream_reassembly.py
~~~~~~~~~~~~~~~~~~~~~~~~~
Stress testing and stream reassembly fuzzer for StreamParser.
Executes 10,000 randomized TCP chunk-splitting iterations to prove
lossless in-order frame reassembly across arbitrary network boundaries.
"""

from __future__ import annotations
import random
import pytest
from echomaze_proto import (
    StreamParser, encode_frame, decode_frame,
    HelloMsg, HeartbeatMsg, CmdWheelsMsg, CmdPrimitiveMsg,
    PrimitiveDoneMsg, TelemetryMsg, CellObsMsg, LogMsg, ErrorMsg,
    PrimitiveType, RobotState, MsgId, ErrorCode,
)


def test_random_chunk_split_fuzz_10k_iterations():
    """
    Fuzzing test running 10,000 iterations of random TCP chunk splits.
    Verifies that a continuous stream of serialized frames is reassembled
    losslessly with 100% data integrity and in-order sequence delivery.
    """
    message_templates = [
        HelloMsg(2, 0),
        HeartbeatMsg(100),
        CmdWheelsMsg(200, -200, 350),
        CmdPrimitiveMsg(101, PrimitiveType.FWD_CELL, 1),
        PrimitiveDoneMsg(101, PrimitiveType.FWD_CELL, 360),
        TelemetryMsg(t_ms=1050, battery_mv=7400, state=RobotState.ARMED),
        CellObsMsg(2, 5, 1, 0x07, 100, 100, 100),
        LogMsg(1, "Continuous streaming test"),
        ErrorMsg(MsgId.CMD_WHEELS, 42, ErrorCode.BAD_STATE),
    ]

    parser = StreamParser()
    rnd = random.Random(42)  # Deterministic seed for reproducible testing

    # Test batches: across 10,000 chunk feeds, generate batches of messages
    iterations = 10000
    chunk_count = 0

    while chunk_count < iterations:
        batch_size = rnd.randint(5, 20)
        batch_expected = []
        stream_bytes = bytearray()

        for i in range(batch_size):
            tmpl = message_templates[i % len(message_templates)]
            seq = rnd.randint(0, 65535)
            batch_expected.append((seq, tmpl))
            stream_bytes.extend(encode_frame(tmpl, seq))

        # Split stream_bytes into random chunk sizes (1 to 25 bytes)
        pos = 0
        stream_len = len(stream_bytes)
        recovered_frames = []

        while pos < stream_len and chunk_count < iterations:
            chunk_size = rnd.randint(1, 25)
            chunk = bytes(stream_bytes[pos:pos + chunk_size])
            pos += chunk_size
            chunk_count += 1

            for raw_cobs in parser.feed(chunk):
                dec_seq, dec_msg, dec_id, _ = decode_frame(raw_cobs)
                recovered_frames.append((dec_seq, dec_msg))

        # If we completed the stream, assert exact 1:1 match
        if pos >= stream_len:
            assert len(recovered_frames) == len(batch_expected), (
                f"Recovered {len(recovered_frames)} frames, expected {len(batch_expected)}"
            )
            for idx, (exp_seq, exp_msg) in enumerate(batch_expected):
                rec_seq, rec_msg = recovered_frames[idx]
                assert rec_seq == exp_seq, f"Frame {idx} seq mismatch: {rec_seq} != {exp_seq}"
                assert rec_msg == exp_msg, f"Frame {idx} message mismatch: {rec_msg} != {exp_msg}"

    assert chunk_count >= iterations, f"Executed {chunk_count} chunk feeds"


def test_single_byte_streaming_reassembly():
    """Extreme edge-case: feeding stream byte-by-byte (1 byte per chunk)."""
    parser = StreamParser()
    msg = TelemetryMsg(t_ms=9999, battery_mv=7200, state=RobotState.ARMED)
    wire = encode_frame(msg, seq=777)

    recovered = []
    for b in wire:
        for frame in parser.feed(bytes([b])):
            recovered.append(frame)

    assert len(recovered) == 1
    dec_seq, dec_msg, _, _ = decode_frame(recovered[0])
    assert dec_seq == 777
    assert dec_msg == msg


def test_recovery_from_leading_corrupted_junk():
    """Junk or garbage bytes preceding a valid delimiter must be discarded cleanly."""
    parser = StreamParser()
    msg = HeartbeatMsg(t_ms=42)
    wire = encode_frame(msg, seq=10)

    # Prepend garbage without 0x00, then valid frame
    garbage = b"\xFF\xFE\xFD\xAA\xBB\xCC\x00"  # Delimited garbage
    dirty_stream = garbage + wire

    recovered = []
    for frame in parser.feed(dirty_stream):
        recovered.append(frame)

    # First frame was garbage (will fail decode), second frame is valid
    assert len(recovered) == 2
    dec_seq, dec_msg, _, _ = decode_frame(recovered[1])
    assert dec_seq == 10
    assert dec_msg == msg
