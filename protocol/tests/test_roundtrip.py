"""
test_roundtrip.py
~~~~~~~~~~~~~~~~~
Unit tests verifying round-trip serialization, encoding, decoding, and deserialization
for all 15 message types in EchoMaze Wire Protocol v2.2.
"""

from __future__ import annotations
import pytest
from echomaze_proto import (
    PROTOCOL_MINOR_VERSION, PROTOCOL_VERSION_STR,
    MsgId, Capability, DriveMode, PrimitiveType, PrimitiveFailReason,
    RobotState, FaultFlag, ErrorCode, encode_frame, decode_frame,
    CellObsHeading,
    HelloMsg, HelloAckMsg, HeartbeatMsg, ArmMsg, DisarmMsg, EstopMsg,
    SetModeMsg, CmdWheelsMsg, CmdPrimitiveMsg, PrimitiveDoneMsg,
    PrimitiveFailedMsg, TelemetryMsg, CellObsMsg, LogMsg, ErrorMsg,
)


@pytest.mark.parametrize("msg,seq", [
    (HelloMsg(client_version_major=2, client_version_minor=2), 1),
    (HelloAckMsg(fw_version_major=2, fw_version_minor=2, fw_version_patch=4, capabilities=0x7F), 2),
    (HeartbeatMsg(t_ms=1234567), 3),
    (ArmMsg(session_id=0xCAFE1234), 4),
    (DisarmMsg(reason=1), 5),
    (EstopMsg(source=2), 6),
    (SetModeMsg(mode=DriveMode.PRIMITIVE), 7),
    (CmdWheelsMsg(left=-180, right=180, ttl_ms=300), 8),
    (CmdPrimitiveMsg(request_id=42, primitive_type=PrimitiveType.FWD_CELL, param=3), 9),
    (CmdPrimitiveMsg(request_id=43, primitive_type=PrimitiveType.TURN_L90, param=0), 10),
    (PrimitiveDoneMsg(request_id=42, primitive_type=PrimitiveType.FWD_CELL, ticks_traveled=1080), 11),
    (PrimitiveFailedMsg(request_id=44, primitive_type=PrimitiveType.TURN_R90, reason=PrimitiveFailReason.IMU_YAW_ERROR), 12),
    (TelemetryMsg(
        t_ms=8890, gyro_z=450, yaw=-1250, accel_x=-15, accel_y=980,
        front_range_mm=320, left_range_mm=1450, right_range_mm=1420,
        enc_ticks_fl=0, enc_ticks_fr=0, enc_ticks_rl=2880, enc_ticks_rr=2875,
        battery_mv=7350, state=RobotState.ARMED, fault_flags=FaultFlag.OBSTACLE
    ), 13),
    (CellObsMsg(
        cell_x=-4, cell_y=7, heading=2, walls=0x03,
        confidence_left=90, confidence_front=95, confidence_right=0
    ), 14),
    (LogMsg(level=2, text="Battery low warning (6.6V)"), 15),
    (ErrorMsg(ref_msg_id=MsgId.CMD_PRIMITIVE, ref_seq=9, error_code=ErrorCode.BUSY), 16),
])
def test_message_roundtrip(msg, seq):
    """Every registered message must round-trip through pack -> encode -> decode -> unpack identically."""
    # 1. Encode into wire frame (COBS + 0x00 delimiter)
    wire = encode_frame(msg, seq)
    assert wire.endswith(b"\x00")
    assert 0 not in wire[:-1], "COBS encoded payload must contain zero 0x00 bytes before delimiter"

    # 2. Decode wire frame
    dec_seq, dec_msg, dec_id, dec_payload = decode_frame(wire)

    # 3. Assert fidelity
    assert dec_seq == seq
    assert dec_id == msg.MSG_ID
    assert dec_payload == msg.pack()
    assert dec_msg == msg


@pytest.mark.parametrize("heading", list(CellObsHeading))
def test_cell_obs_heading_values_roundtrip_as_arm_relative_indices(heading):
    msg = CellObsMsg(heading=int(heading))
    assert CellObsMsg.unpack(msg.pack()).heading == int(heading)


def test_protocol_minor_identifies_cell_obs_heading_semantics():
    # ARM-relative CELL_OBS heading arrived in v2.2; v2.3 (SET_GEOMETRY) and v2.4 (CMD_HORN) keep it.
    assert PROTOCOL_MINOR_VERSION == 4
    assert PROTOCOL_VERSION_STR == "2.4"


def test_set_geometry_roundtrip_and_length_check():
    from echomaze_proto import SetGeometryMsg
    msg = SetGeometryMsg(inner_mm=420, pitch_mm=438)
    assert SetGeometryMsg.unpack(msg.pack()) == msg
    with pytest.raises(ValueError):
        SetGeometryMsg.unpack(b"\x01\x02\x03")


def test_cmd_horn_roundtrip_length_check_and_on_is_a_flag():
    from echomaze_proto import CmdHornMsg, Capability, MsgId
    assert int(MsgId.CMD_HORN) == 0x11 and int(Capability.HORN) == 0x0100
    msg = CmdHornMsg(on=1, ttl_ms=400)
    assert msg.pack() == bytes([0x01, 0x90, 0x01])
    assert CmdHornMsg.unpack(msg.pack()) == msg
    assert CmdHornMsg(on=7, ttl_ms=0).pack()[0] == 1
    with pytest.raises(ValueError):
        CmdHornMsg.unpack(b"\x01\x02")
