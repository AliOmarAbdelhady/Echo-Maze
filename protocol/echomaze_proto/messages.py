"""
messages.py
~~~~~~~~~~~
Dataclasses and binary serialization/deserialization for all EchoMaze v2.2 protocol messages.
All multibyte integer fields are packed in Little-Endian byte order.
"""

from __future__ import annotations
import struct
from dataclasses import dataclass
from typing import ClassVar, Type
from .constants import (
    MsgId, Capability, DriveMode, PrimitiveType, PrimitiveFailReason,
    RobotState, FaultFlag, ErrorCode, PROTOCOL_MINOR_VERSION,
)


class BaseMessage:
    MSG_ID: ClassVar[MsgId]

    def pack(self) -> bytes:
        raise NotImplementedError

    @classmethod
    def unpack(cls: Type[BaseMessage], data: bytes) -> BaseMessage:
        raise NotImplementedError


@dataclass
class HelloMsg(BaseMessage):
    MSG_ID = MsgId.HELLO
    client_version_major: int = 2
    client_version_minor: int = PROTOCOL_MINOR_VERSION

    FORMAT = "<BB"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.client_version_major, self.client_version_minor)

    @classmethod
    def unpack(cls, data: bytes) -> HelloMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"HelloMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        major, minor = struct.unpack(cls.FORMAT, data)
        return cls(client_version_major=major, client_version_minor=minor)


@dataclass
class HelloAckMsg(BaseMessage):
    MSG_ID = MsgId.HELLO_ACK
    fw_version_major: int = 2
    fw_version_minor: int = PROTOCOL_MINOR_VERSION
    fw_version_patch: int = 0
    capabilities: int = (
        Capability.ENCODERS | Capability.FRONT_SONAR | Capability.SIDE_SONAR |
        Capability.IMU | Capability.BATTERY_MON | Capability.PRIMITIVES | Capability.SPEED_PID
    )

    FORMAT = "<BBBI"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(
            self.FORMAT,
            self.fw_version_major,
            self.fw_version_minor,
            self.fw_version_patch,
            self.capabilities,
        )

    @classmethod
    def unpack(cls, data: bytes) -> HelloAckMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"HelloAckMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        major, minor, patch, caps = struct.unpack(cls.FORMAT, data)
        return cls(
            fw_version_major=major,
            fw_version_minor=minor,
            fw_version_patch=patch,
            capabilities=caps,
        )


@dataclass
class HeartbeatMsg(BaseMessage):
    MSG_ID = MsgId.HEARTBEAT
    t_ms: int = 0

    FORMAT = "<I"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.t_ms & 0xFFFFFFFF)

    @classmethod
    def unpack(cls, data: bytes) -> HeartbeatMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"HeartbeatMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        (t_ms,) = struct.unpack(cls.FORMAT, data)
        return cls(t_ms=t_ms)


@dataclass
class ArmMsg(BaseMessage):
    MSG_ID = MsgId.ARM
    session_id: int = 1

    FORMAT = "<I"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.session_id & 0xFFFFFFFF)

    @classmethod
    def unpack(cls, data: bytes) -> ArmMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"ArmMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        (session_id,) = struct.unpack(cls.FORMAT, data)
        return cls(session_id=session_id)


@dataclass
class DisarmMsg(BaseMessage):
    MSG_ID = MsgId.DISARM
    reason: int = 0

    FORMAT = "<B"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.reason & 0xFF)

    @classmethod
    def unpack(cls, data: bytes) -> DisarmMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"DisarmMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        (reason,) = struct.unpack(cls.FORMAT, data)
        return cls(reason=reason)


@dataclass
class EstopMsg(BaseMessage):
    MSG_ID = MsgId.ESTOP
    source: int = 0

    FORMAT = "<B"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.source & 0xFF)

    @classmethod
    def unpack(cls, data: bytes) -> EstopMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"EstopMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        (source,) = struct.unpack(cls.FORMAT, data)
        return cls(source=source)


@dataclass
class SetModeMsg(BaseMessage):
    MSG_ID = MsgId.SET_MODE
    mode: int = DriveMode.MANUAL_PWM

    FORMAT = "<B"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.mode & 0xFF)

    @classmethod
    def unpack(cls, data: bytes) -> SetModeMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"SetModeMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        (mode,) = struct.unpack(cls.FORMAT, data)
        return cls(mode=mode)


@dataclass
class CmdWheelsMsg(BaseMessage):
    MSG_ID = MsgId.CMD_WHEELS
    left: int = 0       # signed PWM (-255..255) or velocity
    right: int = 0      # signed PWM (-255..255) or velocity
    ttl_ms: int = 350   # lease timeout before watchdog cutoff

    FORMAT = "<hhH"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.left, self.right, self.ttl_ms & 0xFFFF)

    @classmethod
    def unpack(cls, data: bytes) -> CmdWheelsMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"CmdWheelsMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        left, right, ttl_ms = struct.unpack(cls.FORMAT, data)
        return cls(left=left, right=right, ttl_ms=ttl_ms)


@dataclass
class CmdPrimitiveMsg(BaseMessage):
    MSG_ID = MsgId.CMD_PRIMITIVE
    request_id: int = 1
    primitive_type: int = PrimitiveType.FWD_CELL
    param: int = 1

    FORMAT = "<HBB"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.request_id & 0xFFFF, self.primitive_type & 0xFF, self.param & 0xFF)

    @classmethod
    def unpack(cls, data: bytes) -> CmdPrimitiveMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"CmdPrimitiveMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        req_id, p_type, param = struct.unpack(cls.FORMAT, data)
        return cls(request_id=req_id, primitive_type=p_type, param=param)


@dataclass
class PrimitiveDoneMsg(BaseMessage):
    MSG_ID = MsgId.PRIMITIVE_DONE
    request_id: int = 1
    primitive_type: int = PrimitiveType.FWD_CELL
    ticks_traveled: int = 0

    FORMAT = "<HBi"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.request_id & 0xFFFF, self.primitive_type & 0xFF, self.ticks_traveled)

    @classmethod
    def unpack(cls, data: bytes) -> PrimitiveDoneMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"PrimitiveDoneMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        req_id, p_type, ticks = struct.unpack(cls.FORMAT, data)
        return cls(request_id=req_id, primitive_type=p_type, ticks_traveled=ticks)


@dataclass
class PrimitiveFailedMsg(BaseMessage):
    MSG_ID = MsgId.PRIMITIVE_FAILED
    request_id: int = 1
    primitive_type: int = PrimitiveType.FWD_CELL
    reason: int = PrimitiveFailReason.OBSTACLE_BLOCKED

    FORMAT = "<HBB"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.request_id & 0xFFFF, self.primitive_type & 0xFF, self.reason & 0xFF)

    @classmethod
    def unpack(cls, data: bytes) -> PrimitiveFailedMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"PrimitiveFailedMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        req_id, p_type, reason = struct.unpack(cls.FORMAT, data)
        return cls(request_id=req_id, primitive_type=p_type, reason=reason)


@dataclass
class TelemetryMsg(BaseMessage):
    MSG_ID = MsgId.TELEMETRY
    t_ms: int = 0
    gyro_z: int = 0             # scaled centidegrees/sec (-32768..32767)
    yaw: int = 0                # scaled centidegrees (-18000..18000)
    accel_x: int = 0            # scaled milli-g
    accel_y: int = 0            # scaled milli-g
    front_range_mm: int = 400   # 0xFFFF = invalid / out of range
    left_range_mm: int = 400    # HC-SR04 left ultrasonic range in mm (0xFFFF = invalid)
    right_range_mm: int = 400   # HC-SR04 right ultrasonic range in mm (0xFFFF = invalid)
    enc_ticks_fl: int = 0       # front-left encoder (0 if absent)
    enc_ticks_fr: int = 0       # front-right encoder (0 if absent)
    enc_ticks_rl: int = 0       # rear-left encoder
    enc_ticks_rr: int = 0       # rear-right encoder
    battery_mv: int = 7400      # millivolts
    state: int = RobotState.DISARMED
    fault_flags: int = 0

    FORMAT = "<IhhhhHHHiiiiHBB"
    SIZE = struct.calcsize(FORMAT)  # 38 bytes

    def __init__(
        self,
        t_ms: int = 0,
        gyro_z: int = 0,
        yaw: int = 0,
        accel_x: int = 0,
        accel_y: int = 0,
        front_range_mm: int = 400,
        left_range_mm: int = 400,
        right_range_mm: int = 400,
        enc_ticks_fl: int = 0,
        enc_ticks_fr: int = 0,
        enc_ticks_rl: int = 0,
        enc_ticks_rr: int = 0,
        battery_mv: int = 7400,
        state: int = RobotState.DISARMED,
        fault_flags: int = 0,
        left_ir: int | None = None,
        right_ir: int | None = None,
    ):
        self.t_ms = t_ms
        self.gyro_z = gyro_z
        self.yaw = yaw
        self.accel_x = accel_x
        self.accel_y = accel_y
        self.front_range_mm = front_range_mm
        self.left_range_mm = left_ir if left_ir is not None else left_range_mm
        self.right_range_mm = right_ir if right_ir is not None else right_range_mm
        self.enc_ticks_fl = enc_ticks_fl
        self.enc_ticks_fr = enc_ticks_fr
        self.enc_ticks_rl = enc_ticks_rl
        self.enc_ticks_rr = enc_ticks_rr
        self.battery_mv = battery_mv
        self.state = state
        self.fault_flags = fault_flags

    # Backward compatibility properties
    @property
    def left_ir(self) -> int:
        return self.left_range_mm

    @left_ir.setter
    def left_ir(self, val: int) -> None:
        self.left_range_mm = val

    @property
    def right_ir(self) -> int:
        return self.right_range_mm

    @right_ir.setter
    def right_ir(self, val: int) -> None:
        self.right_range_mm = val

    def pack(self) -> bytes:
        return struct.pack(
            self.FORMAT,
            self.t_ms & 0xFFFFFFFF,
            self.gyro_z,
            self.yaw,
            self.accel_x,
            self.accel_y,
            self.front_range_mm & 0xFFFF,
            self.left_range_mm & 0xFFFF,
            self.right_range_mm & 0xFFFF,
            self.enc_ticks_fl,
            self.enc_ticks_fr,
            self.enc_ticks_rl,
            self.enc_ticks_rr,
            self.battery_mv & 0xFFFF,
            self.state & 0xFF,
            self.fault_flags & 0xFF,
        )

    @classmethod
    def unpack(cls, data: bytes) -> TelemetryMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"TelemetryMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        unpacked = struct.unpack(cls.FORMAT, data)
        return cls(
            t_ms=unpacked[0],
            gyro_z=unpacked[1],
            yaw=unpacked[2],
            accel_x=unpacked[3],
            accel_y=unpacked[4],
            front_range_mm=unpacked[5],
            left_range_mm=unpacked[6],
            right_range_mm=unpacked[7],
            enc_ticks_fl=unpacked[8],
            enc_ticks_fr=unpacked[9],
            enc_ticks_rl=unpacked[10],
            enc_ticks_rr=unpacked[11],
            battery_mv=unpacked[12],
            state=unpacked[13],
            fault_flags=unpacked[14],
        )


@dataclass
class CellObsMsg(BaseMessage):
    MSG_ID = MsgId.CELL_OBS
    cell_x: int = 0
    cell_y: int = 0
    heading: int = 0            # ARM-relative nearest cardinal k (0..3), increasing CCW
    walls: int = 0              # Bit0=L, Bit1=F, Bit2=R wall; Bit3=L, Bit4=F, Bit5=R UNKNOWN
    confidence_left: int = 100  # 0..100 %
    confidence_front: int = 100 # 0..100 %
    confidence_right: int = 100 # 0..100 %

    FORMAT = "<hhBBBBB"
    SIZE = struct.calcsize(FORMAT)  # 9 bytes

    def pack(self) -> bytes:
        return struct.pack(
            self.FORMAT,
            self.cell_x,
            self.cell_y,
            self.heading & 0xFF,
            self.walls & 0xFF,
            self.confidence_left & 0xFF,
            self.confidence_front & 0xFF,
            self.confidence_right & 0xFF,
        )

    @classmethod
    def unpack(cls, data: bytes) -> CellObsMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"CellObsMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        cx, cy, h, w, cl, cf, cr = struct.unpack(cls.FORMAT, data)
        return cls(
            cell_x=cx,
            cell_y=cy,
            heading=h,
            walls=w,
            confidence_left=cl,
            confidence_front=cf,
            confidence_right=cr,
        )


@dataclass
class LogMsg(BaseMessage):
    MSG_ID = MsgId.LOG
    level: int = 1  # 0=DEBUG, 1=INFO, 2=WARN, 3=ERROR
    text: str = ""

    HEADER_FORMAT = "<BH"
    HEADER_SIZE = struct.calcsize(HEADER_FORMAT)

    def pack(self) -> bytes:
        raw_text = self.text.encode("utf-8")
        header = struct.pack(self.HEADER_FORMAT, self.level & 0xFF, len(raw_text) & 0xFFFF)
        return header + raw_text

    @classmethod
    def unpack(cls, data: bytes) -> LogMsg:
        if len(data) < cls.HEADER_SIZE:
            raise ValueError(f"LogMsg too short: expected at least {cls.HEADER_SIZE}, got {len(data)}")
        level, text_len = struct.unpack_from(cls.HEADER_FORMAT, data, 0)
        actual_text = data[cls.HEADER_SIZE:cls.HEADER_SIZE + text_len].decode("utf-8", errors="replace")
        return cls(level=level, text=actual_text)


@dataclass
class ErrorMsg(BaseMessage):
    MSG_ID = MsgId.ERROR
    ref_msg_id: int = 0
    ref_seq: int = 0
    error_code: int = ErrorCode.BAD_STATE

    FORMAT = "<BHB"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.ref_msg_id & 0xFF, self.ref_seq & 0xFFFF, self.error_code & 0xFF)

    @classmethod
    def unpack(cls, data: bytes) -> ErrorMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"ErrorMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        ref_id, ref_seq, err = struct.unpack(cls.FORMAT, data)
        return cls(ref_msg_id=ref_id, ref_seq=ref_seq, error_code=err)


@dataclass
class SetGeometryMsg(BaseMessage):
    """v2.3: the maze cell geometry chosen by the owner. inner_mm = inside of a cell (wall to wall), pitch_mm =
    centre-to-centre distance of one FWD_CELL. The robot answers ERROR(BUSY) while a primitive runs and
    ERROR(INVALID_PARAM) for values outside its limits (inner 300..600 mm, pitch inner+3..inner+50 mm)."""
    MSG_ID = MsgId.SET_GEOMETRY
    inner_mm: int = 350
    pitch_mm: int = 365

    FORMAT = "<HH"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.inner_mm & 0xFFFF, self.pitch_mm & 0xFFFF)

    @classmethod
    def unpack(cls, data: bytes) -> SetGeometryMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"SetGeometryMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        inner, pitch = struct.unpack(cls.FORMAT, data)
        return cls(inner_mm=inner, pitch_mm=pitch)


@dataclass
class CmdHornMsg(BaseMessage):
    """v2.4: horn (buzzer) on/off with a lease. on=1 sounds the horn until ttl_ms passes or on=0 arrives; the
    client re-sends on=1 while the operator holds the button, so a lost release still ends the sound. The robot
    clamps ttl_ms to 1..1000 ms; on=1 with ttl_ms=0 means off. Accepted in every robot state (no motion)."""
    MSG_ID = MsgId.CMD_HORN
    on: int = 0
    ttl_ms: int = 400

    FORMAT = "<BH"
    SIZE = struct.calcsize(FORMAT)

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, 1 if self.on else 0, self.ttl_ms & 0xFFFF)

    @classmethod
    def unpack(cls, data: bytes) -> CmdHornMsg:
        if len(data) != cls.SIZE:
            raise ValueError(f"CmdHornMsg invalid length: expected {cls.SIZE}, got {len(data)}")
        on, ttl = struct.unpack(cls.FORMAT, data)
        return cls(on=on, ttl_ms=ttl)


# Registry mapping MsgId to concrete message classes
MESSAGE_REGISTRY: dict[MsgId, Type[BaseMessage]] = {
    MsgId.HELLO: HelloMsg,
    MsgId.HELLO_ACK: HelloAckMsg,
    MsgId.HEARTBEAT: HeartbeatMsg,
    MsgId.ARM: ArmMsg,
    MsgId.DISARM: DisarmMsg,
    MsgId.ESTOP: EstopMsg,
    MsgId.SET_MODE: SetModeMsg,
    MsgId.CMD_WHEELS: CmdWheelsMsg,
    MsgId.CMD_PRIMITIVE: CmdPrimitiveMsg,
    MsgId.PRIMITIVE_DONE: PrimitiveDoneMsg,
    MsgId.PRIMITIVE_FAILED: PrimitiveFailedMsg,
    MsgId.TELEMETRY: TelemetryMsg,
    MsgId.CELL_OBS: CellObsMsg,
    MsgId.LOG: LogMsg,
    MsgId.ERROR: ErrorMsg,
    MsgId.SET_GEOMETRY: SetGeometryMsg,
    MsgId.CMD_HORN: CmdHornMsg,
}
