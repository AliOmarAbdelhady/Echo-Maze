"""Pure (rclpy-free) helpers for the SIM_HAL UDP wire format, shared by sim_adapter and its tests.

Sensor datagram (adapter -> firmware): legacy 20 B `<hhhhhHii`; with the firmware-driven-schedule extension a trailing
`uint32 front_gen` (24 B) that increments only when the front sonar produced a NEW VALID measurement.
Motor datagram (firmware -> adapter): legacy 4 B `<hh`; with the extension a trailing `uint8 flags`, bit0 = front priority
(`IRange::setFrontPriority`).
"""
from __future__ import annotations

import struct
from typing import Optional, Tuple

SENSOR_FMT_LEGACY = '<hhhhhHii'
SENSOR_FMT_EXT = '<hhhhhHiiI'
SENSOR_FMT_TIME = '<hhhhhHiiII'
FLAG_FRONT_PRIORITY = 0x01
FLAG_FRONT_ONLY = 0x02      # bit1: fire only the front sensor every slot (takes precedence over bit0)


def pack_sensor(front_mm: int, left_mm: int, right_mm: int, heading_cdeg: int, gyro_z: int, vbat_mv: int,
                front_gen: Optional[int] = None, sim_time_ms: Optional[int] = None) -> bytes:
    args = (int(front_mm), int(left_mm), int(right_mm), int(heading_cdeg), int(gyro_z), int(vbat_mv), 0, 0)
    if sim_time_ms is not None:
        f_gen = (front_gen or 0) & 0xFFFFFFFF
        return struct.pack(SENSOR_FMT_TIME, *args, f_gen, int(sim_time_ms) & 0xFFFFFFFF)
    if front_gen is None:
        return struct.pack(SENSOR_FMT_LEGACY, *args)
    return struct.pack(SENSOR_FMT_EXT, *args, int(front_gen) & 0xFFFFFFFF)


def parse_motor(data: bytes) -> Tuple[int, int, Optional[bool]]:
    """Returns (pwm_l, pwm_r, front_priority or None when the firmware sent the legacy 4-byte packet)."""
    if len(data) < 4:
        raise ValueError('motor datagram shorter than 4 bytes')
    pwm_l, pwm_r = struct.unpack('<hh', data[:4])
    flags = data[4] if len(data) >= 5 else None
    return pwm_l, pwm_r, (None if flags is None else bool(flags & FLAG_FRONT_PRIORITY))


def motor_flags(data: bytes) -> Optional[int]:
    """Raw flags byte of a motor datagram (None for the legacy 4-byte packet)."""
    return data[4] if len(data) >= 5 else None


class PriorityTracker:
    """Decides the front-priority input of the sonar emulator.

    mode 'firmware': only the firmware flag (False until a 5-byte packet arrives).
    mode 'auto'    : firmware flag when the firmware sends it, otherwise an approximation: both wheels driven
                     forward, held `hold_s` after the last forward PWM (covers the primitive's start lag/stops).
    mode 'off'     : never.
    """

    def __init__(self, mode: str = 'auto', hold_s: float = 0.30):
        if mode not in ('auto', 'firmware', 'off'):
            raise ValueError(mode)
        self.mode = mode
        self.hold_s = hold_s
        self.flag: Optional[bool] = None
        self.front_only: bool = False
        self._last_forward = -1e9

    def update_flags(self, flags: Optional[int]) -> None:
        """Raw flags byte: bit1 FRONT-ONLY (mode 'off' ignores everything)."""
        if flags is not None:
            self.front_only = bool(flags & FLAG_FRONT_ONLY) and self.mode != 'off'

    def update(self, now: float, pwm_l: int, pwm_r: int, flag: Optional[bool]) -> None:
        if flag is not None:
            self.flag = flag
        if pwm_l > 0 and pwm_r > 0:
            self._last_forward = now

    def priority(self, now: float) -> bool:
        if self.mode == 'off':
            return False
        if self.flag is not None:
            return self.flag
        if self.mode == 'firmware':
            return False
        return (now - self._last_forward) <= self.hold_s
