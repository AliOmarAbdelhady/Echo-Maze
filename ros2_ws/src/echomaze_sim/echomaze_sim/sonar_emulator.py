"""
sonar_emulator.py - Emulates HC-SR04 Tri-Ultrasonic Sensor Sequential Pinging.

According to hardware/MAZE.md:
- 3 sensors: Front, Left, Right
- Fired strictly sequentially (never simultaneously)
- Cycle: Front -> Pause 30ms -> Left -> Pause 30ms -> Right -> Pause 30ms
- Range: 20mm to 4000mm (2cm to 4m)
"""

from __future__ import annotations

import time
import random
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


@dataclass
class SonarReading:
    range_mm: int
    valid: bool
    timestamp: float


@dataclass
class SonarFaultProfile:
    noise_sigma_m: float = 0.0
    dropout_probability: float = 0.0
    stuck_value_m: float = -1.0
    spike_probability: float = 0.0
    spike_delta_m: float = 0.0


class SonarFaultInjector:
    """Applies deterministic, per-ping sensor faults to Gazebo ranges."""

    SENSOR_NAMES = ("front", "left", "right")

    def __init__(self, profiles: Dict[str, SonarFaultProfile] | None = None, seed: int = 0):
        self.profiles = profiles or {
            sensor: SonarFaultProfile() for sensor in self.SENSOR_NAMES
        }
        self.rng = random.Random(seed)

    def set_seed(self, seed: int) -> None:
        self.rng.seed(seed)

    def apply(self, sensor: str, range_m: Optional[float]) -> Optional[float]:
        profile = self.profiles[sensor]
        if self.rng.random() < profile.dropout_probability:
            return None

        value = profile.stuck_value_m if profile.stuck_value_m >= 0 else range_m
        if value is None:
            return None
        if profile.noise_sigma_m > 0:
            value += self.rng.gauss(0.0, profile.noise_sigma_m)
        if self.rng.random() < profile.spike_probability:
            value += profile.spike_delta_m
        return value


# The Gazebo sonars sit this far BEHIND the chassis face (models/echomaze_robot/model.sdf: front 0.125 -> 0.122, side 0.075 -> 0.072)
# so a wall in contact with the nose is still > the lidar near-clip (<min>0.001</min>) and is rendered, never clipped away.
# gz measures from the sensor origin; the firmware's calibrations (FRONT_STOP_MM, SONAR_FRONT_INSET_MM = 0) are from the chassis
# face, so the adapter subtracts the inset again.
SONAR_ORIGIN_INSET_M = 0.003


def nose_range_m(ranges, range_min: float, range_max: float, inset_m: float = SONAR_ORIGIN_INSET_M) -> Optional[float]:
    """Distance from the CHASSIS FACE to the nearest surface in one gz LaserScan, or None for 'no echo'.

    Finite ranges inside [range_min, range_max] only (gz reports +-inf for a miss, which is no echo). The result can be <= 0
    when the nose touches or penetrates the obstacle; both emulators then report an INVALID sample, and a distance below the
    20 mm HC-SR04 minimum range is invalid too. A real HC-SR04 inside its dead zone never reports a surface BEHIND the
    obstacle; the old sensor model (gz <min> 0.02 near-clip) clipped a wall away and returned the next wall (batch 6).
    """
    valid = [r for r in ranges if r == r and r not in (float('inf'), float('-inf')) and range_min <= r <= range_max]
    # Rounded to 1 um: `raw - inset` is otherwise 0.9999999999999999 for a 1.003 m raw, and the emulators truncate to whole mm.
    return round(min(valid) - inset_m, 6) if valid else None


class SequentialSonarEmulator:
    """Emulates sequential round-robin ultrasonic firing and dead-time pauses."""

    def __init__(
        self,
        dead_time_sec: float = 0.030,
        min_range_mm: int = 20,
        max_range_mm: int = 4000,
        fault_injector: SonarFaultInjector | None = None,
    ):
        self.dead_time = dead_time_sec
        self.min_range = min_range_mm
        self.max_range = max_range_mm
        self.fault_injector = fault_injector

        # Last confirmed readings
        self.readings = {
            "front": SonarReading(range_mm=400, valid=True, timestamp=0.0),
            "left": SonarReading(range_mm=400, valid=True, timestamp=0.0),
            "right": SonarReading(range_mm=400, valid=True, timestamp=0.0),
        }

        # Raw continuous input buffers from Gazebo
        self._raw_ranges: Dict[str, Optional[float]] = {
            "front": 0.40,
            "left": 0.40,
            "right": 0.40,
        }

        # Sequencing state: 0 = Front, 1 = Left, 2 = Right
        self._sequence = ["front", "left", "right"]
        self._current_idx = 0
        self._last_ping_time = 0.0

    def update_raw_range(self, sensor: str, range_m: float) -> None:
        """Receive continuous range observation from Gazebo lidar/range topic."""
        if sensor in self._raw_ranges:
            self._raw_ranges[sensor] = range_m

    def step(self, now: float | None = None) -> Tuple[int, int, int]:
        """
        Advance the sequential firing state machine based on elapsed time.
        Returns the current (front_mm, left_mm, right_mm) triplet.
        """
        if now is None:
            now = time.monotonic()

        # Check if dead_time has elapsed to fire the next sensor in sequence
        if now - self._last_ping_time >= self.dead_time:
            self._last_ping_time = now
            active_sensor = self._sequence[self._current_idx]

            raw_m = self._raw_ranges[active_sensor]
            if self.fault_injector is not None:
                raw_m = self.fault_injector.apply(active_sensor, raw_m)
            if raw_m is None or raw_m <= 0.0 or raw_m * 1000.0 < self.min_range or raw_m > (self.max_range / 1000.0):
                # Out of range, inside the HC-SR04 dead zone (< min_range) or no echo return: INVALID, never a clamped 20 mm
                self.readings[active_sensor] = SonarReading(
                    range_mm=self.max_range, valid=False, timestamp=now
                )
            else:
                mm = int(raw_m * 1000.0)
                clamped_mm = max(self.min_range, min(self.max_range, mm))
                self.readings[active_sensor] = SonarReading(
                    range_mm=clamped_mm, valid=True, timestamp=now
                )

            # Advance to next sensor
            self._current_idx = (self._current_idx + 1) % len(self._sequence)

        # SIM_HAL uses -1 (0xffff on the wire) for an invalid sonar reading.
        return tuple(
            reading.range_mm if reading.valid else -1
            for reading in (
                self.readings["front"],
                self.readings["left"],
                self.readings["right"],
            )
        )


# ---------------------------------------------------------------------------------------------------
# Firmware-timed sonar model
# ---------------------------------------------------------------------------------------------------
import math


class _Channel:
    """Mirror of firmware `SonarChannel` (esp32_sonar.cpp): median-of-3 of VALID samples, last good value
    retained when a sample is invalid, `gen` increments only on a valid sample."""

    def __init__(self, hal_median: bool = True):
        self.hal_median = hal_median
        self.samples = [400, 400, 400]
        self.idx = 0
        self.filtered_mm = 400
        self.valid = True
        self.gen = 0
        self.last_sample_time = 0.0

    def add(self, mm: Optional[int], valid: bool, now: float) -> None:
        if valid and mm is not None and 20 <= mm <= 4000:
            if self.hal_median:
                self.samples[self.idx] = mm
                self.idx = (self.idx + 1) % 3
                a, b, c = self.samples
                if a > b: a, b = b, a
                if b > c: b, c = c, b
                if a > b: a, b = b, a
                self.filtered_mm = b
            else:
                self.filtered_mm = mm
            self.valid = True
            self.gen += 1
            self.last_sample_time = now
        else:
            self.valid = False   # last good value retained, flagged invalid

    def wire_mm(self) -> int:
        """SIM_HAL value: filtered distance, or -1 (0xffff) while the latest sample is invalid."""
        return self.filtered_mm if self.valid else -1


class FirmwareTimedSonarEmulator:
    """Reproduces the REAL firmware sonar schedule instead of a fixed sim clock.

    Source of truth: `firmware_esp32/src/hal_esp32/esp32_sonar.cpp` (+ `.h`):
    - one sensor at a time; a slot = trigger -> echo (round trip `2 d / 343 m/s`) or `ECHO_TIMEOUT` (25 ms) with no echo,
      then `REVERBERATION_GAP` (30 ms) before the next trigger;
    - the scheduler runs inside the 100 Hz control tick, so completion is noticed and the next trigger happens on the
      10 ms grid (`control_period_s`), e.g. an all-timeout slot is 60 ms, not 55 ms;
    - pattern F L R normally, F L F R while the firmware reports front priority (forward primitive / manual lease);
    - HAL median-of-3 over valid samples; invalid sample keeps the last value flagged invalid; generation counter
      increments only on valid samples.
    The front-priority flag must come from the firmware (see SIM_HAL.md "firmware-driven schedule").
    Known approximation: the range is sampled at trigger time (real sensor: at the reflection, <= ~12 ms later,
    <= ~5 mm of robot travel).
    """

    ECHO_TIMEOUT_S = 0.025
    REVERB_GAP_S = 0.030
    SPEED_OF_SOUND_M_S = 343.0
    NORMAL = (0, 1, 2)
    FRONT_PRIORITY = (0, 1, 0, 2)
    FRONT_ONLY = (0,)             # firmware flag bit1: every slot fires the front sensor (F F F F ...)
    SENSORS = ("front", "left", "right")

    def __init__(self, fault_injector: SonarFaultInjector | None = None, hal_median: bool = True,
                 control_period_s: float = 0.010, min_range_mm: int = 20, max_range_mm: int = 4000):
        self.fault_injector = fault_injector
        self.control_period = control_period_s
        self.min_range = min_range_mm
        self.max_range = max_range_mm
        self.channels = {name: _Channel(hal_median) for name in self.SENSORS}
        self._raw: Dict[str, Optional[float]] = {name: 0.40 for name in self.SENSORS}
        self.front_priority = False
        self.front_only = False
        self.blackout = FrontBlackout()
        self._next_sensor = 0
        self._epoch: Optional[float] = None
        self._next_trigger = 0.0
        self._active = None  # (sensor, t_trigger, t_processed, value_mm or None)
        self._completed_since_pop = 0
        self.slot_log: List[Tuple[str, float, float]] = []  # (sensor, t_trigger, t_processed) for tests/diagnostics
        self.log_slots = False
        self.trace_cb = None   # optional callable(dict): one record per completed measurement (raw, post-fault, valid, median, generation)

    # --- inputs -----------------------------------------------------------------------------------
    def update_raw_range(self, sensor: str, range_m: Optional[float], now: float | None = None) -> None:
        if sensor in self._raw:
            self._raw[sensor] = range_m
            if sensor == "front":
                self.blackout.observe(time.monotonic() if now is None else now, range_m)

    def set_front_priority(self, priority: bool) -> None:
        self.front_priority = bool(priority)

    def set_front_only(self, front_only: bool) -> None:
        """FRONT-ONLY (motor flag bit1) takes precedence over front priority: the side sensors are not fired at all."""
        self.front_only = bool(front_only)

    # --- helpers ----------------------------------------------------------------------------------
    def _grid_ceil(self, t: float) -> float:
        if self.control_period <= 0:
            return t
        k = math.ceil((t - self._epoch) / self.control_period - 1e-9)
        return self._epoch + k * self.control_period

    def _start(self, t_trigger: float) -> None:
        pattern = self.FRONT_ONLY if self.front_only else (self.FRONT_PRIORITY if self.front_priority else self.NORMAL)
        if self._next_sensor >= len(pattern):
            self._next_sensor = 0
        sensor = self.SENSORS[pattern[self._next_sensor]]
        self._next_sensor = (self._next_sensor + 1) % len(pattern)

        raw_m = self._raw[sensor]
        raw_in_mm = None if raw_m is None else int(raw_m * 1000.0)
        blackout = sensor == "front" and self.blackout.active(t_trigger)
        if sensor == "front" and self.blackout.active(t_trigger):
            raw_m = None                                   # blackout: no echo at all
        elif self.fault_injector is not None:
            raw_m = self.fault_injector.apply(sensor, raw_m)
        if raw_m is None or raw_m <= 0.0 or raw_m * 1000.0 < self.min_range or raw_m * 1000.0 > self.max_range:
            duration, value_mm = self.ECHO_TIMEOUT_S, None   # no usable echo: the firmware waits out the timeout
        else:
            duration = min(2.0 * raw_m / self.SPEED_OF_SOUND_M_S, self.ECHO_TIMEOUT_S)
            value_mm = int(raw_m * 1000.0)
        t_proc = self._grid_ceil(t_trigger + duration)
        self._active = (sensor, t_trigger, t_proc, value_mm, raw_in_mm, blackout)

    def _finish(self) -> None:
        sensor, t_trigger, t_proc, value_mm, raw_in_mm, blackout = self._active
        ch = self.channels[sensor]
        ch.add(value_mm, value_mm is not None, t_proc)
        if self.trace_cb is not None:
            self.trace_cb({'sensor': sensor, 't_trigger': t_trigger, 't_proc': t_proc, 'raw_mm': raw_in_mm, 'post_fault_mm': value_mm,
                           'valid': value_mm is not None, 'filtered_mm': ch.filtered_mm, 'wire_mm': ch.wire_mm(), 'gen': ch.gen,
                           'front_priority': self.front_priority, 'front_only': self.front_only, 'blackout': blackout})
        self._completed_since_pop += 1
        if self.log_slots:
            self.slot_log.append((sensor, t_trigger, t_proc))
        self._active = None
        self._next_trigger = t_proc + self.REVERB_GAP_S

    # --- time advance -----------------------------------------------------------------------------
    def step(self, now: float | None = None) -> Tuple[int, int, int]:
        """Process every slot event up to `now`; returns the HAL (front, left, right) wire triplet."""
        if now is None:
            now = time.monotonic()
        if self._epoch is None:
            self._epoch = now
            self._next_trigger = now
        while True:
            if self._active is None:
                if self._next_trigger > now + 1e-9:
                    break
                self._start(self._grid_ceil(self._next_trigger))
            else:
                if self._active[2] > now + 1e-9:
                    break
                self._finish()
        return tuple(self.channels[name].wire_mm() for name in self.SENSORS)

    def pop_new_sample(self) -> bool:
        """True once per batch of newly completed measurements (used to send a datagram immediately)."""
        n, self._completed_since_pop = self._completed_since_pop, 0
        return n > 0

    @property
    def front_gen(self) -> int:
        return self.channels["front"].gen


class FrontBlackout:
    """Test fault: 100% front-sonar dropout for a fixed window.

    - `start(now, ms)`            : blackout immediately (parameter `fault.front_blackout_ms`).
    - `arm_on_step(ms, drop_m)`   : arm once; the blackout starts at the instant the raw front range DROPS by >= drop_m
                                    between two consecutive observations (an obstacle appearing), `None` counting as
                                    out of range. Used for "dropout at the moment of appearance" with adapter-exact timing
                                    (the gz/ros CLI latency is ~0.8 s, far too coarse for that).
    """

    FAR_M = 4.0

    def __init__(self):
        self.until = -1.0
        self._arm_ms: Optional[float] = None
        self._drop_m = 0.10
        self._prev: Optional[float] = None
        self.triggered_at: Optional[float] = None

    def start(self, now: float, ms: float) -> None:
        self.until = now + ms / 1000.0
        self.triggered_at = now

    def arm_on_step(self, ms: float, drop_m: float = 0.10) -> None:
        self._arm_ms = ms if ms > 0 else None
        self._drop_m = drop_m
        self._prev = None
        self.triggered_at = None

    def observe(self, now: float, range_m: Optional[float]) -> None:
        r = self.FAR_M if range_m is None else range_m
        if self._arm_ms is not None and self._prev is not None and (self._prev - r) >= self._drop_m:
            self.start(now, self._arm_ms)
            self._arm_ms = None
        self._prev = r

    def active(self, now: float) -> bool:
        return now < self.until
