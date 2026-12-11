"""Small, dependency-free Kalman helpers for sonar and commanded travel.

The filter equations follow Welch & Bishop's scalar random-constant example:
https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf

Innovation gating uses normalized innovation squared (NIS); NASA describes the
chi-square measurement-editing test here:
https://ntrs.nasa.gov/api/citations/20250002787/downloads/20250002787.pdf
"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class KalmanUpdate:
    value: float
    sigma: float
    accepted: bool
    reinitialized: bool = False


class ScalarRangeKalman:
    """Random-walk scalar KF with dropout prediction, NIS gating and step reset."""

    def __init__(self, process_variance: float, measurement_variance: float,
                 gate_nis: float = 16.0, step_consistency: float = 25.0,
                 step_confirmations: int = 2) -> None:
        if process_variance < 0 or measurement_variance <= 0 or gate_nis <= 0:
            raise ValueError("Kalman variances and gate must be positive")
        self.q = float(process_variance)
        self.r = float(measurement_variance)
        self.gate_nis = float(gate_nis)
        self.step_consistency = float(step_consistency)
        self.step_confirmations = max(1, int(step_confirmations))
        self.initialized = False
        self.value = 0.0
        self.variance = self.r
        self._pending: float | None = None
        self._pending_count = 0

    @property
    def sigma(self) -> float:
        return math.sqrt(self.variance)

    def reset(self, value: float, variance: float | None = None) -> KalmanUpdate:
        self.initialized = True
        self.value = float(value)
        self.variance = self.r if variance is None else max(float(variance), 1e-9)
        self._pending = None
        self._pending_count = 0
        return KalmanUpdate(self.value, self.sigma, True, True)

    def predict_dropout(self, process_variance: float | None = None) -> KalmanUpdate:
        if self.initialized:
            self.variance += self.q if process_variance is None else max(float(process_variance), 0.0)
        self._pending = None
        self._pending_count = 0
        return KalmanUpdate(self.value, self.sigma, False)

    def update(self, measurement: float, measurement_variance: float | None = None) -> KalmanUpdate:
        z = float(measurement)
        r = self.r if measurement_variance is None else max(float(measurement_variance), 1e-9)
        if not math.isfinite(z):
            return self.predict_dropout()
        if not self.initialized:
            return self.reset(z, r)

        self.variance += self.q
        innovation = z - self.value
        innovation_variance = self.variance + r
        if innovation * innovation / innovation_variance <= self.gate_nis:
            gain = self.variance / innovation_variance
            self.value += gain * innovation
            self.variance *= 1.0 - gain
            self._pending = None
            self._pending_count = 0
            return KalmanUpdate(self.value, self.sigma, True)

        if self._pending is not None and abs(z - self._pending) <= self.step_consistency:
            self._pending = z
            self._pending_count += 1
            if self._pending_count >= self.step_confirmations:
                return self.reset(z, r)
        else:
            self._pending = z
            self._pending_count = 1
        return KalmanUpdate(self.value, self.sigma, False)


@dataclass(frozen=True)
class FusedForeAftTravel:
    """Commanded/sonar-fused travel and uncertainty for one FWD primitive."""
    travel_mm: float
    sigma_mm: float
    accepted: bool
    innovation_mm: float | None
    reason: str
    commanded_mm: float = 0.0

    @property
    def error_mm(self) -> float:
        """Signed actual-minus-commanded travel error."""
        return self.travel_mm - self.commanded_mm


def fuse_fore_aft_travel(pre_mm: float | None, post_mm: float | None, commanded_mm: float,
                         *, motion_sigma_mm: float = 45.0, range_sigma_mm: float = 5.0,
                         gate_nis: float = 9.0) -> FusedForeAftTravel:
    """Fuse the motion model with a same-target front-range ruler.

    The caller must establish that pre/post see the same wall (EchoMaze does so
    with its stable-median travel verdict and reliable-range window). A dropout
    or changed target returns the command prior with grown uncertainty; it never
    invents an echo or anchors the pose.
    """
    command = float(commanded_mm)
    motion_var = float(motion_sigma_mm) ** 2
    if pre_mm is None or post_mm is None or not math.isfinite(pre_mm) or not math.isfinite(post_mm):
        return FusedForeAftTravel(command, math.sqrt(motion_var), False, None, "dropout", command)

    measured = float(pre_mm) - float(post_mm)
    measurement_var = 2.0 * float(range_sigma_mm) ** 2
    innovation = measured - command
    innovation_var = motion_var + measurement_var
    if innovation * innovation / innovation_var > gate_nis:
        return FusedForeAftTravel(command, math.sqrt(motion_var), False, innovation,
                                  "innovation gate rejected changed target/outlier", command)

    gain = motion_var / innovation_var
    fused = command + gain * innovation
    posterior_var = (1.0 - gain) * motion_var
    return FusedForeAftTravel(fused, math.sqrt(posterior_var), True, innovation, "accepted", command)
