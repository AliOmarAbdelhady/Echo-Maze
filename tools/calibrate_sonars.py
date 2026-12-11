#!/usr/bin/env python3
"""Fit independent HC-SR04 scale/offset corrections from ROS or a CSV.

The calibration model is ``true_mm = scale * measured_mm + offset_mm``.
ROS imports are deliberately lazy so offline fitting and tests need only Python.

Sources for the measurement and calibration model:
- HC-SR04 timing/range datasheet: https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf
- NIST linear calibration guidance: https://www.itl.nist.gov/div898/handbook/mpc/section3/mpc366.htm
- HC-SR04 multi-distance calibration example:
  https://jurnal.utu.ac.id/jmekanova/article/viewFile/9333/pdf
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import statistics
import sys
import time
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

CHANNELS = ("front", "left", "right")
OUTLIER_SIGMA = 3.5
# HC-SR04 quantisation/multipath can form stable modes several millimetres apart;
# the supplied stationary capture spans 11 mm on the right channel. Keep those
# modes while still rejecting isolated gross returns before fitting.
OUTLIER_FLOOR_MM = 15.0


@dataclass(frozen=True)
class Reading:
    t_unix_s: float
    channel: str
    range_m: float
    true_mm: float | None

    @property
    def measured_mm(self) -> float:
        return self.range_m * 1000.0


@dataclass(frozen=True)
class FitResult:
    channel: str
    scale: float
    offset_mm: float
    kept: tuple[Reading, ...]
    rejected: int
    dropouts: int
    residual_rmse_mm: float
    residual_max_abs_mm: float
    noise_variance_mm2: float
    residual_variance_mm2: float


def _finite(reading: Reading) -> bool:
    return math.isfinite(reading.range_m) and reading.range_m > 0.0


def reject_outliers(readings: Sequence[Reading]) -> tuple[list[Reading], int]:
    """Reject within-reference outliers using a robust median/MAD gate."""
    groups: dict[tuple[str, float | None], list[Reading]] = defaultdict(list)
    for reading in readings:
        if _finite(reading):
            groups[(reading.channel, reading.true_mm)].append(reading)

    kept: list[Reading] = []
    rejected = 0
    for group in groups.values():
        values = [item.measured_mm for item in group]
        median = statistics.median(values)
        mad = statistics.median(abs(value - median) for value in values)
        threshold = max(OUTLIER_FLOOR_MM, OUTLIER_SIGMA * 1.4826 * mad)
        for item in group:
            if abs(item.measured_mm - median) <= threshold:
                kept.append(item)
            else:
                rejected += 1
    return kept, rejected


def _sample_variance(values: Sequence[float]) -> float:
    return statistics.variance(values) if len(values) >= 2 else 0.0


def pooled_noise_variance(readings: Sequence[Reading], scale: float = 1.0) -> float:
    """Return pooled within-position variance, excluding between-distance changes."""
    groups: dict[float | None, list[float]] = defaultdict(list)
    for reading in readings:
        if _finite(reading):
            groups[reading.true_mm].append(reading.measured_mm * scale)
    squared_deviations: list[float] = []
    degrees_of_freedom = 0
    for values in groups.values():
        if len(values) < 2:
            continue
        mean = statistics.fmean(values)
        squared_deviations.extend((value - mean) ** 2 for value in values)
        degrees_of_freedom += len(values) - 1
    return sum(squared_deviations) / degrees_of_freedom if degrees_of_freedom else 0.0


def fit_channel(channel: str, readings: Sequence[Reading]) -> FitResult:
    channel_rows = [reading for reading in readings if reading.channel == channel]
    dropouts = sum(not _finite(reading) for reading in channel_rows)
    finite_rows = [reading for reading in channel_rows if _finite(reading)]
    kept, rejected = reject_outliers(finite_rows)
    referenced = [reading for reading in kept if reading.true_mm is not None]
    references = {reading.true_mm for reading in referenced}
    if len(references) < 2:
        raise ValueError(f"{channel}: need at least two distinct true_mm distances")

    x = [reading.measured_mm for reading in referenced]
    y = [float(reading.true_mm) for reading in referenced]
    x_mean = statistics.fmean(x)
    y_mean = statistics.fmean(y)
    denominator = sum((value - x_mean) ** 2 for value in x)
    if denominator <= 0.0:
        raise ValueError(f"{channel}: measured ranges have no spread")
    scale = sum((xi - x_mean) * (yi - y_mean) for xi, yi in zip(x, y)) / denominator
    offset = y_mean - scale * x_mean
    residuals = [yi - (scale * xi + offset) for xi, yi in zip(x, y)]
    rmse = math.sqrt(statistics.fmean(value * value for value in residuals))
    max_abs = max(abs(value) for value in residuals)
    return FitResult(
        channel=channel,
        scale=scale,
        offset_mm=offset,
        kept=tuple(referenced),
        rejected=rejected,
        dropouts=dropouts,
        residual_rmse_mm=rmse,
        residual_max_abs_mm=max_abs,
        noise_variance_mm2=pooled_noise_variance(referenced, scale),
        residual_variance_mm2=_sample_variance(residuals),
    )


def read_csv(path: Path) -> list[Reading]:
    readings: list[Reading] = []
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        required = {"t_unix_s", "channel", "range_m"}
        if not reader.fieldnames or not required.issubset(reader.fieldnames):
            raise ValueError(f"CSV must contain {', '.join(sorted(required))}")
        for line_number, row in enumerate(reader, start=2):
            channel = row["channel"].strip().lower()
            if channel not in CHANNELS:
                raise ValueError(f"line {line_number}: unknown channel {channel!r}")
            true_text = (row.get("true_mm") or "").strip()
            readings.append(
                Reading(
                    t_unix_s=float(row["t_unix_s"]),
                    channel=channel,
                    range_m=float(row["range_m"]),
                    true_mm=float(true_text) if true_text else None,
                )
            )
    return readings


def write_csv(path: Path, readings: Iterable[Reading]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("t_unix_s", "channel", "range_m", "true_mm"))
        for item in readings:
            writer.writerow((item.t_unix_s, item.channel, item.range_m, item.true_mm))


def _parse_csv_list(value: str, allowed: Sequence[str] | None = None) -> list[str]:
    result = [part.strip().lower() for part in value.split(",") if part.strip()]
    if not result:
        raise argparse.ArgumentTypeError("list cannot be empty")
    if allowed is not None:
        invalid = sorted(set(result) - set(allowed))
        if invalid:
            raise argparse.ArgumentTypeError(f"unknown value(s): {', '.join(invalid)}")
    return result


def _distances(value: str) -> list[float]:
    try:
        result = [float(part) for part in value.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("distances must be comma-separated numbers") from exc
    if len(set(result)) < 2 or any(distance < 20.0 for distance in result):
        raise argparse.ArgumentTypeError("provide at least two distinct distances >= 20 mm")
    return result


def collect_ros(
    channels: Sequence[str], distances_mm: Sequence[float], samples: int, domain_id: int
) -> list[Reading]:
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    try:
        import rclpy
        from sensor_msgs.msg import Range
    except ImportError as exc:
        raise RuntimeError("ROS mode requires rclpy and sensor_msgs; run inside echomaze-dev") from exc

    rclpy.init(args=None)
    node = rclpy.create_node("echomaze_sonar_calibrator")
    active: dict[str, float | None] = {channel: None for channel in channels}
    captured: dict[str, list[Reading]] = {channel: [] for channel in channels}

    def callback(message: Range, channel: str) -> None:
        true_mm = active[channel]
        if true_mm is None or len(captured[channel]) >= samples:
            return
        captured[channel].append(Reading(time.time(), channel, float(message.range), true_mm))

    subscriptions = [
        node.create_subscription(
            Range, f"/range/{channel}", lambda msg, name=channel: callback(msg, name), 10
        )
        for channel in channels
    ]
    del subscriptions  # rclpy node retains ownership
    all_readings: list[Reading] = []
    try:
        for channel in channels:
            for distance_mm in distances_mm:
                input(
                    f"Put a flat perpendicular wall {distance_mm:g} mm from the "
                    f"{channel.upper()} sensor face, keep the car still, then press Enter. "
                )
                captured[channel] = []
                active[channel] = distance_mm
                deadline = time.monotonic() + max(15.0, samples * 1.0)
                while len(captured[channel]) < samples and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.25)
                active[channel] = None
                batch = captured[channel]
                all_readings.extend(batch)
                finite = sum(_finite(item) for item in batch)
                print(f"  recorded {len(batch)} messages: {finite} echoes, {len(batch) - finite} dropouts")
                if len(batch) < samples:
                    raise RuntimeError(f"timed out waiting for /range/{channel}")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return all_readings


def print_variance_only(readings: Sequence[Reading], channels: Sequence[str]) -> None:
    print("No true_mm references found; reporting stationary published-stream variance only.")
    for channel in channels:
        rows = [item for item in readings if item.channel == channel]
        dropouts = sum(not _finite(item) for item in rows)
        kept, rejected = reject_outliers(rows)
        variance = pooled_noise_variance(kept)
        print(
            f"{channel}: kept={len(kept)} outliers={rejected} dropouts={dropouts} "
            f"variance={variance:.3f} mm^2 sigma={math.sqrt(variance):.3f} mm"
        )


def print_results(results: Sequence[FitResult]) -> None:
    for result in results:
        print(f"\n{result.channel.upper()}")
        print(
            f"  kept={len(result.kept)} outliers={result.rejected} dropouts={result.dropouts} "
            f"RMSE={result.residual_rmse_mm:.3f} mm "
            f"max|residual|={result.residual_max_abs_mm:.3f} mm"
        )
        print(
            f"  within-distance variance={result.noise_variance_mm2:.3f} mm^2; "
            f"fit residual variance={result.residual_variance_mm2:.3f} mm^2"
        )
        grouped: dict[float, list[Reading]] = defaultdict(list)
        for item in result.kept:
            grouped[float(item.true_mm)].append(item)
        for true_mm, rows in sorted(grouped.items()):
            mean_raw = statistics.fmean(item.measured_mm for item in rows)
            corrected = result.scale * mean_raw + result.offset_mm
            print(
                f"    reference={true_mm:7.1f} raw_mean={mean_raw:8.3f} "
                f"corrected={corrected:8.3f} residual={true_mm - corrected:+7.3f} mm"
            )

    print("\nPaste into firmware_esp32/include/robot_config.h:")
    for result in results:
        prefix = f"SONAR_{result.channel.upper()}"
        print(f"constexpr float {prefix}_SCALE = {result.scale:.8f}f;")
        print(f"constexpr float {prefix}_OFFSET_MM = {result.offset_mm:.4f}f;")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, help="offline CSV input (true_mm required to fit)")
    parser.add_argument("--output-csv", type=Path, help="write live ROS samples to this CSV")
    parser.add_argument("--domain-id", type=int, help="ROS domain for live collection (required live)")
    parser.add_argument(
        "--channels", type=lambda value: _parse_csv_list(value, CHANNELS), default=list(CHANNELS)
    )
    parser.add_argument("--distances-mm", type=_distances, default=[100.0, 200.0, 300.0])
    parser.add_argument("--samples", type=int, default=30, help="ROS messages per distance (default: 30)")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.samples < 5:
        raise SystemExit("--samples must be at least 5")
    if args.csv:
        readings = read_csv(args.csv)
    else:
        if args.domain_id is None:
            raise SystemExit("--domain-id is required for live ROS collection")
        readings = collect_ros(args.channels, args.distances_mm, args.samples, args.domain_id)
        if args.output_csv:
            write_csv(args.output_csv, readings)
            print(f"Wrote {len(readings)} rows to {args.output_csv}")

    selected = [item for item in readings if item.channel in args.channels]
    if not any(item.true_mm is not None for item in selected):
        print_variance_only(selected, args.channels)
        return 0
    try:
        results = [fit_channel(channel, selected) for channel in args.channels]
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc
    print_results(results)
    return 0


if __name__ == "__main__":
    sys.exit(main())
