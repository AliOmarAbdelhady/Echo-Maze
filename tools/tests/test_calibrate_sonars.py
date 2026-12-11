import csv
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from tools.calibrate_sonars import Reading, fit_channel, pooled_noise_variance, read_csv


def _reading(channel: str, measured_mm: float, true_mm: float | None) -> Reading:
    return Reading(1.0, channel, measured_mm / 1000.0, true_mm)


def test_fit_recovers_scale_offset_and_rejects_dropout_and_outlier() -> None:
    # true = 1.05 * measured - 7, with small symmetric measurement noise.
    rows = []
    for true_mm in (100.0, 200.0, 300.0):
        ideal = (true_mm + 7.0) / 1.05
        rows.extend(_reading("left", ideal + noise, true_mm) for noise in (-1.0, 0.0, 1.0))
    rows.append(_reading("left", 900.0, 200.0))
    rows.append(Reading(1.0, "left", math.inf, 200.0))

    result = fit_channel("left", rows)

    assert abs(result.scale - 1.05) < 0.001
    assert abs(result.offset_mm + 7.0) < 0.2
    assert result.rejected == 1
    assert result.dropouts == 1
    assert result.residual_rmse_mm < 1.0
    assert 0.9 < result.noise_variance_mm2 < 1.3


def test_channels_are_fitted_independently() -> None:
    rows = [
        _reading("front", 90.0, 100.0),
        _reading("front", 190.0, 200.0),
        _reading("right", 100.0, 100.0),
        _reading("right", 180.0, 200.0),
    ]

    front = fit_channel("front", rows)
    right = fit_channel("right", rows)

    assert abs(front.scale - 1.0) < 1e-9
    assert abs(front.offset_mm - 10.0) < 1e-9
    assert abs(right.scale - 1.25) < 1e-9
    assert abs(right.offset_mm + 25.0) < 1e-9


def test_stationary_variance_does_not_require_true_distance() -> None:
    rows = [_reading("front", value, None) for value in (99.0, 100.0, 101.0)]
    assert pooled_noise_variance(rows) == 1.0


def test_read_csv_accepts_dropouts_and_optional_reference(tmp_path: Path) -> None:
    path = tmp_path / "sonar.csv"
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("t_unix_s", "channel", "range_m", "true_mm"))
        writer.writerow((1.0, "front", 0.1, 100.0))
        writer.writerow((2.0, "front", "inf", ""))

    rows = read_csv(path)

    assert rows[0].true_mm == 100.0
    assert rows[0].measured_mm == 100.0
    assert rows[1].true_mm is None
    assert math.isinf(rows[1].range_m)
