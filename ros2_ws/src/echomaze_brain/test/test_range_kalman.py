import pytest

from echomaze_brain.core.pose_uncertainty import ForeAftUncertainty
from echomaze_brain.core.range_kalman import ScalarRangeKalman, fuse_fore_aft_travel


def test_scalar_range_kalman_converges_on_constant_distance():
    kf = ScalarRangeKalman(1.0, 25.0)
    for value in (104, 96, 103, 97, 102, 98, 101, 99, 100, 100):
        result = kf.update(value)
    assert result.value == pytest.approx(100.0, abs=1.5)
    assert result.sigma < 5.0


def test_scalar_range_kalman_dropout_only_grows_uncertainty():
    kf = ScalarRangeKalman(4.0, 25.0)
    kf.update(200.0)
    before = kf.variance
    result = kf.predict_dropout()
    assert not result.accepted
    assert result.value == 200.0
    assert kf.variance > before


def test_scalar_range_kalman_rejects_spike_and_reinitializes_real_step():
    kf = ScalarRangeKalman(1.0, 25.0, step_consistency=25.0, step_confirmations=2)
    for _ in range(8):
        kf.update(150.0)
    spike = kf.update(35.0)
    assert not spike.accepted and spike.value == pytest.approx(150.0)
    first = kf.update(480.0)
    second = kf.update(486.0)
    assert not first.accepted
    assert second.accepted and second.reinitialized
    assert second.value == 486.0


def test_fore_aft_fusion_tracks_command_without_stop_lag():
    fused = fuse_fore_aft_travel(574.0, 209.0, 365.0)
    assert fused.accepted
    assert fused.travel_mm == pytest.approx(365.0, abs=1.0)
    assert fused.sigma_mm < 8.0


def test_fore_aft_fusion_skips_dropout_and_changed_target():
    dropout = fuse_fore_aft_travel(574.0, None, 365.0)
    changed = fuse_fore_aft_travel(574.0, 900.0, 365.0)
    assert not dropout.accepted and dropout.reason == "dropout"
    assert not changed.accepted and "rejected" in changed.reason


def test_fore_aft_fusion_replaces_only_the_new_fwd_uncertainty():
    fa = ForeAftUncertainty(sigma_mm=68.0)
    fa.on_fwd(anchored=False)
    assert fa.sigma_mm > 80.0
    fa.correct_last_fwd(travel_error_mm=0.0, posterior_sigma_mm=7.0)
    assert fa.sigma_mm == pytest.approx(68.0 + 1.645 * 7.0)
