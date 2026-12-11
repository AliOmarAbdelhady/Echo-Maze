#include <unity.h>
#include "core/range_kalman.h"

using echomaze::core::RangeKalman;

void test_range_kalman_converges_and_reduces_constant_noise() {
    RangeKalman kf(1.0f, 25.0f, 16.0f, 25.0f, 2);
    const float samples[] = {104, 96, 103, 97, 102, 98, 101, 99, 100, 100};
    for (float v : samples) kf.update(v);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 100.0f, kf.estimateMm());
    TEST_ASSERT_TRUE(kf.sigmaMm() < 5.0f);
}

void test_range_kalman_dropout_grows_covariance_without_fabricating_echo() {
    RangeKalman kf(4.0f, 25.0f, 16.0f, 25.0f, 2);
    kf.update(200.0f);
    const float before = kf.varianceMm2();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeKalman::Result::PREDICTED_ONLY),
                            static_cast<uint8_t>(kf.predictMissing()));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, kf.estimateMm());
    TEST_ASSERT_TRUE(kf.varianceMm2() > before);
}

void test_range_kalman_rejects_short_spike() {
    RangeKalman kf(1.0f, 25.0f, 16.0f, 25.0f, 2);
    for (int i = 0; i < 8; ++i) kf.update(155.0f + (i % 3) - 1.0f);
    const float before = kf.estimateMm();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeKalman::Result::REJECTED),
                            static_cast<uint8_t>(kf.update(35.0f)));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, before, kf.estimateMm());
}

void test_range_kalman_reinitializes_on_confirmed_scene_step() {
    RangeKalman kf(1.0f, 25.0f, 16.0f, 25.0f, 2);
    for (int i = 0; i < 8; ++i) kf.update(150.0f);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeKalman::Result::REJECTED),
                            static_cast<uint8_t>(kf.update(480.0f)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(RangeKalman::Result::REINITIALIZED),
                            static_cast<uint8_t>(kf.update(486.0f)));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 486.0f, kf.estimateMm());
}
