#include <unity.h>
#include <stdint.h>

#include "core/gyro_bias_estimator.h"
#include "robot_config.h"

using echomaze::core::GyroBiasEstimator;

namespace {
// Real car 2026-12-09: still car, boot bias wrong by ~19000 LSB (+145 deg/s at 131 LSB/(deg/s)).
constexpr int16_t STILL_RAW_GZ = 19010;
}

// A still car with motors off: one window re-estimates the bias to the true zero-rate output.
void test_gyro_zaru_recovers_wrong_boot_bias_while_disarmed() {
    GyroBiasEstimator est(echomaze::config::GYRO_ZARU_WINDOW_SAMPLES, echomaze::config::GYRO_ZARU_MAX_STD_LSB);
    float bias = 0.0f;   // the wrong boot bias
    bool accepted = false;
    for (int i = 0; i < echomaze::config::GYRO_ZARU_WINDOW_SAMPLES; ++i) {
        const int16_t noise = static_cast<int16_t>((i % 7) - 3) * 5;   // +-15 LSB sensor noise
        accepted = est.feed(static_cast<int16_t>(STILL_RAW_GZ + noise), true, bias) || accepted;
    }
    TEST_ASSERT_TRUE(accepted);
    const float residualDps = (STILL_RAW_GZ - bias) / 131.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, residualDps);
}

// Someone carries the car (rate fluctuates by tens of deg/s): the bias must not be learned.
void test_gyro_zaru_rejects_a_handled_car() {
    GyroBiasEstimator est(echomaze::config::GYRO_ZARU_WINDOW_SAMPLES, echomaze::config::GYRO_ZARU_MAX_STD_LSB);
    float bias = 123.0f;
    for (int i = 0; i < echomaze::config::GYRO_ZARU_WINDOW_SAMPLES * 3; ++i) {
        const int16_t rate = static_cast<int16_t>(((i / 10) % 2 == 0) ? 4000 : -3000);   // ~+-30 deg/s swings
        TEST_ASSERT_FALSE(est.feed(rate, true, bias));
    }
    TEST_ASSERT_EQUAL_FLOAT(123.0f, bias);
}

// Motors running (ARMED / primitive): never learn, and a partial still window is discarded.
void test_gyro_zaru_never_learns_while_motors_may_run() {
    GyroBiasEstimator est(echomaze::config::GYRO_ZARU_WINDOW_SAMPLES, echomaze::config::GYRO_ZARU_MAX_STD_LSB);
    float bias = 7.0f;
    for (int i = 0; i < echomaze::config::GYRO_ZARU_WINDOW_SAMPLES - 1; ++i) {
        TEST_ASSERT_FALSE(est.feed(500, true, bias));
    }
    TEST_ASSERT_FALSE(est.feed(500, false, bias));   // ARMED: window discarded
    for (int i = 0; i < echomaze::config::GYRO_ZARU_WINDOW_SAMPLES * 2; ++i) {
        TEST_ASSERT_FALSE(est.feed(9000, false, bias));
    }
    TEST_ASSERT_EQUAL_FLOAT(7.0f, bias);
}
