#include <limits>
#include <unity.h>

#include "core/sonar_calibration.h"

using echomaze::core::SonarCalibration;
using echomaze::core::calibrateSonarMm;

void test_sonar_calibration_identity_and_per_channel_models() {
    TEST_ASSERT_EQUAL_INT16(237, calibrateSonarMm(237, {1.0f, 0.0f}));

    const SonarCalibration front{1.02f, -4.0f};
    const SonarCalibration left{0.95f, 12.0f};
    const SonarCalibration right{1.10f, -20.0f};
    TEST_ASSERT_EQUAL_INT16(200, calibrateSonarMm(200, front));
    TEST_ASSERT_EQUAL_INT16(202, calibrateSonarMm(200, left));
    TEST_ASSERT_EQUAL_INT16(200, calibrateSonarMm(200, right));
    TEST_ASSERT_EQUAL_INT16(302, calibrateSonarMm(300, front));
    TEST_ASSERT_EQUAL_INT16(297, calibrateSonarMm(300, left));
    TEST_ASSERT_EQUAL_INT16(310, calibrateSonarMm(300, right));
}

void test_sonar_calibration_rounds_and_saturates() {
    TEST_ASSERT_EQUAL_INT16(101, calibrateSonarMm(100, {1.0f, 0.5f}));
    TEST_ASSERT_EQUAL_INT16(-101, calibrateSonarMm(-100, {1.0f, -0.5f}));
    TEST_ASSERT_EQUAL_INT16(
        std::numeric_limits<int16_t>::max(), calibrateSonarMm(4000, {10.0f, 0.0f}));
    TEST_ASSERT_EQUAL_INT16(
        std::numeric_limits<int16_t>::min(), calibrateSonarMm(-4000, {10.0f, 0.0f}));
}
