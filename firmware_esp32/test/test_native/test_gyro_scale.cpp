#include <unity.h>

#include <initializer_list>

#include "core/gyro_scale.h"
#include "robot_config.h"

using echomaze::core::gyroRateDps;
using echomaze::core::gyroScaleCorrection;

// Real car 2026-12-09: one real 360 deg hand rotation integrated to 756.3 / 758.8 deg at the datasheet 65.5 LSB/(deg/s).
// The measured sensitivity must turn that raw rotation back into one circle (within 1 %).
void test_gyro_scale_default_is_the_datasheet_conversion() {
    TEST_ASSERT_EQUAL_UINT8(1, echomaze::config::GYRO_FS_SEL);
    for (float readAtDatasheetDeg : {756.3f, 758.8f}) {
        const float rawLsbDeg = readAtDatasheetDeg * 65.5f;           // integrated raw LSB*s for the circle
        const float trueDeg = gyroRateDps(rawLsbDeg, echomaze::config::GYRO_LSB_PER_DPS, echomaze::config::GYRO_SCALE_CORRECTION);
        TEST_ASSERT_FLOAT_WITHIN(3.6f, 360.0f, trueDeg);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -90.0f, gyroRateDps(-90.0f * 131.0f, 131.0f, 1.0f));
}

// A chip 3 % under-reading turns 3 x 360 deg into 1047.6 deg; the correction restores 1080 deg.
void test_gyro_scale_correction_from_a_measured_rotation() {
    const float measured = 1080.0f * 0.97f;
    const float c = gyroScaleCorrection(1080.0f, measured);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f / 0.97f, c);
    // Integrating the under-read rate with the correction gives the true angle.
    const float lsb = 0.97f * 90.0f * 131.0f;            // what the chip reports for a true 90 deg/s
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 90.0f, gyroRateDps(lsb, 131.0f, c));
}

void test_gyro_scale_correction_guards_a_zero_measurement() {
    TEST_ASSERT_EQUAL_FLOAT(1.0f, gyroScaleCorrection(360.0f, 0.0f));
}
