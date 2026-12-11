#include <unity.h>

#include "core/gyro_integrator.h"
#include "robot_config.h"

using echomaze::core::gyroIntegrationDt;
using echomaze::core::gyroRawClipped;
using echomaze::core::gyroRateToCdegS;

// Real car 2026-12-09: a fixed 10 ms step drops the rotation of every late or skipped control cycle.
// A 90 deg/s pivot over 1 s sampled with three 30 ms hiccups must still integrate to 90 deg.
void test_gyro_dt_uses_the_measured_gap_so_late_cycles_keep_their_rotation() {
    int64_t t = 0, last = 0;
    bool have = false;
    float yaw = 0.0f;
    while (t <= 1000000) {
        const float dt = gyroIntegrationDt(t, last, have, 0.01f, echomaze::config::GYRO_MAX_DT_S);
        if (have) yaw += 90.0f * dt;
        last = t;
        have = true;
        t += (t == 200000 || t == 500000 || t == 800000) ? 30000 : 10000;
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 90.0f, yaw);
}

void test_gyro_dt_first_read_zero_gap_and_long_stall() {
    TEST_ASSERT_EQUAL_FLOAT(0.01f, gyroIntegrationDt(5000, 0, false, 0.01f, 0.05f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, gyroIntegrationDt(5000, 5000, true, 0.01f, 0.05f));
    TEST_ASSERT_EQUAL_FLOAT(0.05f, gyroIntegrationDt(2000000, 0, true, 0.01f, 0.05f));
}

// Turn test 2026-12-09: the pivot peaked at 326 deg/s as read at 65.5 LSB, i.e. 326 * 65.5 = 21353 LSB raw (155 deg/s
// true). With this chip's 1540 LSB offset at FS_SEL=1 the raw word must keep >= 25 % headroom over that pivot.
// (At FS_SEL=0 the same pivot needed ~42700 LSB: past int16 full scale, so it clipped.)
void test_gyro_full_scale_has_headroom_for_a_pivot_and_clipping_is_detected() {
    const float pivotRaw = 326.0f * 65.5f;
    TEST_ASSERT_TRUE(32767.0f - 1540.0f > 1.25f * pivotRaw);
    TEST_ASSERT_TRUE(gyroRawClipped(32767, echomaze::config::GYRO_CLIP_RAW));
    TEST_ASSERT_TRUE(gyroRawClipped(-32768, echomaze::config::GYRO_CLIP_RAW));
    TEST_ASSERT_FALSE(gyroRawClipped(20000, echomaze::config::GYRO_CLIP_RAW));
}

// Real car turn test 2026-12-09: peak 325 deg/s. A plain int16 cast of 330 deg/s gave -32536 (turning backwards).
void test_gyro_rate_word_saturates_instead_of_wrapping() {
    TEST_ASSERT_EQUAL_INT16(32500, gyroRateToCdegS(325.0f));
    TEST_ASSERT_EQUAL_INT16(32767, gyroRateToCdegS(330.0f));
    TEST_ASSERT_EQUAL_INT16(32767, gyroRateToCdegS(450.0f));
    TEST_ASSERT_EQUAL_INT16(-32767, gyroRateToCdegS(-450.0f));
    TEST_ASSERT_TRUE(gyroRateToCdegS(330.0f) > 0);
}
