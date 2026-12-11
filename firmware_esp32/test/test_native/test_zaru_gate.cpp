#include <unity.h>
#include <stdint.h>

#include "core/zaru_gate.h"
#include "robot_config.h"

using echomaze::core::ZaruGate;

namespace {
constexpr uint32_t SETTLE = echomaze::config::GYRO_ZARU_ARMED_SETTLE_MS;
}

// DISARMED / FAULT: motors are disabled, so the car is stationary (unchanged behaviour).
void test_zaru_gate_disarmed_is_stationary() {
    ZaruGate gate(SETTLE);
    TEST_ASSERT_TRUE(gate.stationary(false, false, true, 1000));
}

// Regression (real car 2026-12-09): ARMED and idle between primitives was never stationary, so the
// leftover gyro bias drifted the heading for the whole run (the car ended 90 deg off the web view).
void test_zaru_gate_armed_idle_becomes_stationary_after_settle() {
    ZaruGate gate(SETTLE);
    TEST_ASSERT_TRUE(gate.stationary(false, false, true, 0));          // DISARMED
    TEST_ASSERT_FALSE(gate.stationary(true, false, true, 10));         // just ARMED: settling
    TEST_ASSERT_FALSE(gate.stationary(true, false, true, 10 + SETTLE - 1));
    TEST_ASSERT_TRUE(gate.stationary(true, false, true, 10 + SETTLE)); // ARMED, idle, settled
}

// A running primitive or any PWM (manual drive, slew still ramping) is motion and restarts the settle.
void test_zaru_gate_motion_restarts_the_settle() {
    ZaruGate gate(SETTLE);
    gate.stationary(true, false, true, 0);
    TEST_ASSERT_TRUE(gate.stationary(true, false, true, SETTLE + 100));
    TEST_ASSERT_FALSE(gate.stationary(true, true, true, SETTLE + 200));    // primitive running
    TEST_ASSERT_FALSE(gate.stationary(true, false, true, SETTLE + 300));   // coasting after it
    TEST_ASSERT_FALSE(gate.stationary(true, false, false, 2 * SETTLE + 300)); // manual PWM
    TEST_ASSERT_FALSE(gate.stationary(true, false, true, 3 * SETTLE + 299));
    TEST_ASSERT_TRUE(gate.stationary(true, false, true, 3 * SETTLE + 300));
}

// millis() wraps after ~49.7 days: the settle arithmetic must survive it.
void test_zaru_gate_survives_millis_wrap() {
    ZaruGate gate(SETTLE);
    const uint32_t nearWrap = 0xFFFFFFFFu - 100u;
    gate.stationary(true, false, false, nearWrap);                      // motion just before the wrap
    TEST_ASSERT_FALSE(gate.stationary(true, false, true, nearWrap + 50u));
    TEST_ASSERT_TRUE(gate.stationary(true, false, true, nearWrap + SETTLE));
}
