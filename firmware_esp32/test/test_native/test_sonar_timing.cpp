#include <unity.h>
#include <chrono>
#include <iostream>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_timer.h"
#include "../../src/hal_esp32/esp32_sonar.cpp"

namespace {
struct FakeInterrupt {
    void (*handler)(void *) = nullptr;
    void *arg = nullptr;
};

int64_t fakeNowUs = 0;
int fakeEchoLevel[40] = {};
FakeInterrupt fakeInterrupts[40];
uint32_t triggerCount[40] = {};
uint32_t interruptCount = 0;
int triggerOrder[1000] = {};
int64_t triggerTimesUs[1000] = {};
uint32_t triggerEvents = 0;

void resetFakeHardware() {
    fakeNowUs = 0;
    for (auto &level : fakeEchoLevel) level = 0;
    for (auto &interrupt : fakeInterrupts) interrupt = {};
    for (auto &count : triggerCount) count = 0;
    interruptCount = 0;
    triggerEvents = 0;
}

void triggerEdge(int pin, int level) {
    fakeEchoLevel[pin] = level;
    FakeInterrupt &interrupt = fakeInterrupts[pin];
    if (interrupt.handler) {
        ++interruptCount;
        interrupt.handler(interrupt.arg);
    }
}
}

int digitalPinToInterrupt(int pin) { return pin; }
void attachInterruptArg(int pin, void (*handler)(void *), void *arg, int) {
    fakeInterrupts[pin] = {handler, arg};
}
void pinMode(int, int) {}
void digitalWrite(int pin, int value) {
    if (value == 1 && (pin == PIN_SONAR_FRONT_TRIG || pin == PIN_SONAR_LEFT_TRIG ||
                       pin == PIN_SONAR_RIGHT_TRIG)) {
        ++triggerCount[pin];
        if (triggerEvents < 1000) {
            triggerOrder[triggerEvents] = pin;
            triggerTimesUs[triggerEvents] = fakeNowUs;
            ++triggerEvents;
        }
    }
}
void delayMicroseconds(uint32_t us) { fakeNowUs += us; }
int gpio_get_level(gpio_num_t pin) { return fakeEchoLevel[pin]; }
int64_t esp_timer_get_time(void) { return fakeNowUs; }

void test_sonar_edge_width_and_nonblocking_three_timeout_timing() {
    resetFakeHardware();
    echomaze::esp32::Esp32Sonar sonar;
    sonar.begin();
    TEST_ASSERT_NOT_NULL(fakeInterrupts[PIN_SONAR_FRONT_ECHO].handler);

    // Three 1,000 us front echoes (raw 172 mm) should pass through the per-unit
    // calibration and the median filter; the other two sensors receive no echo.
    for (uint32_t tick = 0; tick < 1000 && triggerCount[PIN_SONAR_FRONT_TRIG] < 3; ++tick) {
        fakeNowUs += 10000;
        const uint32_t before = triggerCount[PIN_SONAR_FRONT_TRIG];
        sonar.stepSequential();
        if (triggerCount[PIN_SONAR_FRONT_TRIG] > before) {
            triggerEdge(PIN_SONAR_FRONT_ECHO, 1);
            fakeNowUs += 1000;
            triggerEdge(PIN_SONAR_FRONT_ECHO, 0);
        }
    }
    fakeNowUs += 10000;
    sonar.stepSequential(); // Consume the third captured pulse.
    int16_t frontMm = 0;
    bool frontValid = false;
    sonar.getFrontSonar(frontMm, frontValid);
    TEST_ASSERT_TRUE(frontValid);
    const int16_t expectedFrontMm = echomaze::core::calibrateSonarMm(
        172, {echomaze::config::SONAR_FRONT_SCALE, echomaze::config::SONAR_FRONT_OFFSET_MM});
    TEST_ASSERT_INT_WITHIN(1, expectedFrontMm, frontMm);

    // Run a 100 Hz control cadence with every subsequent sonar echo absent.
    // The timing measurement covers the actual Esp32Sonar::stepSequential code
    // compiled against a fake GPIO/timer shim; it must never wait for timeout.
    uint64_t maxLoopNs = 0;
    for (uint32_t tick = 0; tick < 1000; ++tick) {
        const auto before = std::chrono::steady_clock::now();
        fakeNowUs += 10000;
        sonar.stepSequential();
        const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - before).count();
        if (static_cast<uint64_t>(elapsed) > maxLoopNs) maxLoopNs = elapsed;
    }
    std::printf("sonar all-timeout mock 100Hz control tick: max=%llu ns\n",
        static_cast<unsigned long long>(maxLoopNs));
    TEST_ASSERT_TRUE_MESSAGE(maxLoopNs < 10000000, "sonar scheduler exceeded 10ms control period");

    int16_t leftMm = 0, rightMm = 0;
    bool leftValid = true, rightValid = true;
    sonar.getFrontSonar(frontMm, frontValid);
    sonar.getLeftSonar(leftMm, leftValid);
    sonar.getRightSonar(rightMm, rightValid);
    TEST_ASSERT_FALSE(frontValid);
    TEST_ASSERT_FALSE(leftValid);
    TEST_ASSERT_FALSE(rightValid);

    TEST_ASSERT_TRUE(triggerCount[PIN_SONAR_FRONT_TRIG] > 0);
    TEST_ASSERT_TRUE(triggerCount[PIN_SONAR_LEFT_TRIG] > 0);
    TEST_ASSERT_TRUE(triggerCount[PIN_SONAR_RIGHT_TRIG] > 0);
    TEST_ASSERT_EQUAL_INT(PIN_SONAR_FRONT_TRIG, triggerOrder[0]);
    TEST_ASSERT_EQUAL_INT(PIN_SONAR_LEFT_TRIG, triggerOrder[1]);
    TEST_ASSERT_EQUAL_INT(PIN_SONAR_RIGHT_TRIG, triggerOrder[2]);
    for (uint32_t i = 1; i < triggerEvents; ++i) {
        TEST_ASSERT_TRUE(triggerTimesUs[i] - triggerTimesUs[i - 1] >=
            echomaze::esp32::Esp32Sonar::MIN_TRIGGER_INTERVAL_US);
    }
    // A settled wall observation must not count repeated reads of the same
    // cached side-channel echo as independent evidence.
    TEST_ASSERT_TRUE(echomaze::config::OBS_SAMPLE_MS * 1000u >=
        3u * echomaze::esp32::Esp32Sonar::MIN_TRIGGER_INTERVAL_US);
}

// Real-car regression (2026-12-08): the channel booted as a "valid 400 mm" reading, and after a
// run of missed echoes the median still mixed in the old distance, so a new wall showed up late.
void test_sonar_channel_has_no_fake_boot_value_and_reseeds_after_misses() {
    echomaze::esp32::SonarChannel ch;
    ch.init(PIN_SONAR_LEFT_TRIG, PIN_SONAR_LEFT_ECHO);
    TEST_ASSERT_FALSE(ch.valid);              // nothing measured yet
    TEST_ASSERT_EQUAL_INT16(0, ch.filteredMm);

    ch.addSample(250, true);                   // first echo is reported at once
    TEST_ASSERT_TRUE(ch.valid);
    TEST_ASSERT_EQUAL_INT16(250, ch.filteredMm);
    ch.addSample(252, true);
    ch.addSample(900, true);                   // single outlier: median rejects it
    TEST_ASSERT_INT_WITHIN(1, 252, ch.filteredMm); // Kalman stage may round between 250 and 252

    ch.addSample(-1, false);                   // two missed echoes (open space)...
    ch.addSample(-1, false);
    TEST_ASSERT_FALSE(ch.valid);
    ch.addSample(120, true);                   // ...then a new wall: no stale 250/252 mixed in
    TEST_ASSERT_TRUE(ch.valid);
    TEST_ASSERT_EQUAL_INT16(120, ch.filteredMm);

    ch.addSample(-1, false);                   // one isolated miss keeps the median history
    ch.addSample(125, true);
    TEST_ASSERT_EQUAL_INT16(120, ch.filteredMm);
}

void test_sonar_front_motion_bypasses_kalman_without_extra_stop_lag() {
    echomaze::esp32::SonarChannel ch;
    ch.init(PIN_SONAR_FRONT_TRIG, PIN_SONAR_FRONT_ECHO,
            echomaze::config::SONAR_KALMAN_FRONT_R_MM2);
    ch.addSample(600, true, false);
    ch.addSample(550, true, false);
    ch.addSample(500, true, false);
    // The median-of-three is 550. A static Kalman would lag above it; the
    // FWD path must expose the median exactly so obstacle-stop timing is unchanged.
    TEST_ASSERT_EQUAL_INT16(550, ch.filteredMm);
    ch.addSample(450, true, false);
    TEST_ASSERT_EQUAL_INT16(500, ch.filteredMm);
}
