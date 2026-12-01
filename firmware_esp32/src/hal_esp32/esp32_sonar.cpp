#include "esp32_sonar.h"
#include <algorithm>
#include <driver/gpio.h>
#include <esp_timer.h>

namespace echomaze {
namespace esp32 {

void SonarChannel::addSample(int16_t mm, bool isValid) {
    if (isValid && mm >= 20 && mm <= 4000) {
        samples[sampleIdx] = mm;
        sampleIdx = (sampleIdx + 1) % 3;
        if (sampleIdx == 0) filled = true;
        filteredMm = computeMedian();
        valid = true;
        sampleGen++;
        sampleTimestampMs = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    } else {
        // Retain the last good distance value but mark the current sample invalid.
        valid = false;
    }
}

int16_t SonarChannel::computeMedian() const {
    int16_t a = samples[0];
    int16_t b = samples[1];
    int16_t c = samples[2];

    if (a > b) std::swap(a, b);
    if (b > c) std::swap(b, c);
    if (a > b) std::swap(a, b);
    return b;
}

Esp32Sonar::Esp32Sonar()
    : nextSensor_(0), activeSensor_(-1), triggerUs_(0), nextTriggerUs_(0) {}

void Esp32Sonar::begin() {
    front_.init(PIN_SONAR_FRONT_TRIG, PIN_SONAR_FRONT_ECHO);
    left_.init(PIN_SONAR_LEFT_TRIG, PIN_SONAR_LEFT_ECHO);
    right_.init(PIN_SONAR_RIGHT_TRIG, PIN_SONAR_RIGHT_ECHO);

    captures_[0].echoPin = PIN_SONAR_FRONT_ECHO;
    captures_[1].echoPin = PIN_SONAR_LEFT_ECHO;
    captures_[2].echoPin = PIN_SONAR_RIGHT_ECHO;

    pinMode(PIN_SONAR_FRONT_TRIG, OUTPUT);
    pinMode(PIN_SONAR_FRONT_ECHO, INPUT);
    pinMode(PIN_SONAR_LEFT_TRIG, OUTPUT);
    pinMode(PIN_SONAR_LEFT_ECHO, INPUT);
    pinMode(PIN_SONAR_RIGHT_TRIG, OUTPUT);
    pinMode(PIN_SONAR_RIGHT_ECHO, INPUT);

    digitalWrite(PIN_SONAR_FRONT_TRIG, LOW);
    digitalWrite(PIN_SONAR_LEFT_TRIG, LOW);
    digitalWrite(PIN_SONAR_RIGHT_TRIG, LOW);

    for (EchoCapture &capture : captures_) {
        attachInterruptArg(digitalPinToInterrupt(capture.echoPin), echoEdgeIsr, &capture, CHANGE);
    }
}

void IRAM_ATTR Esp32Sonar::echoEdgeIsr(void *arg) {
    auto *capture = static_cast<EchoCapture *>(arg);
    if (!capture) return;

    const int level = gpio_get_level(static_cast<gpio_num_t>(capture->echoPin));
    const int64_t edgeUs = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&capture->mux);
    if (level == 1 && capture->state == WAIT_RISE) {
        capture->riseUs = edgeUs;
        capture->state = WAIT_FALL;
    } else if (level == 0 && capture->state == WAIT_FALL) {
        capture->pulseWidthUs = edgeUs - capture->riseUs;
        capture->state = CAPTURE_COMPLETE;
    }
    portEXIT_CRITICAL_ISR(&capture->mux);
}

void Esp32Sonar::startSensor(uint8_t sensor, int64_t nowUs) {
    static constexpr int8_t trigPins[3] = {
        PIN_SONAR_FRONT_TRIG, PIN_SONAR_LEFT_TRIG, PIN_SONAR_RIGHT_TRIG
    };
    EchoCapture &capture = captures_[sensor];
    portENTER_CRITICAL(&capture.mux);
    capture.riseUs = 0;
    capture.pulseWidthUs = 0;
    capture.state = WAIT_RISE;
    portEXIT_CRITICAL(&capture.mux);

    digitalWrite(trigPins[sensor], LOW);
    delayMicroseconds(2);
    digitalWrite(trigPins[sensor], HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPins[sensor], LOW);

    triggerUs_ = nowUs;
    activeSensor_ = static_cast<int8_t>(sensor);
}

void Esp32Sonar::stepSequential() {
    const int64_t nowUs = esp_timer_get_time();
    if (activeSensor_ >= 0) {
        EchoCapture &capture = captures_[static_cast<uint8_t>(activeSensor_)];
        uint8_t state;
        int64_t pulseWidthUs;
        portENTER_CRITICAL(&capture.mux);
        state = capture.state;
        pulseWidthUs = capture.pulseWidthUs;
        portEXIT_CRITICAL(&capture.mux);

        SonarChannel *channel = activeSensor_ == 0 ? &front_ :
                                activeSensor_ == 1 ? &left_ : &right_;
        if (state == CAPTURE_COMPLETE) {
            const int16_t distanceMm = static_cast<int16_t>((pulseWidthUs * 10) / 58);
            channel->addSample(distanceMm, distanceMm >= 20 && distanceMm <= 4000);
            portENTER_CRITICAL(&capture.mux);
            capture.state = CAPTURE_IDLE;
            portEXIT_CRITICAL(&capture.mux);
            activeSensor_ = -1;
            nextTriggerUs_ = nowUs + REVERBERATION_GAP_US;
        } else if (nowUs - triggerUs_ >= ECHO_TIMEOUT_US) {
            channel->addSample(-1, false);
            portENTER_CRITICAL(&capture.mux);
            capture.state = CAPTURE_IDLE;
            portEXIT_CRITICAL(&capture.mux);
            activeSensor_ = -1;
            nextTriggerUs_ = nowUs + REVERBERATION_GAP_US;
        }
    }

    if (activeSensor_ < 0 && nowUs >= nextTriggerUs_) {
        // Normal pattern F L R (front every 3 slots); while a forward move runs, F L F R
        // (front every 2 slots, worst case 2 x (25 ms timeout + 30 ms gap + control-tick rounding) = 120 ms).
        static constexpr uint8_t kNormal[3] = {0, 1, 2};
        static constexpr uint8_t kFrontPriority[4] = {0, 1, 0, 2};
        static constexpr uint8_t kFrontOnly[1] = {0};
        // Standing still measuring the wall: front only (one slot per sample).
        const uint8_t *pattern = frontOnly_ ? kFrontOnly : (frontPriority_ ? kFrontPriority : kNormal);
        const uint8_t len = frontOnly_ ? 1 : (frontPriority_ ? 4 : 3);
        if (nextSensor_ >= len) nextSensor_ = 0;
        startSensor(pattern[nextSensor_], nowUs);
        nextSensor_ = static_cast<uint8_t>((nextSensor_ + 1) % len);
    }
}

void Esp32Sonar::getFrontSonar(int16_t &rangeMm, bool &valid) {
    rangeMm = front_.filteredMm;
    valid = front_.valid;
}

void Esp32Sonar::getLeftSonar(int16_t &rangeMm, bool &valid) {
    rangeMm = left_.filteredMm;
    valid = left_.valid;
}

void Esp32Sonar::getRightSonar(int16_t &rangeMm, bool &valid) {
    rangeMm = right_.filteredMm;
    valid = right_.valid;
}

} // namespace esp32
} // namespace echomaze
