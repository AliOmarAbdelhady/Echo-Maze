#ifndef ECHOMAZE_ESP32_SONAR_H
#define ECHOMAZE_ESP32_SONAR_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include "core/hal/irange.h"
#include "pins.h"

namespace echomaze {
namespace esp32 {

struct SonarChannel {
    int8_t trigPin;
    int8_t echoPin;
    int16_t samples[3];
    uint8_t sampleIdx;
    bool filled;
    int16_t filteredMm;
    bool valid;
    uint32_t sampleGen;
    uint32_t sampleTimestampMs;

    void init(int8_t trig, int8_t echo) {
        trigPin = trig;
        echoPin = echo;
        sampleIdx = 0;
        filled = false;
        filteredMm = 400;
        valid = true;
        sampleGen = 0;
        sampleTimestampMs = 0;
        for (int i = 0; i < 3; ++i) samples[i] = 400;
    }

    void addSample(int16_t mm, bool isValid);
    int16_t computeMedian() const;
};

class Esp32Sonar : public core::IRange {
public:
    static constexpr uint32_t ECHO_TIMEOUT_US = 25000;
    static constexpr uint32_t REVERBERATION_GAP_US = 30000;

    Esp32Sonar();

    void begin();

    /**
     * Advances the non-blocking echo scheduler and fires a sensor only when
     * the previous echo/timeout and reverberation gap have completed.
     */
    void stepSequential();

    void setFrontPriority(bool priority) override { frontPriority_ = priority; }
    void setFrontOnly(bool frontOnly) override { frontOnly_ = frontOnly; }
    void getFrontSonar(int16_t &rangeMm, bool &valid) override;
    void getLeftSonar(int16_t &rangeMm, bool &valid) override;
    void getRightSonar(int16_t &rangeMm, bool &valid) override;

    uint32_t getFrontSampleGeneration() const override { return front_.sampleGen; }
    uint32_t getFrontSampleTimestampMs() const override { return front_.sampleTimestampMs; }

private:
    enum CaptureState : uint8_t { WAIT_RISE, WAIT_FALL, CAPTURE_COMPLETE, CAPTURE_IDLE };
    struct EchoCapture {
        int8_t echoPin = -1;
        volatile int64_t riseUs = 0;
        volatile int64_t pulseWidthUs = 0;
        volatile uint8_t state = CAPTURE_IDLE;
        portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    };

    static void IRAM_ATTR echoEdgeIsr(void *arg);
    void startSensor(uint8_t sensor, int64_t nowUs);
    EchoCapture captures_[3];

    SonarChannel front_;
    SonarChannel left_;
    SonarChannel right_;
    uint8_t nextSensor_; // slot index into the F L R (normal) or F L F R (front priority) pattern
    volatile bool frontPriority_ = false;
    volatile bool frontOnly_ = false;
    int8_t activeSensor_;
    int64_t triggerUs_;
    int64_t nextTriggerUs_;
};

} // namespace esp32
} // namespace echomaze

#endif // ECHOMAZE_ESP32_SONAR_H
