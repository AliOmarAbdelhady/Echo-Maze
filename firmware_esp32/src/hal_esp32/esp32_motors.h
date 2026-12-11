#ifndef ECHOMAZE_ESP32_MOTORS_H
#define ECHOMAZE_ESP32_MOTORS_H

#include <Arduino.h>
#include <atomic>
#include "core/hal/imotor.h"
#include "pins.h"

namespace echomaze {
namespace esp32 {

class Esp32Motors : public core::IMotor {
public:
    static constexpr uint32_t PWM_FREQ_HZ = 20000; // 20 kHz
    static constexpr uint8_t  PWM_RES_BITS = 8;     // 8-bit (0-255)
    static constexpr int16_t  MAX_SLEW_PER_STEP = 17; // 150ms ramp 0->255 @ 100Hz

    // LEDC Channels
    static constexpr uint8_t LEDC_CH_LF = 0;
    static constexpr uint8_t LEDC_CH_LR = 1;
    static constexpr uint8_t LEDC_CH_RF = 2;
    static constexpr uint8_t LEDC_CH_RR = 3;

    Esp32Motors();

    void begin();

    void setPwm(int16_t left, int16_t right) override;
    void stop() override;
    void getTicks(int32_t &left, int32_t &right) override;
    void resetTicks() override;
    bool hasEncoders() const override { return HAS_ENCODERS; }

    void emergencyStop() override;
    void clearEmergencyStop() override;
    bool isEmergencyStopped() const override;

    /**
     * Called in 100 Hz control loop to execute 150 ms soft-start slew ramp.
     */
    void stepSlew();

    /** Both commanded and applied PWM are zero (no drive, slew finished). */
    bool isStill() const {
        return targetPwmL_ == 0 && targetPwmR_ == 0 && appliedPwmL_ == 0 && appliedPwmR_ == 0;
    }

private:
    void applyHardwareOutputs(int16_t left, int16_t right);
    static int16_t slewToward(int16_t current, int16_t target, int16_t maxDelta);

    int16_t targetPwmL_;
    int16_t targetPwmR_;
    int16_t appliedPwmL_;
    int16_t appliedPwmR_;

    volatile int32_t ticksL_;
    volatile int32_t ticksR_;
    std::atomic<bool> emergencyStop_;
};

} // namespace esp32
} // namespace echomaze

#endif // ECHOMAZE_ESP32_MOTORS_H
