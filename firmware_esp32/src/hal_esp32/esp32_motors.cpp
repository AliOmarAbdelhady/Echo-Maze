#include "esp32_motors.h"
#include <stdlib.h>
#include "robot_config.h"

namespace echomaze {
namespace esp32 {

Esp32Motors::Esp32Motors()
    : targetPwmL_(0),
      targetPwmR_(0),
      appliedPwmL_(0),
      appliedPwmR_(0),
      ticksL_(0),
      ticksR_(0),
      emergencyStop_(false) {}

void Esp32Motors::begin() {
    // Configure Direction Pins
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);

    // Modern Arduino ESP32 3.x LEDC setup (pin-based LEDC attach)
    // Wiring v3.0.0: ONE L298N, both motors of a side in parallel on one bridge -> one PWM pin per side.
    ledcAttach(PIN_MOTOR_L_PWM, PWM_FREQ_HZ, PWM_RES_BITS);   // ENA: left front + left rear
    ledcAttach(PIN_MOTOR_R_PWM, PWM_FREQ_HZ, PWM_RES_BITS);   // ENB: right front + right rear

    stop();
}

int16_t Esp32Motors::slewToward(int16_t current, int16_t target, int16_t maxDelta) {
    if (target > current) {
        int16_t next = current + maxDelta;
        return (next > target) ? target : next;
    } else if (target < current) {
        int16_t next = current - maxDelta;
        return (next < target) ? target : next;
    }
    return target;
}

void Esp32Motors::setPwm(int16_t left, int16_t right) {
    if (emergencyStop_.load(std::memory_order_seq_cst)) {
        targetPwmL_ = 0;
        targetPwmR_ = 0;
        appliedPwmL_ = 0;
        appliedPwmR_ = 0;
        applyHardwareOutputs(0, 0);
        return;
    }
    if (left > 255) left = 255;
    if (left < -255) left = -255;
    if (right > 255) right = 255;
    if (right < -255) right = -255;

    targetPwmL_ = left;
    targetPwmR_ = right;
}

void Esp32Motors::stop() {
    targetPwmL_ = 0;
    targetPwmR_ = 0;
    appliedPwmL_ = 0;
    appliedPwmR_ = 0;
    applyHardwareOutputs(0, 0);
}

void Esp32Motors::emergencyStop() {
    emergencyStop_.store(true, std::memory_order_seq_cst);
    targetPwmL_ = 0;
    targetPwmR_ = 0;
    appliedPwmL_ = 0;
    appliedPwmR_ = 0;
    applyHardwareOutputs(0, 0);
}

void Esp32Motors::clearEmergencyStop() {
    emergencyStop_.store(false, std::memory_order_seq_cst);
}

bool Esp32Motors::isEmergencyStopped() const {
    return emergencyStop_.load(std::memory_order_seq_cst);
}

void Esp32Motors::stepSlew() {
    if (emergencyStop_.load(std::memory_order_seq_cst)) {
        targetPwmL_ = 0;
        targetPwmR_ = 0;
        appliedPwmL_ = 0;
        appliedPwmR_ = 0;
        applyHardwareOutputs(0, 0);
        return;
    }
    appliedPwmL_ = slewToward(appliedPwmL_, targetPwmL_, MAX_SLEW_PER_STEP);
    appliedPwmR_ = slewToward(appliedPwmR_, targetPwmR_, MAX_SLEW_PER_STEP);
    applyHardwareOutputs(appliedPwmL_, appliedPwmR_);
}

void Esp32Motors::applyHardwareOutputs(int16_t left, int16_t right) {
    // Per-side wiring polarity (robot_config.h); logical +PWM always means "forward".
    if (config::MOTOR_LEFT_INVERTED) left = static_cast<int16_t>(-left);
    if (config::MOTOR_RIGHT_INVERTED) right = static_cast<int16_t>(-right);

    // Left motor direction
    if (left > 0) {
        digitalWrite(PIN_MOTOR_L_IN1, HIGH);
        digitalWrite(PIN_MOTOR_L_IN2, LOW);
    } else if (left < 0) {
        digitalWrite(PIN_MOTOR_L_IN1, LOW);
        digitalWrite(PIN_MOTOR_L_IN2, HIGH);
    } else {
        digitalWrite(PIN_MOTOR_L_IN1, LOW);
        digitalWrite(PIN_MOTOR_L_IN2, LOW);
    }

    // Right motor direction
    if (right > 0) {
        digitalWrite(PIN_MOTOR_R_IN1, HIGH);
        digitalWrite(PIN_MOTOR_R_IN2, LOW);
    } else if (right < 0) {
        digitalWrite(PIN_MOTOR_R_IN1, LOW);
        digitalWrite(PIN_MOTOR_R_IN2, HIGH);
    } else {
        digitalWrite(PIN_MOTOR_R_IN1, LOW);
        digitalWrite(PIN_MOTOR_R_IN2, LOW);
    }

    uint32_t dutyL = static_cast<uint32_t>(abs(left));
    uint32_t dutyR = static_cast<uint32_t>(abs(right));

    ledcWrite(PIN_MOTOR_L_PWM, dutyL);
    ledcWrite(PIN_MOTOR_R_PWM, dutyR);
}

void Esp32Motors::getTicks(int32_t &left, int32_t &right) {
    left = ticksL_;
    right = ticksR_;
}

void Esp32Motors::resetTicks() {
    ticksL_ = 0;
    ticksR_ = 0;
}

} // namespace esp32
} // namespace echomaze
