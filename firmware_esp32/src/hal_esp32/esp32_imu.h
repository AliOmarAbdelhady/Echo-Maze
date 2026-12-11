#ifndef ECHOMAZE_ESP32_IMU_H
#define ECHOMAZE_ESP32_IMU_H

#include <Arduino.h>
#include <Wire.h>
#include "core/hal/iimu.h"
#include "core/gyro_bias_estimator.h"
#include "robot_config.h"
#include "pins.h"

namespace echomaze {
namespace esp32 {

class Esp32Imu : public core::IImu {
public:
    static constexpr uint8_t MPU6050_ADDR = 0x68;

    Esp32Imu();

    /**
     * Initializes I2C, wakes up MPU6050, and conducts 200-sample stationary bias calibration.
     */
    bool begin();

    /**
     * Updates gyro reading and integrates yaw heading.
     * @param dtSeconds Elapsed time since last call in seconds.
     * @param motorsOff True while the robot cannot be driving (DISARMED / FAULT): the gyro
     *        bias is then re-estimated from steady windows (zero angular rate update).
     */
    void update(float dtSeconds, bool motorsOff = false);
    float getGyroZBiasLsb() const { return gyroZBias_; }

    int16_t getHeadingCdeg() override { return headingCdeg_; }
    int16_t getGyroZ() override { return gyroZ_; }
    void getAccel(int16_t &ax, int16_t &ay) override { ax = accelX_; ay = accelY_; }
    void resetHeading() override { headingCdeg_ = 0; integratedYaw_ = 0.0f; }
    void setHeadingCdeg(int16_t cdeg) override {
        headingCdeg_ = cdeg;
        integratedYaw_ = static_cast<float>(cdeg) / 100.0f;
    }

    bool isHealthy() const override { return initialized_ && (consecutiveFailures_ < 5); }
    uint32_t getConsecutiveFailures() const override { return consecutiveFailures_; }

private:
    bool readRawData(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz);

    int16_t headingCdeg_;
    int16_t gyroZ_;
    int16_t accelX_;
    int16_t accelY_;

    float gyroZBias_;
    core::GyroBiasEstimator zaru_{config::GYRO_ZARU_WINDOW_SAMPLES, config::GYRO_ZARU_MAX_STD_LSB};
    float lastLoggedBias_ = 0.0f;
    float integratedYaw_;
    int64_t lastReadUs_ = 0;          // time of the previous successful gyro read (measured-dt integration)
    bool haveLastRead_ = false;
    uint32_t clippedSamples_ = 0;     // gyro Z samples at full scale since boot
    bool initialized_;
    uint32_t consecutiveFailures_;
};

} // namespace esp32
} // namespace echomaze

#endif // ECHOMAZE_ESP32_IMU_H
