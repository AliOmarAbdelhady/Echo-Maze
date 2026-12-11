#include "esp32_imu.h"
#include "core/gyro_integrator.h"
#include "core/gyro_scale.h"
#include <esp_timer.h>
#include "robot_config.h"

namespace echomaze {
namespace esp32 {

Esp32Imu::Esp32Imu()
    : headingCdeg_(0),
      gyroZ_(0),
      accelX_(0),
      accelY_(0),
      gyroZBias_(0.0f),
      integratedYaw_(0.0f),
      initialized_(false),
      consecutiveFailures_(0) {}

bool Esp32Imu::begin() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000); // 400 kHz Fast-Mode

    // Wake up MPU-6050 (PWR_MGMT_1 = 0x00)
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B); // PWR_MGMT_1 register
    Wire.write(0x00); // Wake up
    if (Wire.endTransmission() != 0) {
        Serial.println("[IMU] Failed to communicate with MPU-6050 at 0x68");
        return false;
    }

    // Gyro full scale: GYRO_CONFIG (0x1B) FS_SEL bits 4:3 (robot_config.h GYRO_FS_SEL / GYRO_LSB_PER_DPS)
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1B); // GYRO_CONFIG register
    Wire.write(static_cast<uint8_t>((config::GYRO_FS_SEL & 0x03) << 3));
    Wire.endTransmission();

    // Boot bias calibration: average 200 samples while robot is stationary
    Serial.println("[IMU] Calibrating gyro Z bias (keep robot still)...");
    delay(config::GYRO_BOOT_SETTLE_MS);   // gyro start-up: early samples are not valid yet
    float sumZ = 0.0f;
    int valid = 0;
    const int samples = 200;
    int16_t ax, ay, az, gx, gy, gz;

    for (int i = 0; i < samples; ++i) {
        if (readRawData(ax, ay, az, gx, gy, gz)) {
            sumZ += gz;
            ++valid;
        }
        delay(5);
    }

    // Average over the reads that succeeded (failed reads used to pull the bias toward 0).
    // A wrong boot bias (car handled while booting) is corrected later by the ZARU in update().
    gyroZBias_ = valid > 0 ? sumZ / valid : 0.0f;
    lastLoggedBias_ = gyroZBias_;
    Serial.printf("[IMU] Gyro Z bias: %.2f LSB (%.2f deg/s, FS_SEL=%u)\n", gyroZBias_,
                  gyroZBias_ / config::GYRO_LSB_PER_DPS, static_cast<unsigned>(config::GYRO_FS_SEL));

    integratedYaw_ = 0.0f;
    headingCdeg_ = 0;
    initialized_ = true;
    return true;
}

bool Esp32Imu::readRawData(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3B); // ACCEL_XOUT_H register
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom(static_cast<uint8_t>(MPU6050_ADDR), static_cast<size_t>(14)) != 14) {
        return false;
    }

    ax = (Wire.read() << 8) | Wire.read();
    ay = (Wire.read() << 8) | Wire.read();
    az = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read(); // Skip temperature
    gx = (Wire.read() << 8) | Wire.read();
    gy = (Wire.read() << 8) | Wire.read();
    gz = (Wire.read() << 8) | Wire.read();
    return true;
}

void Esp32Imu::update(float dtSeconds, bool motorsOff) {
    if (!initialized_) return;

    int16_t ax, ay, az, gx, gy, gz;
    if (readRawData(ax, ay, az, gx, gy, gz)) {
        consecutiveFailures_ = 0;
        const int64_t nowUs = esp_timer_get_time();
        const float dt = core::gyroIntegrationDt(nowUs, lastReadUs_, haveLastRead_, dtSeconds, config::GYRO_MAX_DT_S);
        lastReadUs_ = nowUs;
        haveLastRead_ = true;
        if (core::gyroRawClipped(gz, config::GYRO_CLIP_RAW)) {
            ++clippedSamples_;
            if (clippedSamples_ == 1 || (clippedSamples_ % 100) == 0) {
                Serial.printf("[IMU] WARNING gyro Z at full scale (raw %d, %lu clipped samples): rotation under-counted\n",
                              gz, static_cast<unsigned long>(clippedSamples_));
            }
        }
        float newBias = 0.0f;
        if (zaru_.feed(gz, motorsOff, newBias)) {
            gyroZBias_ = newBias;
            const float changeDps = (newBias - lastLoggedBias_) / config::GYRO_LSB_PER_DPS;
            if (changeDps > 0.5f || changeDps < -0.5f) {
                Serial.printf("[IMU] Gyro Z bias re-estimated while still: %.1f LSB (%.2f deg/s change)\n",
                              newBias, changeDps);
                lastLoggedBias_ = newBias;
            }
        }
        // Accel in milli-g (+-2g range -> 16384 LSB/g)
        accelX_ = static_cast<int16_t>((static_cast<int32_t>(ax) * 1000) / 16384);
        accelY_ = static_cast<int16_t>((static_cast<int32_t>(ay) * 1000) / 16384);

        // Gyro Z rate in deg/s: nominal 131 LSB/(deg/s) times the measured per-unit scale correction.
        float rawZ = static_cast<float>(gz) - gyroZBias_;
        float rateDps = core::gyroRateDps(rawZ, config::GYRO_LSB_PER_DPS, config::GYRO_SCALE_CORRECTION);
        gyroZ_ = core::gyroRateToCdegS(rateDps);   // saturating: a fast pivot must not wrap negative

        // Integrate yaw in degrees
        integratedYaw_ += rateDps * dt;

        // Wrap to [-180, 180] degrees
        while (integratedYaw_ > 180.0f)  integratedYaw_ -= 360.0f;
        while (integratedYaw_ < -180.0f) integratedYaw_ += 360.0f;

        headingCdeg_ = static_cast<int16_t>(integratedYaw_ * 100.0f);
    } else {
        consecutiveFailures_++;
    }
}

} // namespace esp32
} // namespace echomaze
