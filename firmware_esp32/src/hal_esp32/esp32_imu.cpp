#include "esp32_imu.h"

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

    // Configure Gyro Full Scale Range: FS_SEL = 0 (+-250 deg/s -> 131 LSB/deg/s)
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1B); // GYRO_CONFIG register
    Wire.write(0x00);
    Wire.endTransmission();

    // Boot bias calibration: average 200 samples while robot is stationary
    Serial.println("[IMU] Calibrating gyro Z bias (keep robot still)...");
    float sumZ = 0.0f;
    int samples = 200;
    int16_t ax, ay, az, gx, gy, gz;

    for (int i = 0; i < samples; ++i) {
        if (readRawData(ax, ay, az, gx, gy, gz)) {
            sumZ += gz;
        }
        delay(5);
    }

    gyroZBias_ = sumZ / samples;
    Serial.printf("[IMU] Gyro Z bias: %.2f LSB\n", gyroZBias_);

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

void Esp32Imu::update(float dtSeconds) {
    if (!initialized_) return;

    int16_t ax, ay, az, gx, gy, gz;
    if (readRawData(ax, ay, az, gx, gy, gz)) {
        consecutiveFailures_ = 0;
        // Accel in milli-g (+-2g range -> 16384 LSB/g)
        accelX_ = static_cast<int16_t>((static_cast<int32_t>(ax) * 1000) / 16384);
        accelY_ = static_cast<int16_t>((static_cast<int32_t>(ay) * 1000) / 16384);

        // Gyro Z rate in 0.01 deg/s (131 LSB / (deg/s) -> 1 LSB = 1/131 deg/s = 100/131 cdeg/s)
        float rawZ = static_cast<float>(gz) - gyroZBias_;
        float rateDps = rawZ / 131.0f;
        gyroZ_ = static_cast<int16_t>(rateDps * 100.0f);

        // Integrate yaw in degrees
        integratedYaw_ += rateDps * dtSeconds;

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
