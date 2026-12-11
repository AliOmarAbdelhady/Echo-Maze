#ifndef ECHOMAZE_GYRO_BIAS_ESTIMATOR_H
#define ECHOMAZE_GYRO_BIAS_ESTIMATOR_H

#include <stdint.h>

namespace echomaze {
namespace core {

/**
 * Zero angular rate update (ZARU) for the yaw gyro.
 *
 * The boot calibration averages the gyro once and assumes the car is still. If the car is
 * handled during that second, the bias is wrong for the whole session (real car 2026-12-09:
 * a stationary car integrated +145 deg/s, so the heading spun a full turn every 2.5 s). The
 * MPU-6050's zero-rate output is specified at +-20 deg/s, so a bias that large is a
 * calibration error, not the chip.
 *
 * While the motors are off (DISARMED / FAULT) the true yaw rate is zero unless someone moves
 * the car by hand. Each full window of raw samples is accepted as the new bias only when it
 * is steady (standard deviation <= maxStdLsb): handling makes the rate fluctuate and is
 * rejected. Any motor activity discards the window.
 *
 * Refs: InvenSense PS-MPU-6000A-00 rev 3.4 (gyro ZRO tolerance, start-up time); INS
 * zero-angular-rate-update practice (stationary-gated bias averaging), e.g. arXiv:2301.01114.
 */
class GyroBiasEstimator {
public:
    GyroBiasEstimator(uint16_t windowSamples, float maxStdLsb)
        : window_(windowSamples < 2 ? 2 : windowSamples), maxVar_(maxStdLsb * maxStdLsb) {}

    /** Feed one raw sample. Returns true and sets biasOut when a steady window completes. */
    bool feed(int16_t rawGz, bool motorsOff, float &biasOut) {
        if (!motorsOff) {
            reset();
            return false;
        }
        const double v = static_cast<double>(rawGz);
        sum_ += v;
        sumSq_ += v * v;
        ++n_;
        if (n_ < window_) {
            return false;
        }
        const double mean = sum_ / n_;
        double var = sumSq_ / n_ - mean * mean;
        if (var < 0.0) var = 0.0;
        reset();
        if (var > static_cast<double>(maxVar_)) {
            return false;   // the car was moving (handled): keep the previous bias
        }
        biasOut = static_cast<float>(mean);
        return true;
    }

    void reset() {
        sum_ = 0.0;
        sumSq_ = 0.0;
        n_ = 0;
    }

private:
    uint16_t window_;
    float maxVar_;
    double sum_ = 0.0;
    double sumSq_ = 0.0;
    uint16_t n_ = 0;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_GYRO_BIAS_ESTIMATOR_H
