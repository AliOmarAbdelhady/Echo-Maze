#ifndef ECHOMAZE_CORE_SONAR_CALIBRATION_H
#define ECHOMAZE_CORE_SONAR_CALIBRATION_H

#include <cmath>
#include <cstdint>
#include <limits>

namespace echomaze {
namespace core {

struct SonarCalibration {
    float scale;
    float offsetMm;
};

// Correct systematic error before median/Kalman filtering. The measured-to-
// reference linear model follows NIST calibration guidance and published
// HC-SR04 calibration practice:
// https://www.itl.nist.gov/div898/handbook/mpc/section3/mpc366.htm
// https://journal2.uad.ac.id/index.php/biste/article/download/5761/5311
inline int16_t calibrateSonarMm(int16_t rawMm, const SonarCalibration &calibration) {
    const long corrected = std::lround(
        calibration.scale * static_cast<float>(rawMm) + calibration.offsetMm);
    if (corrected < std::numeric_limits<int16_t>::min()) {
        return std::numeric_limits<int16_t>::min();
    }
    if (corrected > std::numeric_limits<int16_t>::max()) {
        return std::numeric_limits<int16_t>::max();
    }
    return static_cast<int16_t>(corrected);
}

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_CORE_SONAR_CALIBRATION_H
