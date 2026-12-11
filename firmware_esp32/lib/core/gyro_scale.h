#ifndef ECHOMAZE_GYRO_SCALE_H
#define ECHOMAZE_GYRO_SCALE_H

namespace echomaze {
namespace core {

/**
 * Yaw-gyro scale. The MPU-6050 nominal sensitivity at FS_SEL=0 is 131 LSB/(deg/s) with a
 * -3..+3 % tolerance at 25 C and +-2 % variation over temperature (InvenSense
 * PS-MPU-6000A-00 rev 3.4, section 6.1); a tilted mount also reads yaw low (cos of the tilt).
 * Turns target absolute cardinals, so a scale error grows with the net rotation since ARM
 * (3 % = 11 deg after one full turn). The per-unit correction is measured by rotating the
 * car exactly N full turns and comparing (tools/calibrate_gyro_scale.py).
 */
inline float gyroRateDps(float rawMinusBiasLsb, float lsbPerDps, float scaleCorrection) {
    return rawMinusBiasLsb / lsbPerDps * scaleCorrection;
}

/** Correction that makes a measured rotation read the true one (true / measured). */
inline float gyroScaleCorrection(float trueDeg, float measuredDeg) {
    return measuredDeg != 0.0f ? trueDeg / measuredDeg : 1.0f;
}

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_GYRO_SCALE_H
