#ifndef ECHOMAZE_GYRO_INTEGRATOR_H
#define ECHOMAZE_GYRO_INTEGRATOR_H

#include <stdint.h>

namespace echomaze {
namespace core {

/**
 * Time step for integrating the yaw gyro: the measured time since the previous successful read, not the nominal
 * 10 ms. With a fixed step, every delayed or skipped control cycle silently dropped its share of the rotation and the
 * car over-turned by that much. The first read (no previous time) uses the nominal step; a non-positive gap (clock
 * not advanced) adds nothing; a gap above maxDtS is clamped (the loop stalled, a rate sample cannot stand for it).
 */
inline float gyroIntegrationDt(int64_t nowUs, int64_t lastUs, bool haveLast, float nominalDtS, float maxDtS) {
    if (!haveLast) return nominalDtS;
    const int64_t gapUs = nowUs - lastUs;
    if (gapUs <= 0) return 0.0f;
    const float dt = static_cast<float>(gapUs) * 1e-6f;
    return dt > maxDtS ? maxDtS : dt;
}

/** True when a raw gyro word is at (or within margin of) int16 full scale: the true rate may be higher. */
inline bool gyroRawClipped(int16_t raw, int16_t clipRaw) {
    return raw >= clipRaw || raw <= -clipRaw;
}

/**
 * Rate in deg/s -> the int16 0.01 deg/s word that IImu::getGyroZ() returns, saturated. The real car pivots at
 * ~325 deg/s (2026-12-09 turn test) and int16 centi-degrees end at 327.67 deg/s: a plain cast wrapped a slightly faster
 * pivot to a large NEGATIVE rate, which the turn rate loop reads as "turning the wrong way" and answers with more PWM.
 */
inline int16_t gyroRateToCdegS(float rateDps) {
    const float c = rateDps * 100.0f;
    if (c >= 32767.0f) return 32767;
    if (c <= -32767.0f) return -32767;
    return static_cast<int16_t>(c);
}

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_GYRO_INTEGRATOR_H
