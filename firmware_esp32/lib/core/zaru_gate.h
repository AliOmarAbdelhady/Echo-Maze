#ifndef ECHOMAZE_ZARU_GATE_H
#define ECHOMAZE_ZARU_GATE_H

#include <stdint.h>

namespace echomaze {
namespace core {

/**
 * Decides when the car is stationary enough for a zero angular rate update (ZARU) of the
 * yaw-gyro bias (GyroBiasEstimator).
 *
 * Until 2026-12-09 the bias was re-estimated only while DISARMED/FAULT. Once ARMED, any bias
 * left over (MPU-6050 zero-rate output drifts with temperature) integrated into the heading
 * for the whole run. Turns and FWD_CELL target absolute cardinals (ARM reference + k*90 deg),
 * so the integrated error became a physical heading error: on the real car the robot ended
 * up facing 90 deg away from the heading the brain and the web showed.
 *
 * ZARU applies whenever the vehicle is stationary, not only before arming (stationary-gated
 * bias update for land vehicles and mobile robots: arXiv:2301.01114 sec. on ZARU;
 * arXiv:2407.21676 ZAR measurement model). Stationary here means: motors disabled
 * (DISARMED/FAULT), or ARMED with no primitive running and both motor PWMs at zero for at
 * least settleMs (the drivetrain has stopped coasting). The estimator's own variance gate
 * still rejects any window in which the car rotates (e.g. pushed by hand).
 */
class ZaruGate {
public:
    explicit ZaruGate(uint32_t settleMs) : settleMs_(settleMs) {}

    /**
     * @param motorsEnabled    state is ARMED or RUNNING_PRIMITIVE
     * @param runningPrimitive state is RUNNING_PRIMITIVE
     * @param pwmZero          both motor PWMs (target and applied) are zero
     * @return true when a gyro sample may be fed to the bias estimator
     */
    bool stationary(bool motorsEnabled, bool runningPrimitive, bool pwmZero, uint32_t nowMs) {
        if (!motorsEnabled) {
            wasEnabled_ = false;
            return true;
        }
        if (!wasEnabled_) {
            // Just armed: start the settle period from here (the ARM itself may jostle the car).
            wasEnabled_ = true;
            lastMotionMs_ = nowMs;
        }
        if (runningPrimitive || !pwmZero) {
            lastMotionMs_ = nowMs;
            return false;
        }
        return static_cast<uint32_t>(nowMs - lastMotionMs_) >= settleMs_;
    }

private:
    uint32_t settleMs_;
    uint32_t lastMotionMs_ = 0;
    bool wasEnabled_ = false;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_ZARU_GATE_H
