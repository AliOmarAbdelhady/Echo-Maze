#ifndef ECHOMAZE_HAL_IMOTOR_H
#define ECHOMAZE_HAL_IMOTOR_H

#include <stdint.h>

namespace echomaze {
namespace core {

class IMotor {
public:
    virtual ~IMotor() = default;

    /**
     * Set motor PWM outputs (-255 .. 255).
     * Negative values indicate reverse motion.
     */
    virtual void setPwm(int16_t left, int16_t right) = 0;

    /**
     * Stop all motor outputs immediately (PWM = 0).
     */
    virtual void stop() = 0;

    /**
     * Emergency actuator cut: Immediately zero PWM hardware registers/state and
     * engage an atomic safety latch to prevent any concurrent or subsequent nonzero writes.
     */
    virtual void emergencyStop() {
        stop();
    }

    /**
     * Clear the emergency safety latch, permitting normal PWM commands after arming.
     */
    virtual void clearEmergencyStop() {}

    /**
     * True if the emergency safety latch is currently engaged.
     */
    virtual bool isEmergencyStopped() const { return false; }

    /**
     * Retrieve net accumulated wheel encoder ticks.
     */
    virtual void getTicks(int32_t &left, int32_t &right) = 0;

    /**
     * Reset encoder tick accumulators.
     */
    virtual void resetTicks() = 0;

    /**
     * Capability flag: true if physical wheel encoders are present and functional.
     */
    virtual bool hasEncoders() const = 0;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_HAL_IMOTOR_H
