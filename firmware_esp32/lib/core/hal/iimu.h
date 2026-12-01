#ifndef ECHOMAZE_HAL_IIMU_H
#define ECHOMAZE_HAL_IIMU_H

#include <stdint.h>

namespace echomaze {
namespace core {

class IImu {
public:
    virtual ~IImu() = default;

    /**
     * Current yaw heading in centidegrees (100 * deg, e.g. 9000 = 90.00 deg).
     * Range typically wrapped to [-18000, 18000] or integrated continuously.
     */
    virtual int16_t getHeadingCdeg() = 0;

    /**
     * Angular velocity around Z axis (yaw rate) in centidegrees per second (0.01 deg/s).
     */
    virtual int16_t getGyroZ() = 0;

    /**
     * Linear acceleration in X and Y axes in milli-g (1/1000 g).
     */
    virtual void getAccel(int16_t &ax, int16_t &ay) = 0;

    /**
     * Zero the integrated heading accumulator.
     */
    virtual void resetHeading() = 0;

    /**
     * Optional manual yaw injection for simulation or heading reset to target.
     */
    virtual void setHeadingCdeg(int16_t headingCdeg) { (void)headingCdeg; }

    /**
     * IMU health check. Returns false if consecutive hardware communication
     * failures reach 5 cycles (50 ms at 100 Hz).
     */
    virtual bool isHealthy() const { return true; }

    /**
     * Number of consecutive hardware update failures.
     */
    virtual uint32_t getConsecutiveFailures() const { return 0; }
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_HAL_IIMU_H
