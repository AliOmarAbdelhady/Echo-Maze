#ifndef ECHOMAZE_HAL_IRANGE_H
#define ECHOMAZE_HAL_IRANGE_H

#include <stdint.h>

namespace echomaze {
namespace core {

class IRange {
public:
    virtual ~IRange() = default;

    /**
     * Retrieve front HC-SR04 sonar measurement in millimeters.
     * valid is true if within operational bounds [20 mm, 4000 mm] and fresh.
     */
    virtual void getFrontSonar(int16_t &rangeMm, bool &valid) = 0;

    /**
     * Retrieve left HC-SR04 sonar measurement in millimeters.
     */
    virtual void getLeftSonar(int16_t &rangeMm, bool &valid) = 0;

    /**
     * Retrieve right HC-SR04 sonar measurement in millimeters.
     */
    virtual void getRightSonar(int16_t &rangeMm, bool &valid) = 0;

    /**
     * Generation counter for the front sonar measurement. Incremented whenever
     * a genuine new hardware/simulation measurement cycle produces a reading.
     */
    virtual uint32_t getFrontSampleGeneration() const { return 0; }

    /**
     * Hardware timestamp (milliseconds) when the front sonar reading was captured.
     */
    virtual uint32_t getFrontSampleTimestampMs() const { return 0; }

    /**
     * While true the sensor scheduler fires the FRONT sonar every other slot (F L F R) so a
     * forward move sees a new front sample at least every 2 slots instead of every 3. Side
     * readings update at half rate meanwhile; CELL_OBS (taken at rest) runs with it false.
     * Simulation HALs whose sensor cadence is owned elsewhere ignore it.
     */
    virtual void setFrontPriority(bool /*priority*/) {}

    /**
     * While true the sensor scheduler fires ONLY the front sonar (F F F F): used while the robot stands still
     * measuring the wall (FWD_CELL align phase), where the side sonars are not needed and the front period drops to
     * one slot. Takes precedence over setFrontPriority. Simulation HALs whose cadence is owned elsewhere ignore it.
     */
    virtual void setFrontOnly(bool /*frontOnly*/) {}

    /**
     * Legacy / helper method for side ranges.
     */
    virtual void getSideIr(uint16_t &left, uint16_t &right) {
        int16_t lMm = 0, rMm = 0;
        bool lVal = false, rVal = false;
        getLeftSonar(lMm, lVal);
        getRightSonar(rMm, rVal);
        left = lVal ? static_cast<uint16_t>(lMm) : 0xFFFF;
        right = rVal ? static_cast<uint16_t>(rMm) : 0xFFFF;
    }
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_HAL_IRANGE_H
