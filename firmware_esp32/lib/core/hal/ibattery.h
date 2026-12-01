#ifndef ECHOMAZE_HAL_IBATTERY_H
#define ECHOMAZE_HAL_IBATTERY_H

#include <stdint.h>

namespace echomaze {
namespace core {

class IBattery {
public:
    virtual ~IBattery() = default;

    /**
     * Measure current battery voltage in millivolts (e.g. 7400 = 7.4V).
     */
    virtual uint16_t getBatteryMv() = 0;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_HAL_IBATTERY_H
