#ifndef ECHOMAZE_HAL_ICLOCK_H
#define ECHOMAZE_HAL_ICLOCK_H

#include <stdint.h>

namespace echomaze {
namespace core {

class IClock {
public:
    virtual ~IClock() = default;

    /**
     * Monotonic system time in milliseconds.
     */
    virtual uint32_t millis() = 0;

    /**
     * Monotonic system time in microseconds.
     */
    virtual uint32_t micros() = 0;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_HAL_ICLOCK_H
