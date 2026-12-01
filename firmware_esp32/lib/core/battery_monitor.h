#ifndef ECHOMAZE_CORE_BATTERY_MONITOR_H
#define ECHOMAZE_CORE_BATTERY_MONITOR_H

#include <stdint.h>

namespace echomaze {
namespace core {

/**
 * Battery Monitor with hysteresis:
 * - Warning threshold: 7.2V (7200 mV)
 * - Cutoff threshold:  7.0V (7000 mV)
 * - Recovery threshold: 7.2V (7200 mV) to exit cutoff state.
 */
class BatteryMonitor {
public:
    static constexpr uint16_t WARN_THRESHOLD_MV     = 7200;
    static constexpr uint16_t CUTOFF_THRESHOLD_MV   = 7000;
    static constexpr uint16_t RECOVERY_THRESHOLD_MV = 7200;

    BatteryMonitor() : currentMv_(7400), warning_(false), cutoff_(false) {}

    void update(uint16_t mv) {
        currentMv_ = mv;
        if (mv <= CUTOFF_THRESHOLD_MV) {
            cutoff_ = true;
            warning_ = true;
        } else if (mv <= WARN_THRESHOLD_MV) {
            warning_ = true;
            if (cutoff_ && mv >= RECOVERY_THRESHOLD_MV) {
                cutoff_ = false;
            }
        } else {
            warning_ = false;
            if (mv >= RECOVERY_THRESHOLD_MV) {
                cutoff_ = false;
            }
        }
    }

    bool isWarning() const { return warning_; }
    bool isCutoff() const { return cutoff_; }
    uint16_t getVoltageMv() const { return currentMv_; }

    void reset(uint16_t initialMv = 7400) {
        currentMv_ = initialMv;
        warning_ = (initialMv <= WARN_THRESHOLD_MV);
        cutoff_ = (initialMv <= CUTOFF_THRESHOLD_MV);
    }

private:
    uint16_t currentMv_;
    bool warning_;
    bool cutoff_;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_CORE_BATTERY_MONITOR_H
