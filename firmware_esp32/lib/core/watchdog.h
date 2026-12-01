#ifndef ECHOMAZE_CORE_WATCHDOG_H
#define ECHOMAZE_CORE_WATCHDOG_H

#include <stdint.h>

namespace echomaze {
namespace core {

/**
 * Communication Link Watchdog:
 * Trips early enough to guarantee PWM reaches zero within 350 ms of host silence.
 */
class Watchdog {
public:
    static constexpr uint32_t TIMEOUT_MS = 200;

    Watchdog() : lastFeedMs_(0), enabled_(false) {}

    void start(uint32_t nowMs) {
        lastFeedMs_ = nowMs;
        enabled_ = true;
    }

    void stop() {
        enabled_ = false;
    }

    void feed(uint32_t nowMs) {
        lastFeedMs_ = nowMs;
    }

    bool isExpired(uint32_t nowMs) const {
        if (!enabled_) return false;
        return (nowMs - lastFeedMs_) >= TIMEOUT_MS;
    }

    uint32_t elapsed(uint32_t nowMs) const {
        return nowMs - lastFeedMs_;
    }

    bool isEnabled() const { return enabled_; }

private:
    uint32_t lastFeedMs_;
    bool enabled_;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_CORE_WATCHDOG_H
