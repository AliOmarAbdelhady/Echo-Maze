#ifndef ECHOMAZE_CORE_HORN_H
#define ECHOMAZE_CORE_HORN_H

#include <stdint.h>
#include "hal/ibuzzer.h"
#include "robot_config.h"

namespace echomaze {
namespace core {

/**
 * Hold-to-sound horn (protocol v2.4 CMD_HORN). Like the CMD_WHEELS lease: every on=1 command sounds the
 * horn until its TTL ends; the client repeats it while the button is held and sends on=0 on release. A
 * lost release, a dead app or a dropped link therefore ends the sound within HORN_MAX_TTL_MS at most.
 * The horn is not motion: it works in every robot state (DISARMED and E-STOP included), like a car horn
 * with the engine off. Without a buzzer attached it does nothing and the capability is not advertised.
 */
class Horn {
public:
    void attach(IBuzzer *buzzer) {
        buzzer_ = buzzer;
        silence();
    }

    bool fitted() const { return buzzer_ != nullptr; }
    bool isOn() const { return on_; }

    /** on=true with ttlMs=0 means off. The TTL is clamped to 1..HORN_MAX_TTL_MS. */
    void command(bool on, uint16_t ttlMs, uint32_t nowMs) {
        if (!on || ttlMs == 0) {
            silence();
            return;
        }
        if (ttlMs > config::HORN_MAX_TTL_MS) ttlMs = config::HORN_MAX_TTL_MS;
        deadlineMs_ = nowMs + ttlMs;
        set(true);
    }

    /** Call every control tick: ends the sound when the lease runs out (wrap-safe). */
    void update(uint32_t nowMs) {
        if (on_ && static_cast<int32_t>(nowMs - deadlineMs_) >= 0) silence();
    }

    void silence() { set(false); }

private:
    void set(bool on) {
        on_ = on && buzzer_ != nullptr;
        if (buzzer_) buzzer_->setOn(on_);
    }

    IBuzzer *buzzer_ = nullptr;
    bool on_ = false;
    uint32_t deadlineMs_ = 0;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_CORE_HORN_H
