#ifndef ECHOMAZE_ESP32_BUZZER_H
#define ECHOMAZE_ESP32_BUZZER_H

#include <Arduino.h>
#include "core/hal/ibuzzer.h"
#include "pins.h"

namespace echomaze {
namespace esp32 {

/**
 * Horn: 5 V ACTIVE buzzer on the 5 V rail, switched low-side by an NPN transistor whose base is driven from
 * PIN_BUZZER through 1k (10k base pull-down keeps it silent while the pin floats during boot).
 * HIGH = sound. The buzzer needs 4-8 V / ~30 mA, more than a 3.3 V GPIO can give (hardware/wiring.json v3.1.0).
 */
class Esp32Buzzer : public core::IBuzzer {
public:
    void begin() {
        digitalWrite(PIN_BUZZER, LOW);   // latch LOW before the pin becomes an output: no chirp at boot
        pinMode(PIN_BUZZER, OUTPUT);
        digitalWrite(PIN_BUZZER, LOW);
    }

    void setOn(bool on) override { digitalWrite(PIN_BUZZER, on ? HIGH : LOW); }
};

} // namespace esp32
} // namespace echomaze

#endif // ECHOMAZE_ESP32_BUZZER_H
