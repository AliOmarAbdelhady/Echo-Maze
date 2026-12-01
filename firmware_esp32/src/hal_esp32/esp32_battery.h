#ifndef ECHOMAZE_ESP32_BATTERY_H
#define ECHOMAZE_ESP32_BATTERY_H

#include <Arduino.h>
#include "esp_adc_cal.h"
#include "core/hal/ibattery.h"
#include "pins.h"

namespace echomaze {
namespace esp32 {

class Esp32Battery : public core::IBattery {
public:
    Esp32Battery();

    void begin();

    /**
     * Reads calibrated pack voltage in millivolts.
     */
    uint16_t getBatteryMv() override;

private:
    esp_adc_cal_characteristics_t adcChars_;
    bool calibrated_;
    uint16_t lastMv_;
};

} // namespace esp32
} // namespace echomaze

#endif // ECHOMAZE_ESP32_BATTERY_H
