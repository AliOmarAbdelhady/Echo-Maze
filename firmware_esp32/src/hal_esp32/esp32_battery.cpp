#include "esp32_battery.h"

namespace echomaze {
namespace esp32 {

Esp32Battery::Esp32Battery() : calibrated_(false), lastMv_(7400) {}

void Esp32Battery::begin() {
    pinMode(PIN_BATTERY_SENSE, INPUT);

    // Characterize ADC1 Channel 3 (GPIO 39) with 11/12 dB attenuation and 12-bit resolution
    esp_adc_cal_value_t valType = esp_adc_cal_characterize(
        ADC_UNIT_1,
        ADC_ATTEN_DB_12,
        ADC_WIDTH_BIT_12,
        1100, // Default Vref = 1100 mV
        &adcChars_
    );

    calibrated_ = (valType != ESP_ADC_CAL_VAL_NOT_SUPPORTED);
    Serial.printf("[Battery] ADC Characterization status: %d (calibrated=%d)\n", valType, calibrated_);
}

uint16_t Esp32Battery::getBatteryMv() {
    uint32_t rawSum = 0;
    const int numSamples = 16;
    for (int i = 0; i < numSamples; ++i) {
        rawSum += analogRead(PIN_BATTERY_SENSE);
    }
    uint32_t rawAvg = rawSum / numSamples;

    if (rawAvg == 0) {
        return lastMv_; // Retain last reading if battery sense is unpowered
    }

    uint32_t pinMv = 0;
    if (calibrated_) {
        pinMv = esp_adc_cal_raw_to_voltage(rawAvg, &adcChars_);
    } else {
        // Fallback linear scaling for 3.3V reference at 12-bit
        pinMv = (rawAvg * 3300) / 4095;
    }

    // Nominal transfer formula for 100k / 33k voltage divider:
    // V_pack = V_pin * (100k + 33k) / 33k = V_pin * 133 / 33 ~= V_pin * 4.0303
    uint32_t packMv = (pinMv * 133) / 33;
    lastMv_ = static_cast<uint16_t>(packMv);
    return lastMv_;
}

} // namespace esp32
} // namespace echomaze
