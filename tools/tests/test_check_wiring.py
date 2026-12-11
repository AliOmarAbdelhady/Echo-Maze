#!/usr/bin/env python3
"""
Unit and integration tests for tools/check_wiring.py.

Validates all 13 electrical rules against both positive (passing) and
negative (failing) test fixtures, and against the live hardware/wiring.json.
"""

import copy
import json
import sys
import unittest
from pathlib import Path

# Add project root to sys.path so test can run directly
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from tools.check_wiring import (
    check_rule_01_common_gpio,
    check_rule_02_forbidden_pins,
    check_rule_03_input_only_pins,
    check_rule_04_no_motor_on_gpio14,
    check_rule_05_no_analog_on_adc2,
    check_rule_06_no_duplicate_pins,
    check_rule_07_max_voltage_and_dividers,
    check_rule_08_component_power_and_ground,
    check_rule_09_all_gnds_connected,
    check_rule_10_l298n_enable_jumpers,
    check_rule_11_l298n_5v_regulator_isolation,
    check_rule_12_battery_voltage_limits,
    check_rule_13_firmware_pins_match_connections,
    detect_dropped_or_ambiguous_data,
    run_all_checks,
)


class TestCheckWiringRules(unittest.TestCase):

    def setUp(self):
        # Minimal valid baseline fixture that satisfies all rules
        self.valid_data = {
            "components": [
                {
                    "id": "esp32",
                    "pins": [
                        {"name": "VIN", "function": "power_in", "voltage": 5.0},
                        {"name": "GND", "function": "ground", "voltage": 0.0},
                        {"name": "GPIO18", "function": "pwm_out", "voltage": 3.3},
                        {"name": "GPIO34", "function": "gpio_in", "voltage": 3.3},
                        {"name": "GPIO39", "function": "adc_in", "voltage": 2.08},
                    ]
                },
                {
                    "id": "l298n_left",
                    "jumper_5v_enable": "INSTALLED",
                    "jumper_ena": "REMOVED",
                    "jumper_enb": "REMOVED",
                    "pins": [
                        {"name": "12V", "function": "motor_power_in", "voltage": 7.4},
                        {"name": "GND", "function": "ground", "voltage": 0.0},
                        {"name": "5V", "function": "logic_power_out", "voltage": 5.0},
                        {"name": "ENA", "function": "pwm_in", "voltage": 3.3},
                    ]
                },
                {
                    "id": "l298n_right",
                    "jumper_5v_enable": "INSTALLED",
                    "jumper_ena": "REMOVED",
                    "jumper_enb": "REMOVED",
                    "pins": [
                        {"name": "12V", "function": "motor_power_in", "voltage": 7.4},
                        {"name": "GND", "function": "ground", "voltage": 0.0},
                        {"name": "5V", "function": "unconnected", "voltage": 5.0},
                    ]
                },
                {
                    "id": "imu",
                    "pins": [
                        {"name": "VCC", "function": "power_in", "voltage": 5.0},
                        {"name": "GND", "function": "ground", "voltage": 0.0},
                        {"name": "SDA", "function": "i2c_sda", "voltage": 3.3},
                        {"name": "SCL", "function": "i2c_scl", "voltage": 3.3},
                    ]
                },
                {
                    "id": "ir_sensors",
                    "pins": [
                        {"name": "VCC", "function": "power_in", "voltage": 3.3},
                        {"name": "GND", "function": "ground", "voltage": 0.0},
                    ]
                },
                {
                    "id": "sonar_front",
                    "pins": [
                        {"name": "VCC", "function": "power_in", "voltage": 5.0},
                        {"name": "GND", "function": "ground", "voltage": 0.0},
                    ]
                },
                {
                    "id": "battery_pack",
                    "max_voltage": 8.4,
                    "nominal_voltage": 7.4,
                    "cutoff_voltage": 7.0,
                }
            ],
            "passives_and_alternatives": {
                "hc_sr04_echo_divider": {
                    "primary_choice": {
                        "r_top": "2.0k Ohm",
                        "r_bottom": "3.3k Ohm",
                        "output_voltage": "3.11V"
                    }
                },
                "battery_sense_divider": {
                    "primary_choice": {
                        "r_top": "100.0k Ohm",
                        "r_bottom": "33.0k Ohm",
                    }
                }
            },
            "connections": [
                {"from": "battery_pack:B+", "to": "l298n_left:12V", "signal": "VBAT_RAW"},
                {"from": "battery_pack:B+", "to": "l298n_right:12V", "signal": "VBAT_RAW"},
                {"from": "battery_pack:B-", "to": "l298n_left:GND", "signal": "GND"},
                {"from": "l298n_left:GND", "to": "l298n_right:GND", "signal": "GND"},
                {"from": "l298n_left:GND", "to": "esp32:GND", "signal": "GND"},
                {"from": "esp32:GND", "to": "sonar_front:GND", "signal": "GND"},
                {"from": "esp32:GND", "to": "imu:GND", "signal": "GND"},
                {"from": "esp32:GND", "to": "ir_left:GND", "signal": "GND"},
                {"from": "esp32:GND", "to": "ir_right:GND", "signal": "GND"},
                {"from": "l298n_left:5V", "to": "esp32:VIN", "signal": "5V_LOGIC"},
                {"from": "l298n_left:5V", "to": "sonar_front:VCC", "signal": "5V_LOGIC"},
                {"from": "l298n_left:5V", "to": "imu:VCC", "signal": "5V_LOGIC"},
                {"from": "esp32:3V3", "to": "ir_left:VCC", "signal": "3V3_MCU"},
                {"from": "esp32:3V3", "to": "ir_right:VCC", "signal": "3V3_MCU"},
                {"from": "esp32:GPIO18", "to": "l298n_left:ENA", "signal": "PWM_LF"},
                {"from": "sonar_front:ECHO", "to": "esp32:GPIO34", "signal": "ECHO"},
                {"from": "battery_pack:B+", "to": "esp32:GPIO39", "signal": "VBAT_ADC"},
            ],
            "firmware_pins": {
                "PIN_MOTOR_LF_PWM": 18,
                "PIN_SONAR_FRONT_ECHO": 34,
                "PIN_BATTERY_SENSE": 39,
            }
        }

    def test_rule_01_common_gpio(self):
        # Baseline valid
        res = check_rule_01_common_gpio(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: using GPIO 6 (SPI flash, not exposed on DOIT 30-pin)
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["firmware_pins"]["PIN_BAD"] = 6
        res_bad = check_rule_01_common_gpio(bad_data)
        self.assertEqual(res_bad.status, "FAIL")
        self.assertTrue(any("GPIO6" in d for d in res_bad.details))

    def test_rule_02_forbidden_pins(self):
        # Baseline valid
        res = check_rule_02_forbidden_pins(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative 1: Strapping pin GPIO 2
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["firmware_pins"]["PIN_MOTOR_BAD"] = 2
        res_bad = check_rule_02_forbidden_pins(bad_data)
        self.assertEqual(res_bad.status, "FAIL")
        self.assertTrue(any("STRAPPING" in d for d in res_bad.details))

        # Negative 2: UART0 pin GPIO 1
        bad_data2 = copy.deepcopy(self.valid_data)
        bad_data2["connections"].append({"from": "esp32:GPIO1", "to": "l298n_left:IN1", "signal": "DIR"})
        res_bad2 = check_rule_02_forbidden_pins(bad_data2)
        self.assertEqual(res_bad2.status, "FAIL")
        self.assertTrue(any("UART0" in d for d in res_bad2.details))

    def test_rule_03_input_only_pins(self):
        # Baseline valid
        res = check_rule_03_input_only_pins(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: Configuring GPIO 34 as pwm_out
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["components"][0]["pins"][3]["function"] = "pwm_out"
        res_bad = check_rule_03_input_only_pins(bad_data)
        self.assertEqual(res_bad.status, "FAIL")

    def test_rule_04_no_motor_on_gpio14(self):
        # Baseline valid
        res = check_rule_04_no_motor_on_gpio14(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: assigning motor PWM to GPIO 14
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["firmware_pins"]["PIN_MOTOR_LF_PWM"] = 14
        res_bad = check_rule_04_no_motor_on_gpio14(bad_data)
        self.assertEqual(res_bad.status, "FAIL")

    def test_rule_05_no_analog_on_adc2(self):
        # Baseline valid (uses ADC1 GPIO 39)
        res = check_rule_05_no_analog_on_adc2(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: declaring analog read on ADC2 channel GPIO 25
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["components"][0]["pins"].append({"name": "GPIO25", "function": "adc_in"})
        res_bad = check_rule_05_no_analog_on_adc2(bad_data)
        self.assertEqual(res_bad.status, "FAIL")

    def test_rule_06_no_duplicate_pins(self):
        # Baseline valid
        res = check_rule_06_no_duplicate_pins(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: duplicate assignment of GPIO 18 to two distinct signals
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["connections"].append({"from": "esp32:GPIO18", "to": "sonar_front:TRIG", "signal": "SONAR_TRIG"})
        res_bad = check_rule_06_no_duplicate_pins(bad_data)
        self.assertEqual(res_bad.status, "FAIL")

    def test_rule_07_max_voltage_and_dividers(self):
        # Baseline valid (2k / 3.3k divider gives 3.11V <= 3.3V)
        res = check_rule_07_max_voltage_and_dividers(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Warning case: 1k / 2k divider yields 3.333V (between 3.30V and 3.60V) -> WARN, not FAIL
        warn_data = copy.deepcopy(self.valid_data)
        warn_data["passives_and_alternatives"]["hc_sr04_echo_divider"]["primary_choice"]["r_top"] = "1.0k Ohm"
        warn_data["passives_and_alternatives"]["hc_sr04_echo_divider"]["primary_choice"]["r_bottom"] = "2.0k Ohm"
        res_warn = check_rule_07_max_voltage_and_dividers(warn_data)
        self.assertEqual(res_warn.status, "WARN")
        self.assertTrue(any("3.333V" in d for d in res_warn.details))
        self.assertTrue(any("exceeds nominal 3.30V" in d for d in res_warn.details))

        # Failure case: divider yielding > 3.60V (e.g., 500 Ohm / 2.0k Ohm yields 4.0V) -> FAIL
        fail_data = copy.deepcopy(self.valid_data)
        fail_data["passives_and_alternatives"]["hc_sr04_echo_divider"]["primary_choice"]["r_top"] = "500 Ohm"
        fail_data["passives_and_alternatives"]["hc_sr04_echo_divider"]["primary_choice"]["r_bottom"] = "2.0k Ohm"
        res_fail = check_rule_07_max_voltage_and_dividers(fail_data)
        self.assertEqual(res_fail.status, "FAIL")
        self.assertTrue(any("EXCEEDS Absolute Maximum Rating" in d for d in res_fail.details))

    def test_rule_08_component_power_and_ground(self):
        # Baseline valid
        res = check_rule_08_component_power_and_ground(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: unpowered sensor
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["connections"] = [c for c in bad_data["connections"] if c.get("to") != "sonar_front:VCC"]
        res_bad = check_rule_08_component_power_and_ground(bad_data)
        self.assertEqual(res_bad.status, "FAIL")

    def test_rule_08_discrete_parts_need_no_supply_pin(self):
        # The horn buzzer / NPN / diode have no VCC+GND pair: marked "discrete" they pass, unmarked they fail.
        data = copy.deepcopy(self.valid_data)
        data["components"].append({"id": "q_horn", "discrete": True, "pins": [{"name": "E"}, {"name": "B"}, {"name": "C"}]})
        self.assertEqual(check_rule_08_component_power_and_ground(data).status, "PASS")
        del data["components"][-1]["discrete"]
        self.assertEqual(check_rule_08_component_power_and_ground(data).status, "FAIL")

    def test_rule_09_all_gnds_connected(self):
        # Baseline valid
        res = check_rule_09_all_gnds_connected(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: split ground network
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["connections"] = [c for c in bad_data["connections"] if c.get("to") != "esp32:GND"]
        res_bad = check_rule_09_all_gnds_connected(bad_data)
        self.assertEqual(res_bad.status, "FAIL")

    def test_rule_10_l298n_enable_jumpers(self):
        # Baseline valid (marked REMOVED)
        res = check_rule_10_l298n_enable_jumpers(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: jumper not removed
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["components"][1]["jumper_ena"] = "INSTALLED / ON"
        res_bad = check_rule_10_l298n_enable_jumpers(bad_data)
        self.assertEqual(res_bad.status, "FAIL")

    def test_rule_11_l298n_5v_regulator_isolation(self):
        # Baseline valid
        res = check_rule_11_l298n_5v_regulator_isolation(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: connecting L298N #2 5V
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["connections"].append({"from": "l298n_right:5V", "to": "esp32:VIN", "signal": "5V_LOGIC"})
        res_bad = check_rule_11_l298n_5v_regulator_isolation(bad_data)
        self.assertEqual(res_bad.status, "FAIL")

    def test_rule_12_battery_voltage_limits(self):
        # Baseline valid (7.4V nom, 8.4V max)
        res = check_rule_12_battery_voltage_limits(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Negative: 48V battery (exceeds L298N max 46V)
        bad_data = copy.deepcopy(self.valid_data)
        bat = next(c for c in bad_data["components"] if c.get("id") == "battery_pack")
        bat["max_voltage"] = 48.0
        res_bad = check_rule_12_battery_voltage_limits(bad_data)
        self.assertEqual(res_bad.status, "FAIL")

    def test_rule_13_firmware_pins_match_connections(self):
        # Baseline valid
        res = check_rule_13_firmware_pins_match_connections(self.valid_data)
        self.assertEqual(res.status, "PASS")

        # Optional pin unwired should produce INFO but remain PASS
        opt_data = copy.deepcopy(self.valid_data)
        opt_data["firmware_pins"]["PIN_ENC_L_PULSE_OPTIONAL"] = 33
        res_opt = check_rule_13_firmware_pins_match_connections(opt_data)
        self.assertEqual(res_opt.status, "PASS")
        self.assertTrue(any("[INFO]" in d and "PIN_ENC_L_PULSE_OPTIONAL" in d for d in res_opt.details))

        # Required pin unwired must FAIL
        bad_data = copy.deepcopy(self.valid_data)
        bad_data["firmware_pins"]["PIN_MOTOR_EXTRA_REQUIRED"] = 23
        res_bad = check_rule_13_firmware_pins_match_connections(bad_data)
        self.assertEqual(res_bad.status, "FAIL")
        self.assertTrue(any("Required pin 'PIN_MOTOR_EXTRA_REQUIRED'" in d for d in res_bad.details))

    def test_live_wiring_json(self):
        """Test against the actual hardware/wiring.json specification file."""
        live_path = Path(__file__).resolve().parents[2] / "hardware" / "wiring.json"
        self.assertTrue(live_path.exists())

        results, ambiguities = run_all_checks(live_path)
        self.assertEqual(len(results), 13)

        res_by_id = {r.rule_id: r for r in results}

        # Expected PASS rules on current live specification
        self.assertEqual(res_by_id["RULE-01"].status, "PASS")
        self.assertEqual(res_by_id["RULE-02"].status, "PASS")
        self.assertEqual(res_by_id["RULE-03"].status, "PASS")
        self.assertEqual(res_by_id["RULE-04"].status, "PASS")
        self.assertEqual(res_by_id["RULE-05"].status, "PASS")
        self.assertEqual(res_by_id["RULE-06"].status, "PASS")
        self.assertEqual(res_by_id["RULE-08"].status, "PASS")
        self.assertEqual(res_by_id["RULE-09"].status, "PASS")
        self.assertEqual(res_by_id["RULE-11"].status, "PASS")
        self.assertEqual(res_by_id["RULE-12"].status, "PASS")
        self.assertEqual(res_by_id["RULE-13"].status, "PASS")

        # RULE-07 produces WARN on 1k/2k divider (3.333V between 3.30V and 3.60V)
        self.assertIn(res_by_id["RULE-07"].status, ("PASS", "WARN"))

        # v3.0.0: every resistor node is an explicit component, so nothing is ambiguous
        self.assertEqual(ambiguities, [])


if __name__ == "__main__":
    unittest.main()
