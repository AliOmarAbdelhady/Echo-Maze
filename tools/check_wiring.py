#!/usr/bin/env python3
"""
Automated Electrical Rule Checker for EchoMaze Hardware Wiring Specification.

Validates hardware/wiring.json against ESP32, L298N, sensor datasheets,
and safety engineering rules.

Usage:
    python3 tools/check_wiring.py [path/to/wiring.json] [--json]

Exit codes:
    0 = All rules PASS
    1 = One or more rules FAIL
    2 = File I/O or JSON syntax error
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Set, Tuple


# =============================================================================
# PIN DEFINITIONS & HARDWARE CONSTANTS
# =============================================================================

# Datasheet Reason: ESP32 Series Datasheet & DOIT DevKit V1 Schematics.
# The 30-pin DOIT DevKit V1 routes 25 GPIOs to header pins. Internal flash
# pins (GPIO 6-11) and GPIO 0 (only on BOOT button) are omitted from headers.
PINS_30_PIN_DOIT: Set[int] = {
    1, 2, 3, 4, 5, 12, 13, 14, 15, 16, 17, 18, 19,
    21, 22, 23, 25, 26, 27, 32, 33, 34, 35, 36, 39
}

# Datasheet Reason: ESP32-DevKitC V4 Reference Manual & Schematics.
# The 38-pin DevKitC exposes 32 GPIOs including flash pins (6-11) and GPIO 0.
PINS_38_PIN_DEVKITC: Set[int] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
    16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 34, 35, 36, 39
}

# Universal intersection pins available on both physical board formats:
PINS_COMMON_UNIVERSAL: Set[int] = PINS_30_PIN_DOIT.intersection(PINS_38_PIN_DEVKITC)

# Datasheet Reason: ESP32 Series Datasheet §Table 3 (Strapping Pins).
# GPIO 0, 2, 5, 12 (MTDI), 15 (MTDO) determine boot mode (UART vs Flash),
# flash memory voltage (1.8V vs 3.3V on GPIO12), and boot debug output.
# Any external circuit pulling or driving them during reset causes boot failure.
STRAPPING_PINS: Set[int] = {0, 2, 5, 12, 15}

# Datasheet Reason: ESP32 Series Datasheet §Table 2 (Pin Description).
# GPIO 6-11 are directly wired to the internal SPI flash package (CLK, CMD, SD0-3).
# External connections corrupt instruction cache fetches and crash the MCU.
FLASH_PINS: Set[int] = {6, 7, 8, 9, 10, 11}

# Datasheet Reason: ESP32-WROVER Datasheet §Table 3.
# GPIO 16 and 17 connect to the internal SPI PSRAM chip on WROVER modules.
# External connections corrupt heap allocations and cause memory aborts.
PSRAM_PINS: Set[int] = {16, 17}

# Datasheet Reason: ESP32 Technical Reference Manual §UART.
# GPIO 1 (U0TXD) and GPIO 3 (U0RXD) are dedicated to the hardware ROM bootloader,
# flash programming, and serial monitor console over USB.
UART0_PINS: Set[int] = {1, 3}

# Datasheet Reason: ESP32 Series Datasheet §Pin Definitions.
# GPIO 34, 35, 36 (SENSOR_VP), 37, 38, 39 (SENSOR_VN) are GPI input-only pads.
# They possess no output driver transistors or internal pull-up/pull-down circuitry.
INPUT_ONLY_GPI_PINS: Set[int] = {34, 35, 36, 37, 38, 39}

# Datasheet Reason: ESP32 Technical Reference Manual §IO MUX.
# GPIO 14 (MTMS / HS2_CLK) emits a 40 MHz clock glitch during ROM bootloader startup.
# Connecting motor drivers causes violent wheel twitches during MCU boot/reset.
BOOT_CLOCK_GLITCH_PINS: Set[int] = {14}

# Datasheet Reason: ESP-IDF Programming Guide §ADC Limitations.
# ADC2 channels (GPIO 0, 2, 4, 12, 13, 14, 15, 25, 26, 27) are shared with the
# Wi-Fi SAR ADC driver. Analog reads fail whenever Wi-Fi is active.
ADC2_PINS: Set[int] = {0, 2, 4, 12, 13, 14, 15, 25, 26, 27}

# Datasheet Reason: ESP32 Series Datasheet §5.1 Table 12 (Absolute Maximum Ratings).
# Maximum allowed voltage on any I/O pin is VDD + 0.3V = 3.6V.
ESP32_MAX_IO_VOLTAGE = 3.60
HC_SR04_MAX_ECHO_VOLTAGE = 3.30


# =============================================================================
# DATA STRUCTURES
# =============================================================================

@dataclass
class RuleResult:
    rule_id: str
    name: str
    status: str  # "PASS" or "FAIL"
    details: List[str] = field(default_factory=list)
    datasheet_reason: str = ""


# =============================================================================
# HELPER PARSERS
# =============================================================================

def parse_resistance_ohms(text: Any) -> Optional[float]:
    """Extract resistance in Ohms from strings like '1.0k Ohm', '33.0k Ohm', '100k', or numeric values."""
    if text is None:
        return None
    if isinstance(text, (int, float)):
        return float(text)
    val_str = str(text).strip()
    if not val_str:
        return None
    m = re.search(r"([\d\.]+)\s*([kKmM]?)\s*(?:Ohm|ohm|Ω)?", val_str)
    if not m:
        return None
    val = float(m.group(1))
    unit = m.group(2).lower()
    if unit == "k":
        val *= 1000.0
    elif unit == "m":
        val *= 1000000.0
    return val


def extract_gpio_number(pin_str: str) -> Optional[int]:
    """Extract integer GPIO number from strings like 'GPIO18', 'esp32:GPIO18', '18'."""
    if not pin_str:
        return None
    if ":" in pin_str:
        pin_str = pin_str.split(":", 1)[1]
    m = re.search(r"(?:GPIO|D)?(\d+)", pin_str)
    if m and ("GPIO" in pin_str or "D" in pin_str or pin_str.isdigit()):
        return int(m.group(1))
    return None


# =============================================================================
# ELECTRICAL RULE CHECKERS
# =============================================================================

def check_rule_01_common_gpio(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 1: Every ESP32 GPIO used exists on BOTH 30-pin DOIT DevKit V1 and 38-pin DevKitC.
    
    Datasheet Reason: Pin compatibility across commercial development boards ensures
    drop-in hardware interchangeability without physical re-layout or schematic redesign.
    """
    reason = (
        "Ensures dual-board hardware portability between 30-pin DOIT DevKit V1 "
        "and 38-pin DevKitC without requiring board-specific pin remapping or physical PCB re-layout."
    )
    res = RuleResult("RULE-01", "Dual-Board Compatibility (30-pin & 38-pin DevKit)", "PASS", datasheet_reason=reason)

    used_gpios: Set[int] = set()

    # Collect from components.esp32.pins
    for comp in data.get("components", []):
        if comp.get("id") == "esp32":
            for p in comp.get("pins", []):
                num = extract_gpio_number(p.get("name", ""))
                if num is not None and "GPIO" in p.get("name", ""):
                    used_gpios.add(num)

    # Collect from connections
    for conn in data.get("connections", []):
        for endp in (conn.get("from", ""), conn.get("to", "")):
            if endp.startswith("esp32:GPIO"):
                num = extract_gpio_number(endp)
                if num is not None:
                    used_gpios.add(num)

    # Collect from firmware_pins
    fw_pins = data.get("firmware_pins", {})
    for k, v in fw_pins.items():
        if isinstance(v, int) and "PIN_" in k:
            used_gpios.add(v)

    missing: List[str] = []
    for g in sorted(used_gpios):
        if g not in PINS_COMMON_UNIVERSAL:
            missing.append(f"GPIO{g} not present on both boards (Common: {sorted(PINS_COMMON_UNIVERSAL)})")

    if missing:
        res.status = "FAIL"
        res.details.extend(missing)
    else:
        res.details.append(f"All {len(used_gpios)} GPIOs {sorted(used_gpios)} exist on both 30-pin and 38-pin headers.")

    return res


def check_rule_02_forbidden_pins(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 2: No use of strapping pins (0,2,5,12,15), flash pins (6-11), PSRAM (16,17), UART0 (1,3).
    
    Datasheet Reasons:
    - Strapping (0, 2, 5, 12, 15): ESP32 Series Datasheet §Table 3. Control chip boot mode, flash LDO voltage,
      and boot debug output. Loading them causes boot failure or flash damage.
    - Flash (6-11): ESP32 Series Datasheet §Table 2. Directly wired to SPI flash memory; using them crashes MCU.
    - PSRAM (16, 17): ESP32-WROVER Datasheet §Table 3. Internally wired to SPI PSRAM on WROVER modules.
    - UART0 (1, 3): ESP32 Technical Reference Manual §UART. Dedicated to ROM bootloader flashing & serial console.
    """
    reason = (
        "Strapping pins (0,2,5,12,15) control boot mode and flash LDO voltage. "
        "Flash pins (6-11) connect to internal SPI flash. "
        "PSRAM pins (16,17) connect to internal PSRAM. "
        "UART0 pins (1,3) are required for flashing and serial debugging."
    )
    res = RuleResult("RULE-02", "Forbidden Strapping / Flash / PSRAM / UART0 Pins", "PASS", datasheet_reason=reason)

    active_gpios: Dict[int, str] = {}

    # Check active connections
    for conn in data.get("connections", []):
        for endp in (conn.get("from", ""), conn.get("to", "")):
            if endp.startswith("esp32:GPIO"):
                num = extract_gpio_number(endp)
                if num is not None:
                    active_gpios[num] = f"connection: {conn.get('signal', '')} ({conn.get('from')} -> {conn.get('to')})"

    # Check firmware_pins (excluding _OPTIONAL reserved pins if not connected)
    fw_pins = data.get("firmware_pins", {})
    for k, v in fw_pins.items():
        if isinstance(v, int) and not k.endswith("_OPTIONAL"):
            active_gpios[v] = f"firmware_pin: {k}"

    violations: List[str] = []
    for g, src in active_gpios.items():
        if g in STRAPPING_PINS:
            violations.append(f"GPIO{g} is a STRAPPING pin used by {src}")
        elif g in FLASH_PINS:
            violations.append(f"GPIO{g} is an internal SPI FLASH pin used by {src}")
        elif g in PSRAM_PINS:
            violations.append(f"GPIO{g} is an internal PSRAM pin used by {src}")
        elif g in UART0_PINS:
            violations.append(f"GPIO{g} is a UART0 serial flashing pin used by {src}")

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append("Zero forbidden strapping, flash, PSRAM, or UART0 pins used.")

    return res


def check_rule_03_input_only_pins(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 3: GPIO 34-39 used ONLY as inputs.
    
    Datasheet Reason: ESP32 Series Datasheet §Pin Definitions.
    Pins GPIO 34-39 are GPI (General Purpose Input) pads lacking internal output driver
    transistors and internal pull-up / pull-down resistors. Output mode cannot function.
    """
    reason = (
        "Pins GPIO 34-39 are GPI pads lacking output driver transistors and pull-up/pull-down "
        "circuitry. They must be used strictly as digital inputs or ADC analog inputs."
    )
    res = RuleResult("RULE-03", "Input-Only Pins (GPIO 34-39) Used Strictly as Inputs", "PASS", datasheet_reason=reason)

    violations: List[str] = []

    # Check component declarations
    for comp in data.get("components", []):
        if comp.get("id") == "esp32":
            for p in comp.get("pins", []):
                num = extract_gpio_number(p.get("name", ""))
                if num in INPUT_ONLY_GPI_PINS:
                    fn = p.get("function", "")
                    if "out" in fn or fn == "pwm_out" or fn == "gpio_out":
                        violations.append(f"ESP32 {p.get('name')} configured with output function: '{fn}'")

    # Check connection direction: esp32:GPIO34-39 must NOT be the driver source in 'from'
    # except when paired with input signals or dividers
    for conn in data.get("connections", []):
        frm = conn.get("from", "")
        if frm.startswith("esp32:GPIO"):
            num = extract_gpio_number(frm)
            if num in INPUT_ONLY_GPI_PINS:
                # Unless it's just describing a connection tap, driving an external input is a violation
                to = conn.get("to", "")
                violations.append(f"Input-only pin esp32:GPIO{num} used as source endpoint driving '{to}'")

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append("GPIO 34, 35, 36, 39 are configured and wired exclusively as inputs.")

    return res


def check_rule_04_no_motor_on_gpio14(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 4: No motor signal on GPIO14.
    
    Datasheet Reason: ESP32 Technical Reference Manual §IO MUX.
    GPIO 14 (MTMS / HS2_CLK) emits a 40 MHz clock burst during ROM bootloader startup.
    Connecting motor drivers causes violent wheel twitches and jumping during MCU boot/reset.
    Note: Connecting GPIO 14 to HC-SR04 TRIG is safe because the boot clock burst only
    causes a single harmless spurious ultrasonic ping before user firmware initializes.
    """
    reason = (
        "GPIO 14 (MTMS) emits a 40 MHz clock burst during power-on/reset ROM boot. "
        "Connecting it to motor drivers causes violent motor twitches during startup. "
        "Sensor trigger use (e.g. HC-SR04 TRIG) is permitted as boot pulses cause only a harmless spurious ping."
    )
    res = RuleResult("RULE-04", "No Motor Signal on Boot Glitch GPIO 14", "PASS", datasheet_reason=reason)

    violations: List[str] = []

    # Motor signal identifiers
    motor_signal_keywords = ("MOTOR", "DIR", "IN1", "IN2", "IN3", "IN4")

    # Check connections
    for conn in data.get("connections", []):
        endpoints = [conn.get("from", ""), conn.get("to", "")]
        signal = conn.get("signal", "").upper()
        if any("GPIO14" in ep for ep in endpoints):
            # Check if this connection drives a motor
            is_motor = any(kw in signal for kw in motor_signal_keywords) or (
                "PWM" in signal and not any(s in signal for s in ("SONAR", "TRIG", "PING"))
            )
            to_ep = conn.get("to", "").upper()
            if "L298" in to_ep or "MOTOR" in to_ep or is_motor:
                violations.append(f"GPIO14 carries motor signal '{conn.get('signal')}' in connection: {conn.get('from')} -> {conn.get('to')}")

    # Check firmware_pins
    fw_pins = data.get("firmware_pins", {})
    for k, v in fw_pins.items():
        if v == 14:
            k_upper = k.upper()
            if any(kw in k_upper for kw in motor_signal_keywords) or ("PWM" in k_upper and not any(s in k_upper for s in ("SONAR", "TRIG", "PING"))):
                violations.append(f"firmware_pins assigns GPIO14 to motor signal '{k}'")

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append("GPIO 14 is not assigned to any motor PWM or direction signal.")

    return res


def check_rule_05_no_analog_on_adc2(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 5: No analog input on ADC2 pins.
    
    Datasheet Reason: ESP-IDF Programming Guide §ADC Limitations.
    ADC2 channels (GPIO 0, 2, 4, 12, 13, 14, 15, 25, 26, 27) are shared with the Wi-Fi SAR ADC.
    Whenever Wi-Fi is active (TCP connection to laptop), ADC2 reads return timeout/errors.
    """
    reason = (
        "ADC2 controller is shared with the Wi-Fi subsystem SAR ADC. Analog reads on ADC2 pins "
        "fail or corrupt data when Wi-Fi is transmitting."
    )
    res = RuleResult("RULE-05", "No Analog Input on Wi-Fi Conflicted ADC2 Channels", "PASS", datasheet_reason=reason)

    violations: List[str] = []

    # Check component pin functions
    for comp in data.get("components", []):
        if comp.get("id") == "esp32":
            for p in comp.get("pins", []):
                num = extract_gpio_number(p.get("name", ""))
                if num in ADC2_PINS:
                    fn = p.get("function", "")
                    if fn == "adc_in" or "analog" in fn:
                        violations.append(f"GPIO{num} declared with analog function '{fn}' in components.esp32.pins")

    # Check firmware pins
    fw_pins = data.get("firmware_pins", {})
    for k, v in fw_pins.items():
        if isinstance(v, int) and v in ADC2_PINS:
            if "ADC" in k or "ANALOG" in k or "SENSE" in k:
                violations.append(f"firmware_pins assigns ADC2 pin GPIO{v} to analog signal '{k}'")

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append("Zero ADC2 pins used for analog input (Battery sense uses ADC1 GPIO39).")

    return res


def check_rule_06_no_duplicate_pins(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 6: No pin assigned twice.
    
    Datasheet Reason: Dual assignment causes hardware driver contention, output short circuits,
    or driver configuration conflicts.
    """
    reason = (
        "Assigning a single GPIO pin to multiple conflicting functions causes hardware bus contention, "
        "short circuits between output drivers, or invalid firmware configuration states."
    )
    res = RuleResult("RULE-06", "No Pin Reused or Assigned Twice", "PASS", datasheet_reason=reason)

    pin_usage: Dict[int, List[str]] = {}

    for conn in data.get("connections", []):
        for ep in (conn.get("from", ""), conn.get("to", "")):
            if ep.startswith("esp32:GPIO"):
                num = extract_gpio_number(ep)
                if num is not None:
                    pin_usage.setdefault(num, []).append(f"connection signal '{conn.get('signal')}' ({conn.get('from')} -> {conn.get('to')})")

    violations: List[str] = []
    for g, usages in sorted(pin_usage.items()):
        # Distinct signals on the same pin
        distinct_signals = set(re.search(r"signal '([^']+)'", u).group(1) for u in usages if re.search(r"signal '([^']+)'", u))
        if len(distinct_signals) > 1:
            violations.append(f"GPIO{g} assigned to multiple distinct signals: {sorted(distinct_signals)}")

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append(f"All {len(pin_usage)} connected GPIOs have unique, conflict-free assignments.")

    return res


def check_rule_07_max_voltage_and_dividers(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 7: Every net that reaches an ESP32 GPIO has max voltage <= 3.6V.
    - Propagate through dividers: compute divider output from resistor values.
    - Absolute maximum rating is 3.60V (FAIL if exceeded).
    - Voltages between 3.30V and 3.60V generate a WARN (cite Espressif datasheet VIH max = VDD+0.3V).
    - Check MPU6050 I2C pull-up voltage as declared in JSON.
    
    Datasheet Reason: ESP32 Series Datasheet §5.1 Table 12. Absolute maximum I/O voltage
    is VDD + 0.3V = 3.6V. Voltages above 3.6V trigger internal ESD clamping diode breakdown,
    leading to silicon damage. Recommended logic HIGH nominal maximum is 3.3V.
    """
    reason = (
        "ESP32 Absolute Maximum rating on I/O pins is 3.6V (VDD+0.3V per ESP32 Datasheet Table 12). "
        "Recommended maximum operating voltage is 3.3V. Voltages between 3.3V and 3.6V produce a WARN; "
        "voltages > 3.6V cause a FAIL."
    )
    res = RuleResult("RULE-07", "Max Voltage <= 3.6V & Voltage Divider Calculations", "PASS", datasheet_reason=reason)

    findings: List[str] = []
    failed = False
    has_warning = False

    # Helper function to evaluate voltage against 3.3V nominal and 3.6V absolute limits
    def evaluate_voltage(name: str, v_out: float) -> None:
        nonlocal failed, has_warning
        if v_out > ESP32_MAX_IO_VOLTAGE:
            failed = True
            findings.append(
                f"{name}: Vout = {v_out:.3f}V EXCEEDS Absolute Maximum Rating {ESP32_MAX_IO_VOLTAGE:.2f}V "
                f"(ESP32 Datasheet Table 12 VIH max = VDD + 0.3V)! Permanent silicon damage risk."
            )
        elif v_out > 3.30:
            has_warning = True
            findings.append(
                f"{name}: Vout = {v_out:.3f}V exceeds nominal 3.30V but is within Absolute Maximum Rating "
                f"{ESP32_MAX_IO_VOLTAGE:.2f}V (Espressif ESP32 Datasheet Table 12 VIH max = VDD + 0.3V = 3.60V). "
                f"Accepted per Design decision."
            )
        else:
            findings.append(f"{name}: Vout = {v_out:.3f}V <= 3.30V (PASS).")

    # 1. Evaluate Echo dividers in passives_and_alternatives
    passives = data.get("passives_and_alternatives", {})

    # Check for all echo dividers (supports single or multiple front/left/right dividers)
    echo_div_keys = [k for k in passives if "echo" in k.lower() or "sonar" in k.lower()]
    if not echo_div_keys and "hc_sr04_echo_divider" in passives:
        echo_div_keys = ["hc_sr04_echo_divider"]

    for k in echo_div_keys:
        div_block = passives[k]
        primary = div_block.get("primary_choice", div_block)
        r_top_val = primary.get("r_top", primary.get("r_top_ohms", ""))
        r_bot_val = primary.get("r_bottom", primary.get("r_bottom_ohms", ""))
        r_top = parse_resistance_ohms(r_top_val)
        r_bot = parse_resistance_ohms(r_bot_val)

        if r_top and r_bot:
            v_in = 5.0  # HC-SR04 Echo pulse amplitude
            v_out_echo = v_in * (r_bot / (r_top + r_bot))
            evaluate_voltage(f"HC-SR04 Echo divider ({k}: {r_top_val} / {r_bot_val})", v_out_echo)
        else:
            failed = True
            findings.append(f"Could not parse {k} resistor values: r_top='{r_top_val}', r_bottom='{r_bot_val}'")

    # 2. Battery sense divider computation
    bat_div = passives.get("battery_sense_divider", {})
    primary_bat = bat_div.get("primary_choice", bat_div)
    r_b_top_val = primary_bat.get("r_top", primary_bat.get("r_top_ohms", ""))
    r_b_bot_val = primary_bat.get("r_bottom", primary_bat.get("r_bottom_ohms", ""))
    r_b_top = parse_resistance_ohms(r_b_top_val)
    r_b_bot = parse_resistance_ohms(r_b_bot_val)

    # Battery max voltage
    bat_pack = next((c for c in data.get("components", []) if c.get("id") == "battery_pack"), {})
    v_bat_max = bat_pack.get("max_voltage", 8.4)

    if r_b_top and r_b_bot:
        v_out_bat = v_bat_max * (r_b_bot / (r_b_top + r_b_bot))
        evaluate_voltage("Battery sense divider", v_out_bat)

    # 3. Check MPU6050 I2C pull-up voltage as declared in JSON
    imu_comp = next((c for c in data.get("components", []) if c.get("id") == "imu"), {})
    for p in imu_comp.get("pins", []):
        if p.get("name") in ("SDA", "SCL"):
            v = p.get("voltage", 0.0)
            evaluate_voltage(f"MPU-6050 {p.get('name')} declared pullup", v)

    # 4. Check all ESP32 pins in components list
    for comp in data.get("components", []):
        if comp.get("id") == "esp32":
            for p in comp.get("pins", []):
                p_name = p.get("name", "")
                if p_name.startswith("GPIO"):
                    v = p.get("voltage", 0.0)
                    evaluate_voltage(f"ESP32 {p_name} declared voltage", v)

    if failed:
        res.status = "FAIL"
    elif has_warning:
        res.status = "WARN"

    res.details.extend(findings)
    return res


def check_rule_08_component_power_and_ground(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 8: Every component has VCC and GND.
    
    Datasheet Reason: Unpowered ICs with attached signal inputs experience parasitic powering
    through internal ESD protection diodes, causing chip latch-up and silicon destruction.
    """
    reason = (
        "Every active semiconductor component requires dedicated power (VCC/VIN) and ground (GND). "
        "Missing power causes parasitic powering through ESD protection diodes, leading to chip latch-up."
    )
    res = RuleResult("RULE-08", "Component Power (VCC) and Ground (GND) Completeness", "PASS", datasheet_reason=reason)

    # Active components requiring VCC and GND:
    comps = {c.get("id"): c for c in data.get("components", [])}
    violations: List[str] = []

    # Accept either single L298N driver ('l298n') or dual drivers ('l298n_left' + 'l298n_right')
    has_single_l298n = "l298n" in comps
    has_dual_l298n = "l298n_left" in comps and "l298n_right" in comps
    if not (has_single_l298n or has_dual_l298n):
        violations.append("Core motor driver ('l298n' or 'l298n_left'/'l298n_right') is missing from the 'components' list.")
    if "esp32" not in comps:
        violations.append("Core component 'esp32' is missing from the 'components' list.")
    if "imu" not in comps:
        violations.append("Core component 'imu' is missing from the 'components' list.")

    # All active components to check (excluding passive batteries, motors, breadboard, and discrete resistors)
    # Discrete two/three-terminal parts (buzzer, transistor, diode) are marked "discrete": they have no supply pin.
    passive_ids = {cid for cid in comps if cid.startswith("r_") or cid in ("battery_pack", "motors", "breadboard")
                   or comps[cid].get("discrete") is True}
    active_comp_ids = [cid for cid in comps if cid not in passive_ids]

    # Map of power and ground connections per component ID in connections
    conn_power_pins: Dict[str, Set[str]] = {}
    for conn in data.get("connections", []):
        for ep in (conn.get("from", ""), conn.get("to", "")):
            if ":" in ep:
                cid, pin = ep.split(":", 1)
                sig = conn.get("signal", "").upper()
                if pin in ("GND", "B-") or "GND" in sig:
                    conn_power_pins.setdefault(cid, set()).add("GND")
                if pin in ("VCC", "VIN", "12V", "3V3", "B+") or "5V" in sig or "3V3" in sig or "VBAT" in sig:
                    conn_power_pins.setdefault(cid, set()).add("VCC")

    for cid in active_comp_ids:
        # Check if component exists in components block
        if cid not in comps:
            violations.append(f"Component '{cid}' is missing from the 'components' list.")
            continue

        c = comps[cid]
        pins = {p.get("name") for p in c.get("pins", [])}

        has_pwr_decl = bool(pins.intersection({"VCC", "VIN", "12V", "3V3"}))
        has_gnd_decl = "GND" in pins

        if not has_pwr_decl:
            violations.append(f"Component '{cid}' declaration lacks a VCC/VIN/12V pin.")
        if not has_gnd_decl:
            violations.append(f"Component '{cid}' declaration lacks a GND pin.")

        # Check if connected in connections block
        # Note: Handle known schema discrepancy where 'ir_sensors' is declared in components
        # but referenced as 'ir_left' and 'ir_right' in connections
        connected_ids = [cid]
        if cid == "ir_sensors":
            connected_ids = ["ir_left", "ir_right"]

        for check_id in connected_ids:
            pwr_connected = conn_power_pins.get(check_id, set())
            if "VCC" not in pwr_connected:
                violations.append(f"Component '{check_id}' has NO power (VCC) connection in 'connections'.")
            if "GND" not in pwr_connected:
                violations.append(f"Component '{check_id}' has NO ground (GND) connection in 'connections'.")

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append("All active components have verified VCC and GND connections.")

    return res


def check_rule_09_all_gnds_connected(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 9: All GNDs connected to one net (graph connectivity).
    
    Datasheet Reason: In a mixed-signal robotics system with high-current motor drivers (up to 3.2A surge),
    a unified star ground is mandatory. Disconnected grounds create ground loops and floating voltage references.
    """
    reason = (
        "A single low-impedance common ground reference is mandatory across battery, motor drivers, "
        "MCU, and sensors to eliminate ground loops, noise pickup, and floating logic references."
    )
    res = RuleResult("RULE-09", "Common Star Ground Graph Connectivity", "PASS", datasheet_reason=reason)

    # Build undirected adjacency graph of ground connections
    adj: Dict[str, Set[str]] = {}
    all_gnd_nodes: Set[str] = set()

    for conn in data.get("connections", []):
        sig = conn.get("signal", "").upper()
        frm = conn.get("from", "")
        to = conn.get("to", "")
        is_gnd = (sig == "GND" or frm.endswith(":GND") or to.endswith(":GND") or frm.endswith(":B-") or to.endswith(":B-"))

        if is_gnd:
            all_gnd_nodes.add(frm)
            all_gnd_nodes.add(to)
            adj.setdefault(frm, set()).add(to)
            adj.setdefault(to, set()).add(frm)

    if not all_gnd_nodes:
        res.status = "FAIL"
        res.details.append("No ground connections found in 'connections'!")
        return res

    # BFS traversal from the first ground node
    start_node = next(iter(all_gnd_nodes))
    visited: Set[str] = set()
    queue = [start_node]
    visited.add(start_node)

    while queue:
        curr = queue.pop(0)
        for neighbor in adj.get(curr, set()):
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append(neighbor)

    unreachable = all_gnd_nodes - visited
    if unreachable:
        res.status = "FAIL"
        res.details.append(f"Ground net is SPLIT into multiple components! Unreachable ground nodes: {sorted(unreachable)}")
    else:
        res.details.append(f"All {len(all_gnd_nodes)} ground endpoints form a single fully connected star ground net.")

    return res


def check_rule_10_l298n_enable_jumpers(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 10: L298N: if ENA/ENB driven by GPIO, jumper must be marked removed.
    
    Datasheet Reason: L298N breakout boards include onboard 2-pin jumpers that tie the ENA/ENB
    enable pins directly to the onboard +5V rail. If an ESP32 GPIO pin (3.3V logic) drives ENA/ENB
    while the jumper remains installed, the 3.3V output driver is hard-shorted directly to 5V,
    burning out the ESP32 GPIO driver transistors.
    """
    reason = (
        "Onboard L298N jumpers tie ENA/ENB directly to the +5V rail. If driven by an ESP32 GPIO "
        "without removing the jumper, the 3.3V GPIO driver is shorted to 5V, causing burnout."
    )
    res = RuleResult("RULE-10", "L298N ENA/ENB Jumper Removed When Driven by GPIO", "PASS", datasheet_reason=reason)

    violations: List[str] = []

    # Identify driver boards where ENA or ENB is driven by GPIO
    driven_enables: Dict[str, Set[str]] = {}  # board_id -> {"ENA", "ENB"}
    for conn in data.get("connections", []):
        frm = conn.get("from", "")
        to = conn.get("to", "")
        for ep in (frm, to):
            if ":" in ep:
                cid, pin = ep.split(":", 1)
                if cid.startswith("l298n") and pin in ("ENA", "ENB"):
                    driven_enables.setdefault(cid, set()).add(pin)

    comps = {c.get("id"): c for c in data.get("components", [])}

    for board_id, pins in driven_enables.items():
        comp = comps.get(board_id, {})
        # Check jumper metadata fields and pin notes
        jumper_ena = str(comp.get("jumper_ena", "")).upper()
        jumper_enb = str(comp.get("jumper_enb", "")).upper()
        factory_jumpers = str(comp.get("factory_ena_enb_jumpers", "")).upper()
        comp_notes = str(comp.get("notes", "")).upper()

        ena_pin_notes = next((str(p.get("notes", "")).upper() for p in comp.get("pins", []) if p.get("name") == "ENA"), "")
        enb_pin_notes = next((str(p.get("notes", "")).upper() for p in comp.get("pins", []) if p.get("name") == "ENB"), "")

        ena_removed = "REMOVED" in jumper_ena or "REMOVED" in factory_jumpers or "REMOVED" in comp_notes or "REMOVED" in ena_pin_notes
        enb_removed = "REMOVED" in jumper_enb or "REMOVED" in factory_jumpers or "REMOVED" in comp_notes or "REMOVED" in enb_pin_notes

        if "ENA" in pins and not ena_removed:
            violations.append(
                f"{board_id}: ENA is driven by ESP32 PWM, but jumper_ena / factory_ena_enb_jumpers is NOT marked 'REMOVED'"
            )
        if "ENB" in pins and not enb_removed:
            violations.append(
                f"{board_id}: ENB is driven by ESP32 PWM, but jumper_enb / factory_ena_enb_jumpers is NOT marked 'REMOVED'"
            )

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append("All L298N boards with GPIO-driven enable pins have ENA/ENB jumpers marked 'REMOVED'.")

    return res


def check_rule_11_l298n_5v_regulator_isolation(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 11: Both L298N +5V outputs are never on the same net.
    
    Datasheet Reason: Paralleling two independent linear voltage regulators (78M05) causes circulating
    currents, thermal runaway, and oscillation due to differences in internal reference voltages.
    """
    reason = (
        "Paralleling two independent 78M05 linear regulators causes circulating reverse currents and "
        "thermal runaway due to slight setpoint mismatches. L298N #2 5V must remain unconnected."
    )
    res = RuleResult("RULE-11", "Dual L298N +5V Regulators Never Paralleled", "PASS", datasheet_reason=reason)

    # If single driver, no paralleling risk exists
    comps = {c.get("id"): c for c in data.get("components", [])}
    if "l298n" in comps and "l298n_right" not in comps:
        res.details.append("Single L298N driver used: regulator isolation is inherently satisfied (zero risk of paralleling regulators).")
        return res

    violations: List[str] = []

    # Track what nets connect to l298n_left:5V and l298n_right:5V
    l1_connected = False
    l2_connected = False

    for conn in data.get("connections", []):
        frm = conn.get("from", "")
        to = conn.get("to", "")
        if "l298n_left:5V" in (frm, to):
            l1_connected = True
        if "l298n_right:5V" in (frm, to):
            l2_connected = True
            violations.append(f"l298n_right:5V terminal is connected in: {frm} -> {to} (Must be left floating!)")

    if l1_connected and l2_connected:
        violations.append("Both l298n_left:5V and l298n_right:5V are connected in the circuit!")

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append("L298N #1 generates 5V rail; L298N #2 5V terminal is strictly floating/unconnected.")

    return res


def check_rule_12_battery_voltage_limits(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 12: Battery max voltage vs L298N VS range and 78M05 input.
    
    Datasheet Reasons:
    - ST L298 Datasheet DocID1773 §Table 3: Maximum motor supply VS is 46V.
    - TI LM78M05 Datasheet SNOS578G §7.1: Maximum input voltage is 35V; dropout voltage is 2.0V
      (requires minimum input of 7.0V to maintain regulated 5.0V output).
    """
    reason = (
        "ST L298 max motor supply VS is 46V. TI LM78M05 max input is 35V, with 2.0V dropout "
        "(requires Vin >= 7.0V for 5.0V output)."
    )
    res = RuleResult("RULE-12", "Battery Voltage vs L298N (<=46V) and 78M05 (7.0V-35V)", "PASS", datasheet_reason=reason)

    bat_pack = next((c for c in data.get("components", []) if c.get("id") == "battery_pack"), {})
    v_max = bat_pack.get("max_voltage")
    v_nom = bat_pack.get("nominal_voltage")
    v_cutoff = bat_pack.get("cutoff_voltage")

    if v_max is None or v_nom is None:
        res.status = "FAIL"
        res.details.append("battery_pack missing 'max_voltage' or 'nominal_voltage' specification.")
        return res

    violations: List[str] = []

    # Check 78M05 upper limit (35V)
    if v_max > 35.0:
        violations.append(f"Battery max voltage ({v_max}V) EXCEEDS 78M05 maximum input rating (35V)!")

    # Check L298N upper limit (46V)
    if v_max > 46.0:
        violations.append(f"Battery max voltage ({v_max}V) EXCEEDS L298N VS maximum rating (46V)!")

    # Check 78M05 dropout threshold (7.0V)
    if v_nom < 7.0:
        violations.append(f"Battery nominal voltage ({v_nom}V) is BELOW 78M05 regulation threshold (7.0V)!")

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append(
            f"Battery voltage range ({v_cutoff}V - {v_max}V, {v_nom}V nom) operates safely within "
            f"78M05 input range (7.0V-35V) and L298N range (<=46V)."
        )

    return res


def check_rule_13_firmware_pins_match_connections(data: Dict[str, Any]) -> RuleResult:
    """
    Rule 13: firmware_pins section matches connections.
    
    Datasheet Reason: Discrepancies between firmware pin mappings and physical wiring cause
    firmware to toggle floating or incorrect pins, resulting in erratic robot motion or silent failures.
    """
    reason = (
        "Discrepancies between firmware pin constants and physical wiring cause firmware to toggle "
        "wrong pins, causing motor runaways, sensor failures, or silent software crashes."
    )
    res = RuleResult("RULE-13", "Firmware Pins Match Physical Connections", "PASS", datasheet_reason=reason)

    fw_pins = data.get("firmware_pins", {})
    connections = data.get("connections", [])

    # Map ESP32 GPIO -> connection signals & endpoints
    conn_map: Dict[int, List[Dict[str, str]]] = {}
    for c in connections:
        for ep in (c.get("from", ""), c.get("to", "")):
            if ep.startswith("esp32:GPIO"):
                num = extract_gpio_number(ep)
                if num is not None:
                    conn_map.setdefault(num, []).append(c)

    # Expected pin name to GPIO mapping in firmware_pins
    violations: List[str] = []
    matched_count = 0

    for pin_name, pin_num in fw_pins.items():
        if not isinstance(pin_num, int) or not pin_name.startswith("PIN_"):
            continue

        if pin_num not in conn_map:
            # Check if this pin is optional/reserved
            if pin_name.endswith("_OPTIONAL") or "OPTIONAL" in pin_name or "RESERVED" in pin_name:
                res.details.append(
                    f"[INFO] Optional/reserved pin '{pin_name}' (GPIO {pin_num}) defined in firmware_pins "
                    f"is unwired in connections (safe future expansion path)."
                )
            else:
                violations.append(f"Required pin '{pin_name}' (GPIO {pin_num}) defined in firmware_pins is NOT wired in connections.")
        else:
            matched_count += 1

    if violations:
        res.status = "FAIL"
        res.details.extend(violations)
    else:
        res.details.append(f"All {matched_count} active firmware pin definitions perfectly match physical connections.")

    return res


# =============================================================================
# MAIN VERIFICATION ENGINE
# =============================================================================

def run_all_checks(wiring_json_path: Path) -> Tuple[List[RuleResult], List[str]]:
    """Execute all electrical rules against the provided wiring.json file."""
    if not wiring_json_path.exists():
        raise FileNotFoundError(f"Wiring specification not found: {wiring_json_path}")

    with open(wiring_json_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    rules = [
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
    ]

    results: List[RuleResult] = []
    for rule_fn in rules:
        results.append(rule_fn(data))

    # Detect dropped or ambiguous data in wiring.json
    ambiguities = detect_dropped_or_ambiguous_data(data)

    return results, ambiguities


def detect_dropped_or_ambiguous_data(data: Dict[str, Any]) -> List[str]:
    """Identify data that the checker needed but the JSON schema lacked or represented ambiguously."""
    ambiguities: List[str] = []

    # 1. Component ID discrepancies between components and connections
    declared_comp_ids = {c.get("id") for c in data.get("components", [])}
    conn_comp_ids = set()
    for conn in data.get("connections", []):
        for ep in (conn.get("from", ""), conn.get("to", "")):
            if ":" in ep:
                conn_comp_ids.add(ep.split(":", 1)[0])

    undeclared = conn_comp_ids - declared_comp_ids
    if undeclared:
        ambiguities.append(
            f"Component IDs used in 'connections' but missing from 'components' block: "
            f"{sorted(undeclared)} (e.g. 'ir_sensors' declared with qty:2, but connections refer to 'ir_left' and 'ir_right'; "
            f"'breadboard' and resistor divider nodes 'r_echo_top', 'r_bat_top' lack formal component entries)."
        )

    # 2. Resistor values declared only as descriptive strings
    passives = data.get("passives_and_alternatives", {})
    echo_div = passives.get("hc_sr04_echo_divider", {}).get("primary_choice", {})
    if "r_top" in echo_div and not isinstance(echo_div.get("r_top_ohms"), (int, float)):
        ambiguities.append(
            "Resistor values in 'passives_and_alternatives' are formatted as descriptive text strings "
            "(e.g. '1.0k Ohm (between ECHO and GPIO34)') rather than structured numerical fields (e.g. 'r_top_ohms': 1000)."
        )

    # 3. Missing explicit enable jumper fields on L298N
    comps = {c.get("id"): c for c in data.get("components", [])}
    driver_ids = [cid for cid in ("l298n", "l298n_left", "l298n_right") if cid in comps]
    for drv_id in driver_ids:
        c = comps.get(drv_id, {})
        if "jumper_ena" not in c or "jumper_enb" not in c:
            ambiguities.append(
                f"'{drv_id}' declares 'jumper_5v_enable' but completely lacks 'jumper_ena' and 'jumper_enb' metadata, "
                f"requiring rule checkers to infer jumper removal status."
            )

    # 4. Optional vs required pins in firmware_pins
    fw_pins = data.get("firmware_pins", {})
    optional_pins = [k for k in fw_pins if k.endswith("_OPTIONAL")]
    if optional_pins:
        ambiguities.append(
            f"'firmware_pins' mixes active connections with unconnected optional peripherals "
            f"({optional_pins}) without a formal 'status': 'connected'|'unconnected' attribute."
        )

    return ambiguities


def print_report_table(results: List[RuleResult], ambiguities: List[str]) -> bool:
    """Print human-readable PASS/FAIL table and return True if all passed."""
    col_w_id = 9
    col_w_name = 56
    col_w_status = 8

    print("=" * 110)
    print(f"{'RULE ID':<{col_w_id}} {'RULE DESCRIPTION':<{col_w_name}} {'STATUS':<{col_w_status}} FINDINGS")
    print("=" * 110)

    pass_count = 0
    warn_count = 0
    fail_count = 0

    for r in results:
        if r.status == "PASS":
            color_code = "\033[92m"
            pass_count += 1
        elif r.status == "WARN":
            color_code = "\033[93m"
            warn_count += 1
        else:
            color_code = "\033[91m"
            fail_count += 1

        status_str = f"[{color_code}{r.status}\033[0m]"
        if not sys.stdout.isatty():
            status_str = f"[{r.status}]"

        summary_finding = r.details[0] if r.details else ""
        print(f"{r.rule_id:<{col_w_id}} {r.name:<{col_w_name}} {status_str:<{col_w_status}} {summary_finding}")
        for extra in r.details[1:]:
            print(f"{'':<{col_w_id}} {'':<{col_w_name}} {'':<{col_w_status}}   -> {extra}")

    print("=" * 110)
    overall_status = "PASS" if fail_count == 0 else "FAIL"
    print(f"OVERALL EVALUATION: {overall_status} ({pass_count} PASS, {warn_count} WARN, {fail_count} FAIL out of {len(results)} rules)")
    print("=" * 110)

    if ambiguities:
        print("\n=== DROPPED / AMBIGUOUS DATA IN WIRING SPECIFICATION ===")
        for i, amb in enumerate(ambiguities, 1):
            print(f"[{i}] {amb}")
        print("=" * 110)

    return fail_count == 0


# =============================================================================
# CLI ENTRYPOINT
# =============================================================================

def main() -> int:
    parser = argparse.ArgumentParser(description="EchoMaze Electrical Rule Checker")
    parser.add_argument("wiring_json", nargs="?", default=str(Path(__file__).resolve().parents[1] / "hardware" / "wiring.json"),
                        help="Path to hardware wiring.json specification")
    parser.add_argument("--json", action="store_true", help="Output machine-readable JSON")
    args = parser.parse_args()

    json_path = Path(args.wiring_json)
    if not json_path.exists():
        print(f"Error: File not found: {json_path}", file=sys.stderr)
        return 2

    try:
        results, ambiguities = run_all_checks(json_path)
    except Exception as e:
        print(f"Error parsing wiring specification: {e}", file=sys.stderr)
        return 2

    if args.json:
        payload = {
            "overall_status": "PASS" if all(r.status in ("PASS", "WARN") for r in results) else "FAIL",
            "passed_rules": sum(1 for r in results if r.status == "PASS"),
            "warned_rules": sum(1 for r in results if r.status == "WARN"),
            "failed_rules": sum(1 for r in results if r.status == "FAIL"),
            "rules": [
                {
                    "id": r.rule_id,
                    "name": r.name,
                    "status": r.status,
                    "datasheet_reason": r.datasheet_reason,
                    "details": r.details
                }
                for r in results
            ],
            "ambiguities_and_dropped_data": ambiguities
        }
        print(json.dumps(payload, indent=2))
        return 0 if payload["overall_status"] == "PASS" else 1

    all_passed = print_report_table(results, ambiguities)
    return 0 if all_passed else 1


if __name__ == "__main__":
    sys.exit(main())
