#!/usr/bin/env python3
"""
build_wiring_guide.py - build hardware/wiring-guide.html from hardware/wiring.json (v3.x).

The page is a beginner, one-wire-at-a-time build guide. Everything it shows comes from wiring.json:
  * build_plan.steps      -> the step-by-step cards (exact breadboard hole / ESP32 pin / module pin per wire)
  * build_plan.esp32_header -> the ESP32-S 38-pin map with the P-labels
  * firmware_pins          -> the pin summary (must agree with firmware_esp32/include/pins.h)
  * connections            -> every logical connection must be covered by >= 1 step (checked here and in tests)

The v2.x generator (two L298N boards, part photos) is kept in tools/legacy/build_wiring_guide_v2.py.

Usage: python3 tools/build_wiring_guide.py [--wiring-file hardware/wiring.json] [--output hardware/wiring-guide.html]
"""

import argparse
import html
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent

SOURCES = [
    ("MPU-6050 with ESP32: VCC 3.3 V, SDA = GPIO21, SCL = GPIO22", "https://randomnerdtutorials.com/esp32-mpu-6050-accelerometer-gyroscope-arduino/"),
    ("MPU-6050 breakout: onboard regulator and I2C pull-ups", "https://learn.adafruit.com/mpu6050-6-dof-accelerometer-and-gyro"),
    ("L298N module: 5V-EN jumper, onboard 78M05, about 7-12 V input", "https://lastminuteengineers.com/l298n-dc-stepper-driver-arduino-tutorial/"),
    ("L298N module pins and jumpers", "https://docs.sunfounder.com/projects/sf-components/en/latest/component_l298n_module.html"),
    ("HC-SR04 ECHO is 5 V: use a divider before an ESP32 pin", "https://mischianti.org/hc-sr04-ultrasonic-sensor-with-esp32-and-arduino-complete-guide/"),
    ("ESP32 pin reference: strapping pins, input-only pins 34-39, flash pins", "https://lastminuteengineers.com/esp32-pinout-reference/"),
    ("38-pin ESP32 is too wide for a normal breadboard", "https://forum.dronebotworkshop.com/esp32-esp8266/38-pin-esp32-development-board-my-experience/"),
    ("TT motor: about 150-200 mA without load, 3-6 V", "https://www.adafruit.com/product/3777"),
    ("ESP32 resets when motors start: a supply that sags", "https://forum.arduino.cc/t/my-esp32-keeps-resetting-when-the-motors-start/1281735"),
    ("Series and parallel cells: match voltages before joining in parallel", "https://www.cadex.com/blog/post/bu-summarized-series-and-parallel-battery-configurations"),
    ("Buzzer drive circuits: active (indicator) vs passive, NPN switch, flyback diode", "https://www.sameskydevices.com/blog/buzzer-basics-technologies-tones-and-driving-circuits"),
    ("5 V 12 mm active magnetic buzzer TMB12A05: 4-8 V, 30 mA", "https://jlcpcb.com/partdetail/YUEXIN-TMB12A05/C781860"),
    ("Buzzer wash label: keeps cleaning liquid out, remove after washing", "https://forum.digikey.com/t/washing-recommendations-on-this-part/69472"),
    ("ESP32 strapping pins are GPIO0, 2, 5, 12, 15 (GPIO26 is free)", "https://docs.espressif.com/projects/esp-idf/en/v5.3.1/esp32/api-reference/peripherals/gpio.html"),
]

JUMPER_WORDS = ("female-male", "female-female", "male-male")


def load(path: Path) -> dict:
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def validate(d: dict) -> None:
    plan = d.get("build_plan") or {}
    steps = plan.get("steps") or []
    if not steps:
        raise SystemExit("wiring.json has no build_plan.steps")
    n_conn = len(d["connections"])
    covered = {c for s in steps for c in s.get("covers", [])}
    bad = [c for c in covered if not (0 <= c < n_conn)]
    missing = [i for i in range(n_conn) if i not in covered]
    if bad or missing:
        raise SystemExit(f"build_plan does not match connections: bad refs {bad}, uncovered {missing}")
    header = plan["esp32_header"]["left"] + plan["esp32_header"]["right"]
    for s in steps:
        for end in (s.get("a"), s.get("b")):
            if end and end.startswith("esp32:") and end.split(":", 1)[1] not in header:
                raise SystemExit(f"step {s['n']}: ESP32 pin {end} is not on the header map")


def counts(steps: list) -> dict:
    jumpers = {k: 0 for k in JUMPER_WORDS}
    resistors = {}
    for s in steps:
        if s.get("jumper") in jumpers:
            jumpers[s["jumper"]] += 1
        if s.get("resistor"):
            r = s["resistor"]
            key = r["value"]
            resistors.setdefault(key, {"value": key, "bands": r["bands"], "qty": 0})
            resistors[key]["qty"] += 1
    return {"jumpers": jumpers, "resistors": list(resistors.values())}


def gpio_label(n: int) -> str:
    return {36: "SVP", 39: "SVN"}.get(n, f"P{n}")


PIN_ROWS = [
    ("PIN_MOTOR_L_PWM", "L298N ENA (left motors speed)"), ("PIN_MOTOR_L_IN1", "L298N IN1 (left direction)"),
    ("PIN_MOTOR_L_IN2", "L298N IN2 (left direction)"), ("PIN_MOTOR_R_IN1", "L298N IN3 (right direction)"),
    ("PIN_MOTOR_R_IN2", "L298N IN4 (right direction)"), ("PIN_MOTOR_R_PWM", "L298N ENB (right motors speed)"),
    ("PIN_SONAR_FRONT_TRIG", "Front sensor TRIG"), ("PIN_SONAR_FRONT_ECHO", "Front sensor ECHO (through 1k/2k)"),
    ("PIN_SONAR_LEFT_TRIG", "Left sensor TRIG"), ("PIN_SONAR_LEFT_ECHO", "Left sensor ECHO (through 1k/2k)"),
    ("PIN_SONAR_RIGHT_TRIG", "Right sensor TRIG"), ("PIN_SONAR_RIGHT_ECHO", "Right sensor ECHO (through 1k/2k)"),
    ("PIN_I2C_SDA", "IMU SDA"), ("PIN_I2C_SCL", "IMU SCL"), ("PIN_BATTERY_SENSE", "Battery level (through 100k/33k)"),
    ("PIN_BUZZER", "Horn: 1k -> NPN base (buzzer on 5 V)"),
]


def build_html(d: dict) -> str:
    validate(d)
    plan = d["build_plan"]
    steps = plan["steps"]
    c = counts(steps)
    fp = d["firmware_pins"]
    pin_table = [{"label": gpio_label(fp[k]), "gpio": fp[k], "to": why, "key": k} for k, why in PIN_ROWS]
    data = {
        "version": d["version"], "steps": steps, "header": plan["esp32_header"], "counts": c,
        "pins": pin_table, "sources": [{"t": t, "u": u} for t, u in SOURCES],
        "battery": {"nominal": 7.4, "full": 8.4, "warn": fp.get("BATTERY_VOLTAGE_WARN_MV", 7200) / 1000,
                    "stop": fp.get("BATTERY_VOLTAGE_DISARM_MV", 7000) / 1000},
    }
    payload = json.dumps(data, ensure_ascii=False).replace("</", "<\\/")
    page = TEMPLATE.replace("__DATA__", payload).replace("__VERSION__", html.escape(d["version"]))
    return page


TEMPLATE = (Path(__file__).resolve().parent / "wiring_guide_template.html").read_text(encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--wiring-file", type=Path, default=REPO / "hardware" / "wiring.json")
    ap.add_argument("--output", type=Path, default=REPO / "hardware" / "wiring-guide.html")
    args = ap.parse_args()
    page = build_html(load(args.wiring_file))
    args.output.write_text(page, encoding="utf-8")
    print(f"[build_wiring_guide] wrote {args.output} ({len(page)//1024} KB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
