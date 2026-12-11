#!/usr/bin/env python3
"""
The wiring guide (hardware/wiring-guide.html) must describe exactly the car the firmware drives.

Reads ONLY the generated page (its embedded data, i.e. what the owner sees) and the firmware sources, and follows
every jumper through breadboard strips and resistors to the module pin it finally reaches. Then checks:
  * every pin constant in firmware_esp32/include/pins.h reaches the module pin the firmware drivers use it for,
    with the protection parts the firmware assumes (echo 1k/2k dividers, 100k/33k battery divider, 10k pull-downs);
  * no ESP32 GPIO is wired that the firmware does not know about, and no firmware pin is left unwired;
  * power: 5 V rail from the L298N regulator feeds ESP32 5V + sonars, 3.3 V rail from the ESP32 feeds only the IMU,
    one common ground, the two red rails never joined;
  * motors: both left motors on OUT1/OUT2, both right motors on OUT3/OUT4, with the polarity that makes the
    firmware's "positive = forward" turn all four wheels forward (right motors are mounted mirrored);
  * battery thresholds and the divider ratio on the page equal the firmware's.
Run: python3 -m pytest -q tools/tests/test_guide_matches_code.py
"""

import json
import re
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
HTML = REPO / "hardware" / "wiring-guide.html"
PINS_H = REPO / "firmware_esp32" / "include" / "pins.h"
HAL = REPO / "firmware_esp32" / "src" / "hal_esp32"
BATT_MON = REPO / "firmware_esp32" / "lib" / "core" / "battery_monitor.h"
TEMPLATE = REPO / "tools" / "wiring_guide_template.html"

RES_OHMS = {"1k": 1_000, "2k": 2_000, "10k": 10_000, "33k": 33_000, "100k": 100_000}


def page_data():
    html = HTML.read_text(encoding="utf-8")
    m = re.search(r"const D = (\{.*?\});\nconst STEPS", html, re.S)
    assert m, "embedded data not found in the page"
    return json.loads(m.group(1).replace("<\\/", "</"))


def pins_h():
    src = PINS_H.read_text(encoding="utf-8")
    return {k: int(v) for k, v in re.findall(r"constexpr\s+\w+\s+(PIN_\w+|BATTERY_\w+)\s*=\s*(\d+)", src)}


def gpio_of(label):
    return {"SVP": 36, "SVN": 39}.get(label) or (int(label[1:]) if re.fullmatch(r"P\d+", label) else None)


class Board:
    """Union-find over places: a breadboard strip joins its holes, a wire joins its two ends; resistors are kept apart."""

    def __init__(self, steps):
        self.parent = {}
        self.res = []      # (node_a, node_b, ohms, step)
        self.wires = []    # (a, b, step)
        for s in steps:
            if s.get("kind") not in ("wire", "resistor") or not s.get("a"):
                continue
            a, b = s["a"], s["b"]
            if s["kind"] == "resistor":
                self.res.append((a, b, RES_OHMS[s["resistor"]["value"]], s["n"]))
                self.find(a); self.find(b)
                continue
            self.wires.append((a, b, s["n"]))
            self.union(a, b)
            if a.startswith("motor_"):  # the motor's own black lead goes into the neighbouring screw (as the page draws it)
                blk = a.split(":")[0] + ":black"
                self.wires.append((blk, "l298n:OUT2" if b == "l298n:OUT1" else "l298n:OUT3", s["n"]))
        for pl in list(self.parent):
            self.union(pl, self.strip(pl))
        self.union("l298n:5V", "l298n:5V")  # keep names present
        # the switch is closed when the car runs; the battery black is ground
        self.union("switch:pin 1", "switch:pin 2")

    @staticmethod
    def strip(pl):
        kind, _, p = pl.partition(":")
        if kind == "bb":
            return f"strip:{p[1:]}{'L' if p[0] <= 'e' else 'R'}"
        if kind == "rail":
            return f"strip:rail{p.split('@')[0]}"
        return pl

    def find(self, x):
        self.parent.setdefault(x, x)
        while self.parent[x] != x:
            self.parent[x] = self.parent[self.parent[x]]
            x = self.parent[x]
        return x

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.parent[ra] = rb

    def net(self, pl):
        r = self.find(pl)
        return {p for p in self.parent if self.find(p) == r and not p.startswith("strip:")}

    def resistors_on(self, pl):
        r = self.find(pl)
        out = []
        for a, b, ohms, n in self.res:
            if self.find(a) == r:
                out.append((ohms, b, n))
            elif self.find(b) == r:
                out.append((ohms, a, n))
        return out


class TestGuideMatchesCode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = page_data()
        cls.steps = cls.d["steps"]
        cls.pins = pins_h()
        cls.bb = Board(cls.steps)
        cls.gnd = cls.bb.net("l298n:GND")
        cls.v5 = cls.bb.net("l298n:5V")
        cls.v33 = cls.bb.net("esp32:3V3")
        cls.vbat = cls.bb.net("l298n:12V")

    def esp(self, gpio):
        for side in ("left", "right"):
            for lab in self.d["header"][side]:
                if gpio_of(lab) == gpio:
                    return "esp32:" + lab
        self.fail(f"GPIO{gpio} is not on the page's ESP32 header map")

    # ---- every firmware pin reaches the right module pin ----
    def test_motor_control_pins(self):
        want = {"PIN_MOTOR_L_PWM": "l298n:ENA", "PIN_MOTOR_L_IN1": "l298n:IN1", "PIN_MOTOR_L_IN2": "l298n:IN2",
                "PIN_MOTOR_R_PWM": "l298n:ENB", "PIN_MOTOR_R_IN1": "l298n:IN3", "PIN_MOTOR_R_IN2": "l298n:IN4"}
        for const, target in want.items():
            net = self.bb.net(self.esp(self.pins[const]))
            self.assertIn(target, net, f"{const}=GPIO{self.pins[const]} does not reach {target} on the page (net {sorted(net)})")
            mods = {p for p in net if not p.startswith(("bb:", "rail:", "esp32:"))}
            self.assertEqual(mods, {target}, f"{const} also touches {mods - {target}}")
        for en in ("l298n:ENA", "l298n:ENB"):
            pd = [(o, other) for o, other, _ in self.bb.resistors_on(en)]
            self.assertTrue(any(o == 10_000 and other in self.gnd or self.bb.find(other) == self.bb.find("l298n:GND") for o, other in pd),
                            f"{en} has no 10k pull-down to GND on the page: {pd}")

    def test_sonars_and_echo_dividers(self):
        for side in ("FRONT", "LEFT", "RIGHT"):
            sonar = "sonar_" + side.lower()
            trig = self.esp(self.pins[f"PIN_SONAR_{side}_TRIG"])
            self.assertIn(f"{sonar}:TRIG", self.bb.net(trig), f"{side} TRIG pin is not wired to {sonar}:TRIG")
            echo_pin = self.esp(self.pins[f"PIN_SONAR_{side}_ECHO"])
            pin_net = self.bb.net(echo_pin)
            self.assertNotIn(f"{sonar}:ECHO", pin_net, f"{side} ECHO (5 V) is wired straight to the ESP32 pin")
            rs = self.bb.resistors_on(echo_pin)
            to_echo = [o for o, other, _ in rs if f"{sonar}:ECHO" in self.bb.net(other)]
            to_gnd = [o for o, other, _ in rs if self.bb.find(other) == self.bb.find("l298n:GND")]
            self.assertEqual(to_echo, [1_000], f"{side}: expected 1k from ECHO to the pin, got {rs}")
            self.assertEqual(to_gnd, [2_000], f"{side}: expected 2k from the pin to GND, got {rs}")
            self.assertIn(f"{sonar}:VCC", self.v5, f"{side} sonar VCC is not on 5 V")
            self.assertIn(f"{sonar}:GND", self.gnd, f"{side} sonar GND is not on ground")
        src = (HAL / "esp32_sonar.cpp").read_text(encoding="utf-8")
        for side in ("FRONT", "LEFT", "RIGHT"):
            # TRIG then ECHO of the same side must lead the call; trailing args (e.g. Kalman R) are allowed.
            self.assertRegex(src, rf"\b{side.lower()}_\.init\(\s*PIN_SONAR_{side}_TRIG\s*,\s*PIN_SONAR_{side}_ECHO\s*[,)]")

    def test_imu(self):
        self.assertIn("imu:SDA", self.bb.net(self.esp(self.pins["PIN_I2C_SDA"])))
        self.assertIn("imu:SCL", self.bb.net(self.esp(self.pins["PIN_I2C_SCL"])))
        self.assertIn("imu:VCC", self.v33, "IMU VCC must be on the 3.3 V rail")
        self.assertIn("imu:GND", self.gnd)
        self.assertIn("Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL", (HAL / "esp32_imu.cpp").read_text(encoding="utf-8"))
        wired = {p for a, b, _ in self.bb.wires for p in (a, b) if p.startswith("imu:")}
        self.assertEqual(wired, {"imu:VCC", "imu:GND", "imu:SDA", "imu:SCL"}, "AD0/XDA/XCL/INT must stay open (address 0x68)")

    def test_battery_sense_matches_firmware_formula(self):
        pin = self.esp(self.pins["PIN_BATTERY_SENSE"])
        rs = self.bb.resistors_on(pin)
        top = [o for o, other, _ in rs if self.bb.find(other) == self.bb.find("l298n:12V")]
        bot = [o for o, other, _ in rs if self.bb.find(other) == self.bb.find("l298n:GND")]
        self.assertEqual((top, bot), ([100_000], [33_000]), f"battery divider on the page: {rs}")
        src = (HAL / "esp32_battery.cpp").read_text(encoding="utf-8")
        self.assertIn("(pinMv * 133) / 33", src, "firmware divider formula changed: re-check the page")
        self.assertEqual((top[0] + bot[0]) // 1000, 133)
        mon = BATT_MON.read_text(encoding="utf-8")
        warn = int(re.search(r"WARN_THRESHOLD_MV\s*=\s*(\d+)", mon).group(1))
        cut = int(re.search(r"CUTOFF_THRESHOLD_MV\s*=\s*(\d+)", mon).group(1))
        self.assertEqual((self.d["battery"]["warn"], self.d["battery"]["stop"]), (warn / 1000, cut / 1000))
        self.assertEqual((self.pins["BATTERY_WARN_MV"], self.pins["BATTERY_DISARM_MV"]), (warn, cut))

    # ---- nothing extra, nothing missing ----
    def test_no_unknown_gpio_and_none_missing(self):
        fw = {v for k, v in self.pins.items() if k.startswith("PIN_")}
        used = set()
        for a, b, _ in self.bb.wires:
            for p in (a, b):
                if p.startswith("esp32:"):
                    lab = p.split(":", 1)[1]
                    if lab in ("5V", "3V3", "GND"):
                        continue
                    used.add(gpio_of(lab))
        self.assertEqual(used, fw, f"page-only GPIOs {sorted(used - fw)}, firmware-only GPIOs {sorted(fw - used)}")
        for k, v in self.pins.items():
            if k.startswith("PIN_"):
                self.assertNotIn(v, (6, 7, 8, 9, 10, 11), f"{k} on a flash pin")

    def test_page_pin_table_equals_pins_h(self):
        for row in self.d["pins"]:
            self.assertEqual(row["gpio"], self.pins[row["key"]], row)
            self.assertEqual(gpio_of(row["label"]), row["gpio"], row)

    # ---- power ----
    def test_power_rails(self):
        self.assertIn("esp32:5V", self.v5, "ESP32 5V pin must take the L298N 5 V")
        self.assertIn("esp32:GND", self.gnd)
        self.assertIn("battery:black", self.gnd)
        self.assertIn("battery:red", self.vbat, "battery + must reach the L298N 12V through the switch")
        self.assertNotEqual(self.bb.find("l298n:5V"), self.bb.find("esp32:3V3"), "5 V and 3.3 V rails are joined")
        self.assertNotEqual(self.bb.find("l298n:5V"), self.bb.find("l298n:GND"), "5 V shorted to ground")
        self.assertNotEqual(self.bb.find("l298n:12V"), self.bb.find("l298n:5V"), "battery shorted to 5 V")
        self.assertEqual({p for p in self.v33 if not p.startswith(("bb:", "rail:"))}, {"esp32:3V3", "imu:VCC"},
                         "only the IMU may hang on the ESP32 3.3 V pin")
        # the battery wire to the switch must not bypass it (switch opened -> 12V loses the battery)
        self.assertNotIn("battery:red", {p for a, b, _ in self.bb.wires if a == "battery:red" or b == "battery:red" for p in (a, b)} & {"l298n:12V"})

    # ---- motors ----
    def test_motor_sides_and_polarity(self):
        screws = {}
        for a, b, n in self.bb.wires:
            if a.startswith("motor_"):
                screws[a] = b
        want = {"motor_left_front": ("OUT1", "OUT2"), "motor_left_rear": ("OUT1", "OUT2"),
                "motor_right_front": ("OUT4", "OUT3"), "motor_right_rear": ("OUT4", "OUT3")}
        for m, (red, black) in want.items():
            self.assertEqual(screws.get(m + ":red"), "l298n:" + red, f"{m} red lead")
            self.assertEqual(screws.get(m + ":black"), "l298n:" + black, f"{m} black lead")
        # firmware: positive command -> IN1 HIGH / IN2 LOW (left) and IN3 HIGH / IN4 LOW (right) -> OUT1 and OUT3 go +.
        src = (HAL / "esp32_motors.cpp").read_text(encoding="utf-8")
        self.assertRegex(src, r"if \(left > 0\) \{\s*digitalWrite\(PIN_MOTOR_L_IN1, HIGH\);\s*digitalWrite\(PIN_MOTOR_L_IN2, LOW\);")
        self.assertRegex(src, r"if \(right > 0\) \{\s*digitalWrite\(PIN_MOTOR_R_IN1, HIGH\);\s*digitalWrite\(PIN_MOTOR_R_IN2, LOW\);")
        # so on "forward": left reds see +, right reds see - (mirrored mounting turns that into forward on the right side)
        for side_l in ("motor_left_front", "motor_left_rear"):
            self.assertEqual(screws[side_l + ":red"], "l298n:OUT1")
        for side_r in ("motor_right_front", "motor_right_rear"):
            self.assertEqual(screws[side_r + ":red"], "l298n:OUT4")
        # the page's drawing derives the black leads the same way this test does
        tpl = TEMPLATE.read_text(encoding="utf-8")
        self.assertIn('b:s.b === "l298n:OUT1" ? "l298n:OUT2" : "l298n:OUT3"', tpl)
        # the step words agree with the drawing
        for s in self.steps:
            if s.get("a", "") and s["a"].startswith("motor_"):
                txt = " ".join(s.get("say", []))
                red, black = want[s["a"].split(":")[0]]
                self.assertIn(f"red wire into screw {red}", txt, s["title"])
                self.assertIn(f"black wire into screw {black}", txt, s["title"])


if __name__ == "__main__":
    unittest.main()
