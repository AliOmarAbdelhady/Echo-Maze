# EchoMaze wiring — v3.1.0 (simplest single-L298N build + horn)

**Authority:** `wiring.json` v3.1.0. `firmware_esp32/include/pins.h` is generated from it by
`tools/gen_pins.py`. The beginner step-by-step guide `wiring-guide.html` is generated from it by
`tools/build_wiring_guide.py`: 70 steps, every wire with its exact breadboard hole, ESP32 pin and module pin.
The v2.2.1 two-driver documents are kept in `legacy/`.

## The design in one paragraph
6 × 18650 cells (3.7 V, 1200 mAh) in **three two-cell series holders, joined in parallel** (2S3P) = 7.4 V, 3600 mAh → on/off switch → **one** L298N
(`12V` screw). Both **left** motors in parallel on `OUT1/OUT2`, both **right** motors in parallel on `OUT3/OUT4`.
5V-EN jumper ON: the L298N's 78M05 makes 5 V → breadboard LEFT red line → ESP32 `5V` (VIN) + 3 × HC-SR04.
ESP32 `3V3` → breadboard RIGHT red line → MPU-6050. One common ground (both blue lines joined).
The ESP32 (38-pin, too wide for a breadboard) sits next to the breadboard; all its wires are jumpers.

## ESP32-S pin table (board silkscreen labels)
| Board label | GPIO | Goes to | Note |
|---|---|---|---|
| P18 | 18 | breadboard f20 → L298N **ENA** (+10k to GND) | left motors speed (PWM) |
| P23 | 23 | L298N **IN1** | left direction |
| P25 | 25 | L298N **IN2** | left direction |
| P4  | 4  | L298N **IN3** | right direction |
| P13 | 13 | L298N **IN4** | right direction |
| P19 | 19 | breadboard f24 → L298N **ENB** (+10k to GND) | right motors speed (PWM) |
| P32 / P34 | 32 / 34 | front HC-SR04 TRIG / ECHO via 1k/2k (rows 2/4) | |
| P33 / P35 | 33 / 35 | left HC-SR04 TRIG / ECHO via 1k/2k (rows 8/10) | |
| P14 / SVP | 14 / 36 | right HC-SR04 TRIG / ECHO via 1k/2k (rows 14/16) | |
| P21 / P22 | 21 / 22 | MPU-6050 SDA / SCL | I2C, address 0x68 |
| SVN | 39 | battery divider 100k/33k middle (rows 3/6) | firmware WARN 7.2 V, DISARM 7.0 V |
| P26 | 26 | breadboard e18 → 1k → NPN base (row 21, +10k to GND) | horn: HIGH = buzzer on |
| 5V (VIN), GND, 3V3 | — | LEFT red line, LEFT blue line, RIGHT red line | |

Not used: P0, P2, P5, P12, P15 (strapping), SD0–SD3/CMD/CLK (flash), TX/RX, P16/P17, P27.

## Horn (v3.1.0)
A 5 V **active** buzzer (12 mm, sealed) is the car horn. It sounds by itself on plain DC, but it needs
4–8 V and about 30 mA, and a 3.3 V ESP32 pin cannot supply that, so an NPN transistor switches it:

```
5V line ──┬──────────── buzzer + 
          │             buzzer − ──┐
          └─|<|── diode ───────────┤ (row 22, collector)
P26 ── e18 … 1k … row 21 (base) ── NPN (S8050 / PN2222A, E-B-C in c20/c21/c22)
               row 21 ── 10k ── GND        emitter row 20 ── GND
```
- Peel off the paper sticker ("remove seal after washing"): it only keeps cleaning liquid out while
  boards are washed in the factory, and leaving it on makes the horn quieter.
- The 10k base pull-down keeps the horn silent while P26 floats during boot; the diode (stripe to 5 V)
  catches the coil kick when the transistor switches off.
- Check your transistor's pin order: S8050 and PN2222A are E-B-C with the flat face towards you,
  P2N2222A and BC547 are C-B-E.
- Firmware: `CMD_HORN` (protocol v2.4) with a 400 ms lease renewed every 150 ms while the app button is held.

## Why each part stays (and what was removed)
- **Removed vs v2.2.1:** the second L298N, the IN1↔IN3 / IN2↔IN4 cross-jumpers, 2 of the 4 pull-downs,
  2 PWM pins (P26/P27). Firmware: one LEDC PWM per side (`esp32_motors.cpp`); it already drove both motors
  of a side with the same duty and direction.
- **ECHO dividers (1k/2k):** HC-SR04 ECHO is 5 V and ESP32 GPIOs are not 5 V tolerant (3.33 V ≤ 3.6 V abs max).
- **Battery divider (100k/33k):** the firmware's WARN/DISARM protects the unprotected Li-ion cells.
- **10k ENA/ENB pull-downs:** hold the bridge off while the ESP32 GPIOs float during boot.
- **MPU-6050 on 3.3 V:** valid for every breakout (the GY-521's LDO also accepts 5 V); keeps SDA/SCL at 3.3 V.
  AD0 open (GY-521 pull-down → 0x68), XDA/XCL/INT open (firmware polls over I2C).
- **2S3P, not 3S/4S:** motion is calibrated at 7.4 V; >12 V overheats the 78M05 and over-drives the 6 V TT
  motors. 2P halves the sag and doubles run time. Match cell voltages (≤0.05 V) before paralleling.

## Remaining risks (accepted design decisions)
No fuse, no bulk capacitor, no buck module. If the ESP32 resets when the motors start, charge the cells
(resting < 7.4 V) — a 470 µF capacitor across the L298N 12V/GND screws is the cheapest fix if it persists.
Two TT motors per L298N channel: fine while driving (~0.2–0.5 A each); avoid long stalls against a wall.
L298N ENA/ENB pin order differs between boards: the guide finds the signal pin with a multimeter.
