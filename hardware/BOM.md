# EchoMaze BOM — v3.1.0 (current)

| Part | Qty | Notes |
|---|---|---|
| ESP32-S (ESP-WROOM-32) 38-pin board | 1 | |
| L298N motor driver | 1 | a single driver: left pair on OUT1/OUT2, right pair on OUT3/OUT4 |
| TT gear motors + wheels | 4 | |
| HC-SR04 distance sensors | 3 | |
| MPU-6050 (GY-521) | 1 | |
| 18650 Li-ion 3.7 V 1200 mAh | 6 | wired 2S3P (7.4 V nominal, 3600 mAh) |
| 2-cell series holders | 3 | all 3 joined in parallel; never red-to-black between holders |
| On/off switch ≥ 3 A DC | 1 | between pack + and the L298N 12 V input |
| Half-size breadboard (30 rows) | 1 | |
| Resistors: 4 × 1k, 3 × 2k (or 2.2k), 1 × 100k, 1 × 33k, 3 × 10k | 12 | resistor kit (horn adds 1 × 1k, 1 × 10k) |
| Horn: 5 V active buzzer, 12 mm (e.g. TMB12A05) | 1 | owned; peel off the wash sticker |
| Horn: NPN transistor S8050 or PN2222A (TO-92) | 1 | any small NPN rated ≥ 100 mA |
| Horn: diode 1N4148 or 1N4007 | 1 | across the buzzer, stripe to 5 V |
| Jumpers: 25 female-male, 9 female-female, 5 male-male (+ spares) | 39 | horn adds 3 female-male, 1 male-male |

Wiring: [`WIRING.md`](WIRING.md) and the interactive [`wiring-guide.html`](wiring-guide.html). Bring-up: [`BRINGUP.md`](BRINGUP.md).
