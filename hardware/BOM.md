# EchoMaze BOM — v3.0.0 (current)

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
| Resistors: 3 × 1k, 3 × 2k (or 2.2k), 1 × 100k, 1 × 33k, 2 × 10k | 10 | resistor kit |
| Jumpers: 22 female-male, 9 female-female, 4 male-male (+ spares) | 35 | |

Wiring: [`WIRING.md`](WIRING.md) and the interactive [`wiring-guide.html`](wiring-guide.html). Bring-up: [`BRINGUP.md`](BRINGUP.md).
