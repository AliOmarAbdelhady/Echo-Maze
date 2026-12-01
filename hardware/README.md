# Hardware

The physical robot: an ESP32 (ESP-WROOM-32, 38-pin DevKit), one L298N dual H-bridge driving four TT gear
motors (left pair / right pair), three HC-SR04 ultrasonic rangefinders (front, left, right), an MPU-6050 IMU,
and a 2S3P 18650 pack (7.4 V nominal) through an on/off switch.

**Single source of truth: [`wiring.json`](wiring.json) (v3.0.0).** Its `firmware_pins` block generates
[`firmware_esp32/include/pins.h`](../firmware_esp32/include/pins.h) via `tools/gen_pins.py`; nothing else may
invent pins or nets. The human-readable documents restate the same contract.

| File | What it is |
|---|---|
| [`wiring.json`](wiring.json) | Machine-readable wiring contract: components, pins, nets, power rails, dropout/thermal audit, assembly steps, `firmware_pins`. |
| [`WIRING.md`](WIRING.md) | Wiring specification and power architecture. |
| [`BOM.md`](BOM.md) | Bill of materials. |
| [`MAZE.md`](MAZE.md) | Physical maze: 350 mm cell interior, 365 mm pitch, ≥ 15 cm walls, sonar mounting and timing. |
| [`BRINGUP.md`](BRINGUP.md) | Staged first power-on, flashing, sensor/motor checks and calibration. Read the safety notes first. |
| [`wiring-guide.html`](wiring-guide.html) | Self-contained, step-by-step visual wiring guide, generated from `wiring.json`. |
| [`assets/`](assets/) | Fritzing part artwork used by the guide ([CC-BY-SA 3.0, see `ATTRIBUTION.md`](assets/ATTRIBUTION.md)). |

## Checks

```bash
python3 tools/check_wiring.py hardware/wiring.json   # electrical rule check -> PASS
python3 tools/gen_pins.py                            # pins.h must regenerate byte-identical
python3 tools/build_wiring_guide.py                  # regenerate wiring-guide.html
```

CI runs the first two on every change (see `.github/workflows/ci.yml`).

## Safety

- Never connect USB and the battery at the same time. Flash with the battery unplugged.
- Keep a hand on the battery switch during the first motor tests; the web/mobile **E-STOP** commands zero PWM.
- Stop driving and recharge at **7.7 V resting**: below that the L298N's 78M05 regulator drops out under motor
  load. The firmware warns at 7.2 V and disarms at 7.0 V.
