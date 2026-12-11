# Real-car bring-up: problems log

The first bring-up of the real car took place on 2026-12-03. This log lists each problem, its cause, its fix, and its current status.
Wi-Fi credentials appear only in the gitignored `firmware_esp32/include/secrets.h`. They are not repeated here.

## Solved

| # | Problem | Root cause | Fix | Verified |
|---|---|---|---|---|
| 1 | Unsafe flashing setup | The ESP32 5V pin was wired to the L298N 5V rail while USB was plugged in. USB can backfeed the 78M05. | During USB work, pull the ESP32 5V wire. Never connect USB and battery 5V at the same time. | Yes |
| 2 | IMU LED weak, IMU not detected | The IMU GND path through the breadboard rail was broken. | Wire IMU VCC directly to ESP32 3V3 and IMU GND directly to ESP32 GND. | Yes (LED bright, I2C OK) |
| 3 | ESP32 did not join Wi-Fi | The SSID case was wrong, and it named the 5 GHz network. The ESP32 supports 2.4 GHz only. | Use the exact 2.4 GHz SSID in `secrets.h`. | Yes, got an IP on USB |
| 4 | Laptop gave "No route to host" to the car | macOS Local Network privacy blocked the app. | Allow Local Network access for the terminal app in System Settings. | Yes |
| 5 | ESP32 rebooted as soon as a client connected | The `comms_core0` task overflowed its stack: large `proto::Frame` objects were on the stack, and lwIP TX runs in the caller task. | Raised the stack to 16 KB, made the frame and wire buffers static, and added a stack low-water log (`src/main.cpp`). | Ran 2 min with a client on USB power, no reset |
| 6 | Motors did not move in the forward test | The front sonar was invalid, so the forward obstacle gate refused the command. This is by design. | None needed. Use reverse/pivot to test motors, or fix the front sonar first. | Behaviour confirmed in code |
| 7 | Weak LED after rewiring | A wire was connected wrongly. | The user corrected it. The 5V rail measured 4.9 V and 3V3 measured 3.3 V. | Yes |
| 8 | Android app missing | No build had been made yet. | Built with Expo prebuild + Gradle `assembleRelease` (JDK 17) and installed with adb. | Installed |

## Not solved yet

| # | Problem | What we know | Next step |
|---|---|---|---|
| A | **On battery power, the car is not reachable on Wi-Fi** (no STA IP, no SoftAP seen) | The NVS boot diagnostics show that the battery boot reached stage 6 (running) with reset reason POWERON, so there was no reset loop. The ESP32, sonars and IMU all run from the L298N 78M05 (about 500 mA max). ESP32 Wi-Fi TX draws short 300–500 mA peaks. There is no bulk capacitor on the 5V rail. | Read the stored `[Boot] previous boot network` and `last status` lines over USB. If Wi-Fi failed: add 470–1000 µF on 5V–GND and 10 µF + 100 nF at the ESP32. Best fix: a separate 5V buck converter for the ESP32. |
| B | **IMU is off when the ESP32 is powered from the H-bridge 5V** | The IMU gets its power from the ESP32 3V3 pin. Earlier, 3V3 measured 3.3 V. This most likely means the IMU VCC or GND jumper was moved during rewiring. | Check IMU VCC → ESP32 3V3 and IMU GND → ESP32 GND. Then measure 3.3 V across the IMU VCC and GND pins. |
| C | Battery voltage always reads 7400 mV | Firmware bug: `esp32_battery.cpp` returns the default `lastMv_ = 7400` when the ADC reads 0. A zero reading most likely means the divider is not connected. | **Operator decision 2026-12-03:** no divider is fitted, so the check is skipped in the ESP32 build (`-D ECHOMAZE_BENCH_NO_BATTERY_SENSE` in `env:esp32dev`). It reports a fixed 7400 mV and the cut-off cannot trip. Watch the pack by hand. Wire the divider and remove the flag before any unattended run. |
| D | Front and right sonars give no echo (65535) | The left sonar works (46–48 mm). | Check TRIG/ECHO for those two sensors against `hardware/wiring.json`, and their 5V and GND. |
| E | Motors not yet seen moving | Blocked by A and D. | Run a reverse/pivot test with the car lifted once the link is stable on battery. |
| F | User reports the app is "old version" | No details yet. | Compare the screens with `apps/mobile`. Rebuild if needed. |
| G | Gyro bias about 24 °/s | It is stable, and boot calibration removes it. | Watch for drift during turns. |

| H | ESP32 browns out on the L298N 78M05 5V (about 170 BROWNOUT resets, or Wi-Fi joins and then the board goes dark) | The 78M05 cannot hold the ESP32 during boot and Wi-Fi peaks | **Workaround in use:** power the ESP32 from a USB power bank, keep the ESP32 5V wire off the L298N, keep a common GND. The battery feeds the L298N (motors, sonars). |
| I | Forward refused with no front sonar reading | Manual obstacle gate | **Operator decision 2026-12-03:** `-D ECHOMAZE_NO_FORWARD_GATE` in `env:esp32dev`. Manual forward ignores the sonar, so nothing stops the car before a wall. |

## Firmware changes made (uncommitted)

- `src/main.cpp`: comms task stack fix (item 5) and NVS boot/network diagnostics (`Preferences`, `esp_reset_reason`).
- `platformio.ini`: added `Preferences` to the `esp32dev` lib_deps.
- Not yet run: `pio test -e native`, plus a regression test for the stack fix.

## Sources

- Espressif hardware design guidelines (supply ≥ 500 mA, bulk capacitance): https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32/esp-hardware-design-guidelines-en-master-esp32.pdf
- Espressif FAQ, hardware design: https://docs.espressif.com/projects/esp-faq/en/latest/hardware-related/hardware-design.html
- Wi-Fi start tripping brownout (esp32.com): https://esp32.com/viewtopic.php?p=21162
- L298N module, onboard 5V regulator ≈ 500 mA: https://docs.sunfounder.com/projects/3in1-kit-r4/en/latest/components/component_l298n_module.html
- ESP32 on a 7805-type regulator, current peaks: https://forum.arduino.cc/t/issue-with-powering-esp32-dev-module-with-5v-regulator-7805-from-12v-power-supply/1008097
