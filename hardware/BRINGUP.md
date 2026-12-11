# EchoMaze hardware bring-up

> ### ⚠️ Critical Safety Rules
> 1. **NEVER connect USB and battery power at the same time:** Always unplug the 2S battery pack before connecting a USB cable to the ESP32 to upload or monitor. Disconnect USB before reconnecting battery power to VIN.
> 2. **5V-EN jumpers ON on BOTH L298N boards; ONLY L298N #1 `+5V` feeds the rail (v2.2.1 no-buck mode):** Keep the 5V-EN jumper in place on both drivers (so each board's internal 78M05 regulator powers its own logic; #1's also feeds the system). Connect ONLY L298N #1 `+5V` terminal to the 5V system rail (which feeds ESP32 VIN and sensors). Leave L298N #2 `+5V` terminal completely empty/unconnected—never join the two regulator outputs. **NO buck/step-down module exists in this build (design final decision 2026-11-21).**
> 3. **Emergency Stop (E-STOP):** In the web app, the red **E-STOP** button is located prominently in the top header bar; clicking it immediately commands zero motor PWM. On physical hardware, always keep a hand ready to unplug the battery pack directly.

This procedure stages power so the ESP32 and cells stay out of the circuit until the battery, regulators, and resistor dividers have passed their checks. It was written for the v2.2.1 build (two L298N boards, 2S1P pack, no buck converter, no fuse or capacitors: an accepted-risk power design with a 7.7 V resting stop rule). **The current build is v3.0.0** (one L298N, left motor pair on OUT1/OUT2, right pair on OUT3/OUT4, 2S3P pack): the ESP32 pins are unchanged, but where a stage below mentions L298N #2 or per-wheel outputs, follow [`WIRING.md`](WIRING.md) instead. You need a multimeter and a laptop.

## Before starting

- Use the meter in **DC volts** for powered checks and continuity/resistance only when power is disconnected. Never put the meter in current mode across a cell or pack.
- Disconnect the battery plug before adding, removing, or moving any wire. Insulate loose cell and motor leads so they cannot touch.
- Keep both 5V-EN regulator jumpers ON. Remove the four ENA/ENB shunt caps (owned Fut L298 modules: 5V-EN ON both, ENA/ENB jumpers removed — Day-1 check). Only L298N #1 `+5V` feeds the system 5V rail; L298N #2 `+5V` is a local output and stays empty. No buck module exists.
- **USB and VIN:** `hardware/wiring.json` Step 8 says to unplug the battery pack before reconnecting ESP32 VIN and flashing. It does not explicitly authorize USB while battery-powered VIN is present. This procedure treats them as mutually exclusive: Stage 3 uses USB with the battery unplugged; Stage 4 onward uses battery-fed VIN with USB unplugged. This also follows the guide's USB/battery danger notice.
- Never connect an HC-SR04 ECHO pin directly to the ESP32. Each ECHO (front GPIO34, left GPIO35, right GPIO36) must pass through its 1 kΩ / 2 kΩ divider down to safe 3.33 V (<= 3.6 V absolute max) before reaching the GPIO. Trigger pins connect to GPIO32 (front), GPIO33 (left), GPIO14 (right).
- **Battery thresholds:** Telemetry warning threshold is 7.2 V (`BATTERY_WARN_MV = 7200` in `firmware_esp32/include/pins.h:40`); cutoff/disarm threshold is 7.0 V (`BATTERY_DISARM_MV = 7000` in `firmware_esp32/include/pins.h:41`). Firmware disarms and refuses ARM below 7.0 V. Battery sense divider is 100 kΩ / 33 kΩ to GPIO39 (`pins.h:37`).
- **Safety Watchdog:** Link watchdog (`Watchdog::TIMEOUT_MS = 200` in `firmware_esp32/lib/core/watchdog.h:14`) trips within 200 ms of host silence (3 missed 20 Hz heartbeats), guaranteeing motor PWM drops to zero within <= 350 ms end-to-end (`firmware_esp32/lib/proto/proto_types.h:14`).

## Stage 0 — Cells and holder (2S pack of 1200 mAh 18650 cells)

**Make/check:** Keep the cells disconnected from the electronics. Measure each cell individually across its positive and negative ends (all 6-8 owned cells). Pick a pair whose voltages match within 0.05 V and slide them into the 2-cell holder the same way round. Inspect the holder wiring and confirm it is SERIES: with the two matched cells installed, the multimeter across the pack leads must read about 7.4-8.4 V (sum of the two cells). If it reads 3.7-4.2 V the holder is parallel - stop, that holder cannot power this car.

**Expected:** Each cell is 3.6–4.2 V; the two paired cells are within 0.05 V of each other. The completed pack measures about 7.4–8.4 V across its output leads (about 7.4 V nominal, 8.4 V fully charged).

**Charging (TP4056, one cell at a time):** cells must be OUT of the holder. Red LED = charging, green LED = full (~4.2 V after a short rest). ~1.5–2.5 h per cell at the module's 1 A default (0.83C for a 1200 mAh cell - within common Li-ion charge specs but feel the cell after the first full charge; more than warm = get the current reduced). Charge spare pairs between sessions; charging, not capacity, is the day's bottleneck.

**Swap procedure:** switch OFF → slide the two cells out (note the orientation!) → pair in two charged cells matched within 0.05 V → switch ON → check idle voltage ≈ 7.4–8.4 V before ARM. Keep the same two cells paired for the car's life (label them) so they age together.

**Stop/recharge rule (v2.2.1, no-buck mode):** stop driving at **7.7 V RESTING** (switch on, car idle ~1 min) — below this the 78M05 (needs ≥7.0 V in) drops out under motor load. **If the ESP32 resets or Wi-Fi drops when the motors start → recharge/swap the cells immediately** (do not keep driving). Repeated low-battery warnings while driving → finish the run, park, check idle voltage, swap. Storage: ~7.6–7.7 V, cells out of the holder.

**If wrong:** Recheck meter polarity and contact, then remeasure each cell. Reject a mismatched or damaged cell; do not try to correct a bad pack by connecting it to a driver.

**STOP:** Any cell is outside 3.6–4.2 V, the two paired cells differ by more than 0.05 V, the holder topology is uncertain or reads 3.7–4.2 V at the plug, or the pack output is outside its expected range. Do not connect the pack to either L298N.

## Stage 1 — L298N regulators only (no-buck mode)

**Make:** Keep the ESP32, sensors, breadboard, and all four motors disconnected. With the battery unplugged, wire pack `+` through the DC switch (required) to both L298N `12V/VS` screw terminals; pack `−` to both `GND` terminals. Check each board separately: its `5V-EN` jumper is ON, and its `ENA` and `ENB` factory shunt caps are removed (owned Fut modules). Do not join either board's `+5V` output to the other.

**Expected:** With the pack connected (switch ON), measure from each board's own `+5V` terminal to that board's `GND`: each local 78M05 output is about 4.9–5.1 V. Only L298N #1's `+5V` will feed the rail (wired from Stage 4); L298N #2's stays unconnected.

**If wrong:** Unplug the pack. Recheck pack polarity, the board's VS/GND screw terminals, and that board's 5V-EN jumper; inspect for shorts. Repeat the measurement only after power is off and the wiring is corrected.

**STOP:** Either board reads below 4.9 V, above 5.1 V, there is reversed input polarity, or anything becomes hot/smells. Do not attach the ESP32 or motors.

## Stage 2 — Breadboard dividers only

**Make:** Keep the ESP32 and sensors disconnected. Connect breadboard GND to L298N #1 GND. For one echo divider, wire L298N #1 `+5V` (the 5 V rail) to a 1 kΩ resistor, the resistor's far side to a tap, and a 2 kΩ resistor from that tap to GND. For battery sense, wire pack `+` through 100 kΩ to a second tap, then 33 kΩ from that tap to GND. The pack negative, driver GND, and breadboard GND must share ground.

**Expected:** Measure each echo tap to GND: about 3.3 V from the 5 V test input. Measure the battery divider tap to GND and compare it with `Vpack × 33/(100+33)`; a 7.4–8.4 V pack gives about 1.84–2.09 V.

**If wrong:** Unplug the battery, check the resistor values and breadboard rows, then retest. Confirm the 5 V input and pack voltage at their sources before blaming the divider.

**STOP:** An echo tap exceeds 3.6 V, the battery tap exceeds 2.2 V, a resistor heats, or a rail is shorted. Keep the ESP32 disconnected until both divider types pass.

## Stage 3 — ESP32 on USB only

**Make:** Unplug the battery pack and leave the ESP32 VIN lead disconnected from L298N #1. Connect the ESP32 to USB only. From the repository root, find the board's serial device under `/dev/serial/by-id/`, then build/upload and open the serial monitor:

```sh
uv run --with platformio pio run -e esp32dev -t upload --upload-port /dev/serial/by-id/REPLACE_WITH_BOARD
uv run --with platformio pio device monitor --port /dev/serial/by-id/REPLACE_WITH_BOARD --baud 115200
```

**Expected:** Serial shows the firmware boot message, a Wi-Fi STA connection or the SoftAP fallback, `[mDNS] Responding at echomaze.local:5000`, and `[TCP] Listening on port 5000`. If mDNS is unavailable on the laptop, use the IP printed in the Wi-Fi log.

For all later raw-drive and ROS bridge commands, replace `echomaze.local` with that logged IP if the laptop cannot resolve mDNS.

**If wrong:** Keep the battery unplugged. Check the selected serial device, USB cable, upload output, configured Wi-Fi, and the serial log. If the firmware cannot start mDNS, continue only if the TCP server starts and the printed IP is reachable.

**STOP:** Any battery-fed VIN is connected while USB is attached, the board heats, the serial device is not the ESP32, or there is no boot/TCP log. Do not add sensors or motors until the USB-only check passes.

## Stage 4 — IMU and sonars; verify telemetry

**Make:** Disconnect USB and unplug the battery while wiring. Connect L298N #1 `+5V` to ESP32 VIN and the breadboard 5 V rail; connect common GND. Connect the GY-521 `VCC` to 5 V, `GND` to GND, `SDA` to GPIO21, `SCL` to GPIO22, and `AD0` to GND for address 0x68; leave `XDA`, `XCL`, and `INT` unconnected. Connect each HC-SR04 `VCC`/`GND` to 5 V/GND, then `TRIG` to GPIO32 (front), GPIO33 (left), GPIO14 (right). Route each `ECHO` to its own 1 kΩ / 2 kΩ divider, but leave the three divider-tap wires to GPIO34, GPIO35, GPIO36 disconnected. Keep L298N #2 `+5V` empty and all ENA/ENB caps removed.

Reconnect the battery with USB unplugged. Check the 5 V rail is 4.9–5.1 V and each divider tap to GND is below 3.6 V; Stage 2's 5 V input test is the full-scale divider check. If those checks pass, unplug the battery, connect the divider taps to GPIO34/35/36, then reconnect the battery.

**Sonar mounting rule:** Mount the front HC-SR04 with its transducer faces **flush** with the chassis front edge, centred left-right, **8-10 cm** above the floor; this is what makes `SONAR_FRONT_INSET_MM=0` true. If it is not flush, measure the inset (mm from the transducer face back to the chassis front) and record it as `SONAR_FRONT_INSET_MM` on the bench sheet. Mount the left and right sonars facing exactly 90° to the heading, flush with the side edges of the chassis, also 8-10 cm high.

**Expected:** Connect to TCP port 5000 using the cockpit or, for a zero-wheel telemetry check, run from the repository root:

```sh
PYTHONPATH=protocol python3 tools/raw_drive.py --host echomaze.local --port 5000 --seconds 4 --left 0 --right 0
```

The raw client prints battery millivolts and front/left/right sonar millimeters. Use a known nearby wall or move a hand in front of one sensor at a time; that sensor's range should change while the others remain plausible. The command explicitly sends zero wheel PWM. Do not use raw_drive.py's default wheel values for a sensor-only check.

If the ROS 2 bridge is running, also read the IMU and range topics with `ros2 topic echo /imu --once` and `ros2 topic echo /range/front --once` (repeat `/range/left` and `/range/right`). In the web cockpit, select the real-hardware source rather than simulation.

**If wrong:** Disconnect the battery before changing wires. Check VCC/GND polarity, trigger GPIO, the echo divider tap and resistor rows, Wi-Fi/IP, and TCP port 5000. For IMU data, inspect the cockpit/ROS `/imu` telemetry if the bridge is running.

**STOP:** Any echo tap exceeds 3.6 V, a sensor supply is reversed, the battery voltage is outside Stage 0, or telemetry reports invalid/faulted sensors. Do not test motors.

## Stage 5 — Motors, wheels off the ground

**Make:** Unplug the battery. Connect the motor leads to the assigned output pairs: front-left to L298N #1 OUT1/OUT2, rear-left to OUT3/OUT4, front-right to L298N #2 OUT1/OUT2, rear-right to OUT3/OUT4. Put the chassis on a stable stand so all wheels are clear of the floor; keep hands and leads clear of the wheels. Reconnect battery, with USB still unplugged.

**Expected:** Test one side at a time at low PWM for two seconds. From the repository root, the direct client uses signed side PWM from −255 to 255:

```sh
PYTHONPATH=protocol python3 tools/raw_drive.py --host echomaze.local --seconds 2 --left 110 --right 0
PYTHONPATH=protocol python3 tools/raw_drive.py --host echomaze.local --seconds 2 --left 0 --right 110
```

The left pair should run, then the right pair; zero command returns the wheels to rest. This tests each side as a pair, not each motor independently. If any motor spins opposite its side's forward direction, unplug the battery and swap that motor's two wires at its L298N output terminal pair.

**If wrong:** Send zero PWM or press Ctrl-C; then disconnect the battery before moving any motor wire. Check that all four ENA/ENB shunts are removed, the direction wiring matches `hardware/wiring.json`, and the output pair is correct.

**STOP:** Any wheel touches the floor, a motor stalls, a driver heats, a motor twists loose, a lead is exposed, or the robot does not stop after the command ends. Do not proceed to floor tests until the lifted-wheel checks are clean.

## Stage 5a — Horn (buzzer)

**Make:** Wire the horn as in [`WIRING.md`](WIRING.md#horn-v310) (steps 60–67 of the wiring guide). Peel the
sticker off the buzzer first.

**Expected:** Power on: the horn stays silent while the ESP32 boots. Start the car stack, open the cockpit and
hold **HORN** (or hold `H` on the laptop): it sounds while held and stops when you let go. It works DISARMED
too. Without the app: `ros2 service call /horn std_srvs/srv/SetBool "{data: true}"` beeps for about 0.4 s.

**If wrong:** Silent: check the transistor legs (E-B-C), that P26 reaches the 1k, and that the buzzer `+` is
on the 5 V line. It only clicks: the buzzer is passive (needs a tone), not active. It sounds at power-on or
never stops: the 10k base pull-down is missing, or collector and emitter are swapped. The app says "firmware
has no buzzer": flash the v2.4 firmware.

## Stage 6 — FWD_CELL and turn calibration

**Make:** Put the robot on a clear, level, straight test lane with a straight lane of at least 4 cells (35 cm interior between walls, 36.5 cm centre-to-centre pitch) marked on the floor and ample space. Keep USB unplugged; power by battery through L298N #1 to VIN. Start the ROS 2 TCP bridge in one terminal and wait for it to connect:

```sh
source environments/ros2_rootfs/opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 run echomaze_bridge bridge_node --ros-args -p host:=echomaze.local -p port:=5000
```

In a third sourced ROS 2 terminal, start the BRAIN with the explicit cell pitch (Stage 6 and every later autonomy stage need it — there is no `maze_metadata` file on the car, and the brain's distance rules must use the 0.365 m pitch, never the 0.35 m interior; R6, 2026-11-20). Set `maze_rows`/`maze_cols` to the physical maze and the start cell/heading to the PLACE ROBOT values:

```sh
source environments/ros2_rootfs/opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch echomaze_brain brain_car.launch.py maze_rows:=4 maze_cols:=4 start_row:=0 start_col:=0 start_heading:=0 cell_pitch_m:=0.365 cell_inner_m:=0.35
```

The startup log must print `cell pitch 0.365 m [from parameter cell_pitch_m=0.365], inner 0.350 m`; if the pitch cannot be established the brain refuses autonomy with `cannot start autonomous navigation, the cell pitch is unknown: ...`. (`ros2 run echomaze_brain brain_node --ros-args -p cell_pitch_m:=0.365 -p cell_inner_m:=0.35 ...` is the equivalent without the launch file. The `ui_bridge` needs no pitch parameter: it takes the geometry from the brain's status payload.)

In a second sourced ROS 2 terminal, execute the PLACE ROBOT step facing maze-north before ARM, ARM the firmware, then run one cell and a left 90° turn using the onboard primitive action:

```sh
# 1. PLACE ROBOT facing maze-north while DISARMED (captures heading reference at ARM)
ros2 service call /brain/realign echomaze_interfaces/srv/Realign "{start_row: 0, start_col: 0, start_heading: 0}"
# 2. ARM firmware (now heading 0 aligns with maze-north)
ros2 service call /arm std_srvs/srv/Trigger "{}"
ros2 action send_goal /execute_primitive echomaze_interfaces/action/ExecutePrimitive "{request_id: 101, primitive_type: 1, param: 1}" --feedback
ros2 action send_goal /execute_primitive echomaze_interfaces/action/ExecutePrimitive "{request_id: 102, primitive_type: 2, param: 0}" --feedback
ros2 service call /disarm std_srvs/srv/Trigger "{}"
```

**Heading reference & PLACE ROBOT rule (from `ros2_ws/src/echomaze_brain/REALIGN.md`):**
Place the robot in the start cell facing **maze-north** before ARM. A successful `DISARMED -> ARM` captures the current IMU yaw as reference (firmware heading `k = 0`). The brain converts `k` to maze cardinal headings (`maze_heading = (start_heading - k) mod 4`), so the robot must be placed facing maze-north before ARM. In the web app, set row, col, and facing in the **1. PLACE ROBOT (before ARM)** panel (`data-testid="place-robot"`) and click **PLACE ROBOT** (`data-testid="btn-place-robot"`), then click **ARM MOTORS**. Any time the robot is moved, disarmed, or recovers from a fault, re-run PLACE ROBOT before arming again.

Primitive type 1 is `FWD_CELL`; type 2 is `TURN_L90`. Record the start/end grid positions and the turn relative to the grid. The canonical firmware v6 starting values in `firmware_esp32/include/robot_config.h` are `CELL_LENGTH_MM=365` (centre-to-centre pitch), `CRUISE_PWM=180`, `CRUISE_SPEED_MM_S=372`, `REF_BATTERY_MV=7400`, `FWD_CREEP_PWM=100`, `FWD_CREEP_SPEED_MM_S=115`, `SONAR_LATENCY_MS=100`, `FRONT_STOP_MM=50`, `FRONT_STOP_LEAD_MM=11`, `TURN_PWM=160`, `TURN_PWM_BREAKAWAY=80`, `TURN_PWM_FLOOR=72`, and `TURN_TOLERANCE_CDEG=300`; they are derived from Gazebo simulation tuning and require physical verification on hardware.

**Expected:** One FWD_CELL from centre to centre is about 36.5 cm (`CELL_LENGTH_MM=365`, the pitch, not the 35 cm interior). TURN_L90 finishes within 3° of a right angle and stops. When a wall is ahead, FWD_CELL cruises on the time model, decelerates into creep (`FWD_CREEP_PWM=100`, `FWD_CREEP_SPEED_MM_S=115`), and stops on the front sonar at a reading of `FRONT_STOP_MM` (50) + `FRONT_STOP_LEAD_MM` (11) = 61 mm or less, ending centred about 5 cm from the wall (`FRONT_STOP_MM=50` mm from chassis front to wall: `(CELL_INNER_MM - CHASSIS_LENGTH_MM) / 2 = (350 - 250) / 2 = 50`).

**If wrong:** Repeat a single primitive on the clear lane and record the actual result before editing anything. In the no-encoder baseline, calibrate cell travel through `CRUISE_SPEED_MM_S` with Stage 6b below; change one value at a time. For turns, record the observed angle and adjust `TURN_PWM`, `TURN_PWM_BREAKAWAY`, `TURN_PWM_FLOOR` (calibrate these two with Stage 6a below), or the turn gains in `robot_config.h` one at a time. Rebuild/reflash only after battery is unplugged and USB-only Stage 3 conditions are restored.

**STOP:** Primitive reports failure, forward motion approaches an obstacle, the chassis veers, a turn does not stop, or the result is outside the expected tolerance. Do not launch the maze solver until repeated straight and turn checks pass.

### Stage 6a — Pivot PWM calibration (`TURN_PWM_BREAKAWAY`, `TURN_PWM_FLOOR`)

The defaults (`TURN_PWM_BREAKAWAY=80`, the PWM needed to start a pivot from rest; `TURN_PWM_FLOOR=72`, the minimum PWM that keeps it rotating) are derived from the simulator only. The real TT motors on the maze floor will differ, so calibrate both. Do this with the wheels **on the maze floor** (not lifted), battery power, USB unplugged, and a hand ready to disconnect the battery. `tools/raw_drive.py` has no `pivot` option; a pivot is opposite wheel PWMs, e.g. `--left 80 --right -80`.

1. **Breakaway.** From rest, start at a low PWM and pivot for a short burst, for example:

   ```sh
   python3 tools/raw_drive.py --host echomaze.local --seconds 1.5 --left 60 --right -60
   ```

   Let the robot come fully to rest between tries. Raise the PWM in steps of 4 (60, 64, 68, ...) until the robot starts rotating from rest on **3 of 3** consecutive tries. Set `TURN_PWM_BREAKAWAY` = that PWM **+ 8**.
2. **Floor.** Start a pivot at a PWM above breakaway so it is rotating, then repeat runs at lower PWM and find the lowest PWM that keeps the robot rotating once moving (no stall). Set `TURN_PWM_FLOOR` = that PWM **+ 6**. Keep `TURN_PWM_FLOOR` at or below `TURN_PWM_BREAKAWAY`.
3. **Record** both measured values and the chosen constants on the bench-record sheet (Calibration record below), edit `robot_config.h`, then reflash per the note at the end of this document.

**STOP:** The robot does not rotate even at high PWM, a motor runs while the other does not, or the chassis drives forward instead of pivoting. Re-check Stage 5 wheel directions.

### Stage 6b — Cruise speed and front-stop calibration (`CRUISE_SPEED_MM_S`, `FRONT_STOP_LEAD_MM`)

The defaults (`CRUISE_SPEED_MM_S=372`, `FRONT_STOP_LEAD_MM=11`) are initial values derived from Gazebo simulation tuning. Battery compensation scales the cell time from `REF_BATTERY_MV=7400`, so measure speed with the pack at about **7.4 V** (read it in telemetry) and note the actual voltage. Wheels on the maze floor, battery power, USB unplugged.

1. **Cruise speed.** Mark a start line. Drive straight for a fixed time with `tools/raw_drive.py` at the cruise PWM (180), for example 4 s:

   ```sh
   python3 tools/raw_drive.py --host echomaze.local --seconds 4 --left 180 --right 180
   ```

   Pick the time so the robot covers about N = 3 to 4 cells (about 1.1 to 1.5 m) and stays on the lane. Measure the distance from start to stop in mm. **`CRUISE_SPEED_MM_S` = measured_mm / time_s.** Do three runs and use the mean. If the robot veers, fix that first (STOP below). Record voltage, time, distance and the chosen value.
2. **Front stop.** Place the robot in a cell centre facing a wall one cell ahead, with an open lane between. Run one `FWD_CELL`. In firmware v6, the robot cruises on the time model and drops to creep speed (`FWD_CREEP_PWM=100`, `FWD_CREEP_SPEED_MM_S=115`); it stops on the front sonar with the front of the chassis **5 cm (50 mm)** from the wall. Measure the gap with a ruler. Repeat 3 times.
   - Gap larger than 50 mm (stops short): reduce `FRONT_STOP_LEAD_MM` by the error.
   - Gap smaller than 50 mm (overshoots): increase `FRONT_STOP_LEAD_MM` by the error.
   - `FRONT_STOP_LEAD_MM` is computed in firmware v6 as `FWD_CREEP_SPEED_MM_S × SONAR_LATENCY_MS / 1000` (`115 × 100 / 1000 = 11 mm`). After calibrating `FWD_CREEP_SPEED_MM_S`, re-measure; if it still misses, override the lead with a literal value or adjust `SONAR_LATENCY_MS` (default 100 ms) in `robot_config.h`.
3. **Record** the values on the bench-record sheet, edit `robot_config.h`, then reflash per the note at the end of this document.

**STOP:** The robot veers off the lane, will not stop at the wall, or the gap is under 20 mm. Disconnect the battery.

### Stage 6c — Manual-drive stop-gate calibration (`MANUAL_FULL_SPEED_MM_S`, `MANUAL_SONAR_WORST_AGE_MS`, `MANUAL_ACTUATION_HALT_MS`)

These three constants size the firmware's manual forward obstacle gate (the 2026-11-18 wedge fix). The stop threshold is speed-scaled: `50 mm clearance + full_speed × (sample_age + actuation_halt) / 1000`, so each constant that the real car makes longer directly lengthens the stop distance and shortens the driving envelope. **All three defaults below are SIM-MEASURED (2026-11-18, Gazebo + adapter chain, logs/fw_probe.strace) and must be re-measured on the real floor before trusting manual drive near walls:**

- `MANUAL_FULL_SPEED_MM_S = 602` — full-PWM (255) ground speed, sim plant table 2026-11-15.
- `MANUAL_SONAR_WORST_AGE_MS = 200` — worst age of the cached front sample: sim sonar cadence measured 90–160 ms (front priority) + 20 ms pipeline.
- `MANUAL_ACTUATION_HALT_MS = 250` — time from PWM 0 to the chassis actually stopped. (This constant **replaces** the old `MANUAL_STOP_COAST_MM = 15` electrical-only coast: the live sim proof showed the full actuation chain halts over ~250 ms ≈ 75–130 mm at full speed. The real H-bridge/motor braking will differ.)

Measure on the real maze floor (battery ≈ 7.4 V like Stage 6b, wheels on the floor, USB unplugged, hand on E-STOP):

1. **Full-PWM speed** (`MANUAL_FULL_SPEED_MM_S`). Open lane of ≥ 2.5 m (a clear corridor or hallway, NOT toward a wall). Drive straight at full manual PWM for a fixed time with `tools/raw_drive.py --seconds 3 --left 255 --right 255`. Measure start-to-stop distance in mm; **value = mm / s**. Three runs, use the mean, note the battery voltage. If the robot veers at full PWM, fix the lane trim first (Stage 6 STOP rule).
2. **Worst sonar sample age** (`MANUAL_SONAR_WORST_AGE_MS`). With the robot driving slowly forward in manual, record the telemetry front-range stream for ≥ 20 s (web status panel or `tools/probe_telemetry_drive.py`-style logging). Take the **longest gap between consecutive VALID front updates** while the reading was changing, add 20 ms pipeline, round up to the next 10 ms. (A single HC-SR04 cycle is nominally ~60 ms; the firmware interleaves three sensors, so expect 90–200 ms.)
3. **Actuation halt time** (`MANUAL_ACTUATION_HALT_MS`) — the safety-critical one. Same open lane, nothing breakable within 2 m. Get the robot to full speed (`tools/raw_drive.py --seconds 6 --left 255 --right 255`), then press **E-STOP** in the web header (or Space) exactly as it crosses a marked line; measure the **stop distance** past the line with a ruler. **halt_ms = 1000 × stop_distance_mm / full_speed_mm_s** (use the speed from step 1). Three runs, use the **worst** (longest). Cross-check on the bench with wheels lifted: PWM 255 → 0, film the wheels in a 240 fps phone slow-mo; the wheels must stop within the value you chose. If the floor number exceeds 400 ms, the drivetrain cannot stop safely at full PWM — lower `MANUAL_MAX_PWM` use or fix the drivetrain before maze work.
4. **Sanity-check the close-then-invalid hold** (`MANUAL_INVALID_HOLD_MM = 250`): place the robot ~15 mm from a wall — the front sonar must read INVALID and forward must be REFUSED in the web UI; at 50 mm the reading must be VALID again and forward allowed once clear. If the real HC-SR04 min range differs from the datasheet 20 mm, note it here.
5. **Record** all values on the sheet below, then verify the algebra: expected full-PWM stop threshold ≈ `50 + full_speed × (age + halt) / 1000` mm — write it down so a future reader knows what the gate was sized against.

## Stage 7 — First maze

**Make:** Use a short, open, known maze with 35 cm interior cells (36.5 cm pitch). Place the robot at the start-cell center facing **maze-north** (the heading reference captured at ARM). In the web app, perform the **1. PLACE ROBOT (before ARM)** step with row 0, col 0, facing North, then click **ARM MOTORS** (or call `/brain/realign` and `/arm` via ROS 2 CLI). Verify battery state (telemetry above 7.2 V warning threshold; disarms below 7.0 V) and sensor telemetry (front/left/right HC-SR04 through 1kΩ/2kΩ dividers, MPU-6050 IMU on GPIO21/22). Connect the laptop cockpit to the real-hardware source, open the MAZE tab, and keep a hand ready to stop (or click **E-STOP** in the top header) or disconnect power. Start the maze solver only after Stages 0–6 pass.

**Expected:** The robot advances cell by cell, detects walls with the front/left/right sonars, turns at intersections, and remains inside the corridors. Battery telemetry stays above the 7.2 V warning threshold.

**If wrong:** Stop maze mode and disarm. Use telemetry to identify whether the issue is sensor range, wheel direction, cell timing, turn convergence, or low battery; repeat only the relevant earlier stage after correcting it.

**STOP:** Any unexpected motion, loss of Wi-Fi/TCP, invalid sensor, repeated cell overshoot, motor/driver heating, battery below 7.0 V, or person/pet in the test area. Unplug the battery to power down.

## Stage 7a — E-STOP recovery drill (actuator latch, wheels off the ground)

Prove the full E-STOP → drive recovery loop with the wheels OFF the ground (bench, battery connected, Stage 5 setup):

1. **ARM**, then press **E-STOP** (web header or Space). Wheels must cut at once and the pill must show `FAULT_ESTOP`.
2. **Recover** in the web app (Disarm → Place robot → Arm). The robot must return to **ARMED**.
3. **Drive immediately**: hold ArrowUp for ~1 s. **The wheels must spin.** (Firmware 2026-11-18: ARM clears the actuator emergency latch — before that fix the robot ARMED but never drove again until a reboot. A re-ARM that refuses to move is a safety fault: stop and re-report.)
4. Repeat once more: E-STOP → Recover → ArrowUp spins the wheels.
5. Do one manual nudge against a wall (wheels still off the ground is fine): forward near an obstacle is refused with a "blocked ahead" notice in the web banner — motion-time obstacle stop is enforced even after Recover.

**Maze floor:** the robot needs **at least 1 m of free floor beyond every exit** of your physical maze. The escape routine deliberately drives the whole body about one metre past the exit wall (2 cells clear-out + margin) before it declares ESCAPED; a wall, drop-off, or clutter within that zone will stop the robot with a safe FAULT instead of a false escape.

**What the escape confirmation needs outside the exit (2026-11-19, requirement B):** the
robot declares ESCAPED only from evidence it can trust — no wall bits AND no side echo
**nearer than ~400 mm** (one cell pitch + sensor margin: the wall of the cell it is
leaving / the doorway jambs) AND proof it actually travelled. That proof is one of:
  * the front sonar read the outside during a clear-out leg (any wall, furniture or open
    floor marker within its 4 m range — a normal room provides this), or
  * the measured open-field signature: ALL sonar channels (front + both sides) return no
    echo at all — the simulator's outside behaves this way.
Practical rules for a real room: **far walls or furniture (0.4–4 m from the exit) are
fine** — they neither confirm nor deny the escape; **keep the 1 m clear-out zone itself
free of objects nearer than ~40 cm to the robot's path**, because a near side echo there
reads as maze structure and ends the run in a safe FAULT (no false escapes). A fully
empty hall bigger than ~4 m in every direction from the exit is the one problematic case:
with nothing in front within 4 m and echoing walls only far to the sides, the travel
cannot be proven and the robot stops with a safe FAULT one body-length outside — nudge it
forward once (manual) if you need it farther out.

**Bridge warning (real robot):** bring-up uses `echomaze_bridge` (launched by the stack scripts). The legacy `car_ros2_bridge` package **auto-arms the robot** on connect and before every velocity command (`_ensure_armed`, `car_ros2_bridge/bridge_node.py`) — never launch `car_bringup/autonomy.launch.py` with this firmware; the product stack has no auto-ARM anywhere (only the web ARM button and the confirmed Recover flow send ARM).

## Calibration record

Record bench measurements before editing `robot_config.h`:

- Pack voltage: ______ V; cell-in-holder readings (2): ______ / ______ V; all owned cells: ______________________________
- Echo divider taps (front/left/right): ______ / ______ / ______ V
- FWD_CELL trial distances: ______ / ______ / ______ mm; mean: ______ mm
- Cruise speed runs (battery ______ V, time ______ s): distances ______ / ______ / ______ mm; `CRUISE_SPEED_MM_S` = mm/s = ______
- Front sonar inset (transducer face behind chassis front; 0 if flush): ______ mm; `SONAR_FRONT_INSET_MM`: ______
- Front-stop gap (target 50 mm, default lead 11 mm): ______ / ______ / ______ mm; selected `FRONT_STOP_LEAD_MM`: ______
- Creep speed runs (`FWD_CREEP_SPEED_MM_S`, default 115 mm/s): distances ______ / ______ / ______ mm; speed = ______ mm/s
- Pivot breakaway (3/3 start at ____ PWM): ____; `TURN_PWM_BREAKAWAY` = +8 = ____
- Pivot floor (lowest PWM that keeps rotating): ____; `TURN_PWM_FLOOR` = +6 = ____
- TURN_L90 trial angles: ______ / ______ / ______°; mean: ______°; selected turn values: ____________________
- Manual full-PWM speed (battery ____ V; 255 PWM): ______ / ______ / ______ mm over ____ s; `MANUAL_FULL_SPEED_MM_S` = ______ mm/s
- Worst front-sonar sample gap (20 s stream): ______ ms + 20 ms pipeline; `MANUAL_SONAR_WORST_AGE_MS` = ______ ms
- Full-speed stop distance past the cut line: ______ / ______ / ______ mm (worst kept); halt = 1000 × ______ / ______ = ______ ms; `MANUAL_ACTUATION_HALT_MS` = ______ ms (replaces the old `MANUAL_STOP_COAST_MM` electrical coast)
- Close-then-invalid check: forward refused at 15 mm from wall? ☐ yes ☐ no; valid again at 50 mm? ☐ yes ☐ no
- Full-PWM stop threshold from the calibrated constants: 50 + ______ × (______ + ______) / 1000 = ______ mm

After changing `robot_config.h`, return to Stage 3 for upload with the battery unplugged, then repeat Stages 5–6.
