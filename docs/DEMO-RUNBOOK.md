# EchoMaze demo runbook (college demo)

One page to run the live demo. Features shown: **Scan the maze → Go to a cell → Escape**.
Plan B (if the car fails) is the Gazebo simulator; it runs the same firmware and brain code.

## 1. Network (no college Wi-Fi needed)

The firmware first tries the home Wi-Fi **Omar_saleh** for 8 s. If that network is absent, it starts
its own Wi-Fi **EchoMaze** (password `echomaze123`, car at `192.168.4.1`).

| Where | Car | Laptop | Phone | Start the stack with |
|---|---|---|---|---|
| Home (practice) | joins Omar_saleh | Omar_saleh | Omar_saleh | `--host echomaze.local` |
| College (demo) | starts **EchoMaze** | **EchoMaze** | **EchoMaze** | `--host 192.168.4.1` |

At college:
- **Laptop:** join EchoMaze. In System Settings → Wi-Fi, turn **off** "Auto-Join" for every other network
  (college Wi-Fi, Omar_saleh, Ali). macOS leaves a network without internet otherwise, and that showed up
  as FAULT_LINK before.
- **Phone:** join EchoMaze. When Android says "no internet", choose **Keep connection**. Turn **mobile
  data off** so the app never sends its requests over 4G.
- In the app's gateway field, type the laptop's IP. To find it, run `ipconfig getifaddr en0` on the laptop;
  it is usually 192.168.4.2.

## 2. Pre-flight checklist (do it 30 min before)

- [ ] Car battery charged (no automatic cut-off: watch the voltage in the cockpit, stop below 7.0 V).
- [ ] Laptop on charger. Close heavy apps. Docker/Colima running.
- [ ] Measure the maze: count **rows × cols**. Check that the cells are about 35 cm inside.
- [ ] All three sonars give a live number in the cockpit when you hold a hand at about 20 cm.
      The right sonar must not read 2-6 cm (that means it sees the car body: re-aim it).
- [ ] Wheels: forward on the D-pad drives all four wheels forward.
- [ ] Phone app shows LIVE telemetry. The D-pad drives the car.

## 3. Start / stop

```bash
scripts/mac/echomaze car --host 192.168.4.1 --rows R --cols C     # college
scripts/mac/echomaze car --host echomaze.local --rows R --cols C  # home
scripts/mac/echomaze down
```

Web cockpit: `http://localhost:5173`. Wait until the bridge shows **CONNECTED** and the telemetry age
stays under 1 s.

## 4. Demo script

0. After every power-on or restart: press **DISARM**, then leave the car **untouched for 2 seconds**. The
   firmware re-measures the gyro offset while the car is still and disarmed. A wrong offset makes the
   heading spin and the scan fail.
1. Put the car in a corner cell, facing along a corridor. In the cockpit, use **Place robot** to set that
   cell and heading, then **ARM**.
2. **Scan the maze.** The map fills in live. You can stop it any time: tapping another mode stops the scan,
   waits for the car to park, then starts the new mode (one tap).
3. **Go to a cell.** Tap a cell, then Go. This works even if the scan did not finish: unknown walls are
   explored on the way.
4. **Escape.** The car searches the border for the opening and drives out.
5. Show **Manual / tilt** on the phone at the end, if time allows.

## 5. When something goes wrong

| What you see | Do this |
|---|---|
| FAULT_LINK / "link lost" | Check the laptop is still on the right Wi-Fi. If the car rebooted (low battery or loose power), wait 10 s for it to reconnect. |
| "Position unknown" / Recover asked | DISARM → **Place robot** on the real cell and heading → ARM → start again. |
| Scan incomplete | Tap **Go to a cell** or **Escape** directly. Both work without a full scan. |
| Scan keeps failing in the same place / map looks wrong | A new Scan resumes the old map. For a clean map: `scripts/mac/echomaze down`, start the stack again (30 s), DISARM, Place robot, ARM, Scan. |
| Sonar shows "-- (no echo)" | Nothing within range or the beam misses the wall. Check the sensor faces straight, then check the wiring. |
| Heading in the cockpit turns while the car stands still | DISARM, keep the car still for 2 s (gyro re-calibrates), then Place robot → ARM. |
| A side sonar never sees a wall next to it | The sensor is tilted: a smooth wall reflects the sound away. Point it straight at the wall, level with the floor. |
| Car does nothing on a mode | Is it **ARMED**? Was an E-STOP pressed? (E-STOP stays latched: DISARM → ARM.) |
| Car cannot be fixed in time | **Plan B:** `scripts/mac/echomaze down`, then `scripts/mac/echomaze up --gui --size 4` and show the same features in the simulator. |

## 6. Emergency stop

Press the **E-STOP** in the cockpit or app, or simply lift the car.
E-STOP stays latched until DISARM → ARM.
