# AGENTS.md

Guidance for AI coding agents (and humans) working in this repository. Read it fully before changing anything.
The human-facing overview is [`README.md`](README.md); this file is the operational contract.

## 0. Non-negotiable rules

1. **Research before acting.** Before you change code, configuration, hardware docs or dependencies, search the
   web and confirm every fact your change depends on (API behaviour, versions, sensor characteristics,
   protocol details, security advice) from **at least two trusted, independent sources**: official
   documentation, datasheets, standards, maintainers' repositories or release notes, or well-established
   technical references. Blog posts and forum answers alone are not enough. Cite the URLs in your PR
   description or report, and in code comments where a constant or workaround depends on them. If two
   trusted sources disagree, say so and choose the safer option.
2. **Safety invariants are not negotiable.** ARM only comes from an operator action or from the one automatic
   case below. E-STOP must stay latched until DISARM → ARM and is never cleared automatically. Do not weaken the
   firmware watchdog (200 ms), battery cut-off (7.0 V) or the manual obstacle gate without a documented, reviewed
   reason.
   *Owner decision 2026-12-09 (amends "nothing may auto-arm"): the car is always armed.* There is no ARM or
   DISARM for the owner anywhere (apps, assistant, status texts). The bridge (`always_armed`, default true) sends
   ARM whenever the firmware reports DISARMED (boot) or FAULT_LINK (200 ms link watchdog); it never clears
   FAULT_ESTOP or a sensor fault. A mission tap or "Place the car" is the operator action that clears an E-STOP
   (DISARM→ARM through the gateway). "Place the car" stops any run and never disarms: the brain maps the new
   facing through the gyro's present cardinal. After a **link loss** during a mission (not an E-STOP), the brain
   (`auto_resume`) continues the mission from its saved pose by itself. An E-STOP cancels any pending resume.
   `/api/arm` and `/api/disarm` remain only as internal plumbing for tests and tools.
3. **Never test against a live stack you did not start.** The simulation/car stack owns ROS domain 42 and ports
   5000/tcp, 6000-6001/udp, 8080/tcp, 5173/tcp. Offline test suites must use another `ROS_DOMAIN_ID` (77/78)
   and hermetic ports (for example `ECHOMAZE_CONTRACT_MODE=fake-ros`).
4. **Never commit** secrets (`firmware_esp32/include/secrets.h`, `.env*`, API keys), screenshots or other
   images outside the app icon folders, logs, build output, or files under paths ignored by `.gitignore`.
5. **Verify, then report honestly.** Run the tests that cover your change (section 4) and report exact results,
   including failures and anything you could not run.

## 1. What this project is

A maze-solving robot car. The ESP32 firmware executes motion primitives and reports wall observations; a ROS 2
Jazzy "brain" on a laptop maps, localises and plans; a FastAPI gateway serves a React web cockpit and an Expo
mobile app. A Gazebo Harmonic digital twin runs the *same* firmware code (`native_sim`) for development.

```
ESP32 firmware / native_sim ──TCP :5000 (protocol v2)──► echomaze_bridge ──ROS 2──► echomaze_brain
                                                              └──────────────► echomaze_ui_bridge :8080 ──► web / mobile
Gazebo ─ros_gz_bridge─► echomaze_sim/sim_adapter ──UDP :6000/:6001──► native_sim            (simulation only)
```

## 2. Repository map

| Path | What | Language / tooling |
|---|---|---|
| `firmware_esp32/` | Car firmware. `src/main.cpp` (car), `src/main_sim.cpp` (host build), `lib/core` (state machine, primitives, wall classifier), `lib/proto` (codec), `lib/sim` (UDP HAL), `include/robot_config.h` (all tunables) | C++17, PlatformIO envs `esp32dev`, `native_sim`, `native` |
| `firmware_esp32/include/pins.h` | **Generated** from `hardware/wiring.json` by `tools/gen_pins.py`. Never edit by hand. | |
| `protocol/` | Wire protocol v2.4 spec (`PROTOCOL.md`), Python codec `echomaze_proto`, golden `vectors.json` (mirrored in `firmware_esp32/test/test_vectors.h`) | Python ≥ 3.9 |
| `ros2_ws/src/echomaze_interfaces` | msgs / srvs / `ExecutePrimitive` action | ament_cmake |
| `ros2_ws/src/echomaze_bridge` | ROS ⇄ firmware TCP client: `/imu`, `/range/*`, `/robot_state`, `/cell_obs`, `/arm`, `/estop`, `/execute_primitive` | rclpy |
| `ros2_ws/src/echomaze_brain` | Autonomy. `core/` is pure Python (no ROS): `maze_map`, `navigator`, `scan_explorer`, `markov_localizer`, `front_check`, `range_kalman`. `brain_node.py` wires it to ROS. | rclpy |
| `ros2_ws/src/echomaze_ui_bridge` | FastAPI REST + WebSocket gateway on :8080 and the "Echo" assistant | FastAPI, uvicorn |
| `ros2_ws/src/echomaze_sim` | Gazebo worlds, robot model, `sim_adapter` (HC-SR04 timing + fault model), `sim_truth_relay` | rclpy, Gazebo Harmonic |
| `apps/web` | Cockpit. Gateway URL: `?gateway=` → `VITE_GATEWAY_URL` → `http://<page-host>:8080` | React 19, Vite 6, Three.js |
| `apps/mobile` | Expo app. Gateway host field (default `echomaze.local`, `:8080` appended) | Expo SDK 58 |
| `packages/*` | `shared-types`, `assistant-core`, `wow-core`, `protocol-codec` — build to `dist/`, tests run on `dist/` | TypeScript, `node --test` |
| `hardware/` | `wiring.json` (source of truth), WIRING/BOM/MAZE/BRINGUP docs, generated `wiring-guide.html` | |
| `tools/` | `gen_maze_world.py` (maze SDF + ground-truth JSON), `gen_pins.py`, `check_wiring.py`, `raw_drive.py` | Python |
| `tests/` | `contract/` (gateway API), `e2e/` (full stack), `scenarios/` (brain on synthetic mazes) | pytest |
| `scripts/` | `e2e_up.sh`/`e2e_down.sh` (simulation stack), `car_up.sh`/`car_down.sh` (real car), `mac/echomaze` (macOS launcher) | bash |
| `docker/` | Dev image: ROS 2 Jazzy ros-base + Gazebo Harmonic + PlatformIO + noVNC; `setup_ros2.sh` env hook | Docker |

## 3. Environment

- The Linux side (ROS 2, Gazebo, `native_sim`, Python ROS tests) runs in the **`echomaze-dev` container**
  (`docker/Dockerfile`), repository mounted at `/workspace`. On macOS use `scripts/mac/echomaze` (Colima).
- Inside the container always `source environments/setup_ros2.sh` (created from `docker/setup_ros2.sh`): it
  sources ROS and the workspace, sets `PYTHONPATH` (protocol, sim) and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.
  Fast DDS makes the brain's timing tests flaky; keep CycloneDDS.
- JavaScript runs on the host: Node 26 (`.nvmrc`), pnpm 12 (`packageManager` in `package.json`).
- ROS Python packages are built with `colcon build --symlink-install`, so Python edits apply without rebuilding;
  new entry points, messages or `setup.py` changes need a rebuild.
- Firmware changes affect the simulator only after `pio run -e native_sim` and a stack restart.

## 4. Commands

```bash
# Setup (macOS)
scripts/mac/echomaze setup
# Build ROS packages (container)
cd /workspace/ros2_ws && colcon build --symlink-install --packages-select \
  echomaze_interfaces echomaze_bridge echomaze_brain echomaze_ui_bridge echomaze_sim
# Simulation stack
scripts/mac/echomaze up [--gui] [--size N|RxC] [--seed N] [--loops F] [--exit R,C,S]   # or scripts/e2e_up.sh in the container
scripts/mac/echomaze down
# Real car (laptop side)
scripts/mac/echomaze car --host <ip|echomaze.local> --rows R --cols C
```

Tests — run the ones that cover what you touched:

| Area | Command (container unless noted) |
|---|---|
| Firmware logic | `cd firmware_esp32 && pio test -e native` |
| Firmware black-box | `cd firmware_esp32 && pio run -e native_sim && python3 -m pytest test -q` |
| ESP32 build (host) | `cd firmware_esp32 && uv run --with platformio pio run -e esp32dev` (needs `include/secrets.h`) |
| Protocol | `python3 -m pytest protocol -q` |
| A ROS package | `export ROS_DOMAIN_ID=77; cd ros2_ws/src/<pkg> && python3 -m pytest test -q -p no:cacheprovider` (brain ≈ 6 min) |
| Gateway contract | `ROS_DOMAIN_ID=77 ECHOMAZE_CONTRACT_MODE=fake-ros python3 -m pytest tests/contract -q` |
| Brain scenarios | `PYTHONPATH=ros2_ws/src/echomaze_brain:$PYTHONPATH python3 -m pytest tests/scenarios -q` |
| TS packages (host) | `pnpm -r --filter "./packages/**" run build && pnpm -r --filter "./packages/**" test` |
| Web (host) | `node --test apps/web/src/*.test.mjs && pnpm --filter @rc-car/web build` |
| Mobile (host) | `pnpm --filter @rc-car/mobile typecheck && pnpm --filter @rc-car/mobile test` |
| Hardware contract | `python3 tools/check_wiring.py && python3 tools/gen_pins.py && git diff --exit-code firmware_esp32/include/pins.h` |
| Shell / workflows | `shellcheck -S warning scripts/*.sh scripts/mac/echomaze docker/*.sh && actionlint` |

A behaviour change in navigation, scanning or motion is not done until it has been exercised in the simulator
(`scripts/mac/echomaze up`, then drive it through the gateway API or the cockpit) and compared with the maze
ground truth in `logs/maze/*.json`.

## 5. Contracts that must stay in sync

- **Wire protocol:** change `protocol/PROTOCOL.md`, `protocol/echomaze_proto`, `protocol/vectors.json`,
  `firmware_esp32/lib/proto`, `firmware_esp32/test/test_vectors.h` and `echomaze_bridge` together. Bump the
  minor version for compatible changes.
- **Pins and wiring:** edit `hardware/wiring.json`, then regenerate `pins.h` and `wiring-guide.html`.
- **Gateway API:** `echomaze_ui_bridge/server.py` is used by both apps; keep `apps/web` and `apps/mobile`
  (`src/logic/api.ts`) and `tests/contract` in step. `/ws/teleop` and `/ws/maze` are HTTP POST endpoints.
- **Headings:** firmware reports ARM-relative CCW heading k; the brain converts with
  `maze_heading = (start_heading - k) mod 4` (see `echomaze_brain/REALIGN.md`).
- **Sensor roles:** the three HC-SR04 ultrasonics position the car: distance travelled (front ruler), centring
  (side walls), wall maps, Markov re-localisation and the final say on heading. The MPU-6050 gyro only executes
  and measures rotations (90/180 turns, straight-line heading hold). When its cardinal disagrees with the belief,
  the ranges decide (`core/heading_check.py`). The accelerometer is telemetry only and is never integrated.
- **Geometry:** the reference maze is 350 mm inside, 365 mm pitch (`hardware/MAZE.md`, `robot_config.h`). The
  owner sets rows, columns, cell inside and wall thickness in the apps → `POST /api/maze/config` → brain
  `/brain/configure` (`core/geometry.py` rescales every distance rule; limits 2-16 cells, 300-600 mm inside,
  3-50 mm wall) → latched `/maze/geometry` → bridge → firmware `SET_GEOMETRY` (protocol v2.3,
  `lib/core/cell_geometry.h`). Keep the limits identical in `geometry.py`, `cell_geometry.h` and both apps'
  `setupLogic.ts`.
- **Saved state:** with `state_file` set (car stack: `logs/state/brain_state.json`), the brain saves the maze and
  the last pose atomically and restores them on restart; they win over the launch size/start arguments.
- **Status mapping** is duplicated in `apps/web/src/statusMapping.ts` and `apps/mobile/src/logic/statusMapping.ts`
  (including the `RECONNECTING` stage).

## 6. Conventions

- Keep changes small and focused; match the surrounding style. Python: type hints, no new runtime dependencies
  in ROS packages without adding them to `package.xml` and `docker/Dockerfile`. TypeScript: strict mode.
- Constants live in one place (`robot_config.h`, node parameters) — no magic numbers in logic.
- Every bug fix comes with a regression test that fails before the fix.
- Paths: never hard-code a home directory. Resolve the repository root from `__file__` or `$ECHOMAZE_ROOT`.
- Commits: imperative subject ≤ 72 chars (`brain: reject Markov fix that contradicts a confirmed wall`), body
  explains why. One logical change per commit. CI must be green before merge.
- Generated files (`pins.h`, `wiring-guide.html`, maze SDF/JSON under `logs/`) are produced by tools, not edited.

## 7. Gotchas

- `/api/status.connected` is always `true`; check the bridge log for `CONNECTED` or the telemetry age instead.
- An E-STOP is answered by the firmware with `ERROR(BAD_STATE)` by design; it is not a failed E-STOP.
- Battery cut-off is reported on the wire as `FAULT_SENSOR`.
- `TELEMETRY.seq` is always 0; command replies carry sequence numbers.
- Web unit tests import `.ts` directly and need Node ≥ 23 (type stripping).
- Package tests run on `dist/`: build the packages before testing them.
- `robot_config.h` constants are simulation-calibrated; real-car values come from `hardware/BRINGUP.md` measurements.
