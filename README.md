<div align="center">

<img src="assets/brand/logo.svg" alt="EchoMaze" width="360">

### An ultrasonic maze-solving robot car — ESP32 firmware, a ROS 2 brain, a Gazebo digital twin, and web + mobile cockpits

[![CI](https://github.com/AliOmarAbdelhady/Echo-Maze/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/AliOmarAbdelhady/Echo-Maze/actions/workflows/ci.yml)
[![CodeQL](https://github.com/AliOmarAbdelhady/Echo-Maze/actions/workflows/codeql.yml/badge.svg?branch=main)](https://github.com/AliOmarAbdelhady/Echo-Maze/actions/workflows/codeql.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic/)
[![ESP32](https://img.shields.io/badge/ESP32-Arduino%203.x-E7352C?logo=espressif)](https://github.com/espressif/arduino-esp32)

</div>

---

EchoMaze is a 4WD robot car that **maps, navigates and escapes physical mazes using only three HC-SR04
ultrasonic sensors and an IMU** — no lidar, no camera, no wheel encoders. A small ESP32 executes safe,
verifiable motion primitives; a ROS 2 "brain" on a laptop does the thinking (mapping, localisation, planning);
and an operator drives or supervises it from a browser or a phone.

The same firmware source that runs on the car is compiled for the host and plugged into a **Gazebo digital
twin**, so every behaviour can be developed and regression-tested in simulation before it touches hardware.

## Highlights

- **Four operating modes** — `MANUAL` (keyboard / D-pad / phone tilt), `A → B` (drive to any cell), `SCAN`
  (map the whole maze without leaving it) and `ESCAPE` (find the perimeter exit and drive out).
- **Safety first, end to end** — latched E-STOP, a 200 ms link watchdog in firmware and motor-command leases.
  The car is always armed: the bridge re-arms it after boot or a link fault, never after an E-STOP, and the brain
  resumes an interrupted mission from its saved pose. The firmware also has a 7.0 V battery cut-off and a manual
  obstacle gate; both are switched off in the current real-car build at the owner's request.
- **Honest localisation** — every forward move is checked against the front ruler; a discrete Markov
  localiser re-anchors the pose and refuses fixes that contradict confirmed walls.
- **Firmware-in-the-loop simulation** — the real ESP32 control code runs as a native binary (`native_sim`)
  against simulated HC-SR04 timing and Gazebo physics over a UDP HAL.
- **Bilingual operator UI** — React 19 web cockpit (2D map, 3D view, decision "Why?" feed, voice) and an Expo
  mobile app, both in English and Arabic, talking to one FastAPI gateway.
- **Contract-driven** — a versioned binary wire protocol with golden test vectors shared by C++ and Python,
  and a machine-readable wiring contract that *generates* the firmware pin map.

## Architecture

```mermaid
flowchart LR
    subgraph Car["Robot car (ESP32)"]
        FW["firmware_esp32<br/>state machine · primitives<br/>watchdog · CELL_OBS"]
        S["3× HC-SR04 · MPU-6050<br/>L298N + 4 TT motors"]
        FW <--> S
    end

    subgraph Sim["Digital twin (instead of the car)"]
        GZ["Gazebo Harmonic<br/>maze world + robot"]
        AD["echomaze_sim<br/>sim_adapter (sonar model)"]
        NS["native_sim<br/>same firmware, host build"]
        GZ <--> AD <-- "UDP HAL :6000/:6001" --> NS
    end

    subgraph Laptop["Laptop — ROS 2 Jazzy"]
        BR["echomaze_bridge<br/>protocol v2 client"]
        BRAIN["echomaze_brain<br/>map · Markov localiser<br/>navigator · scan explorer"]
        UI["echomaze_ui_bridge<br/>FastAPI REST + WebSocket :8080"]
        BR <--> BRAIN <--> UI
        BR <--> UI
    end

    FW <-- "TCP :5000 · COBS + CRC16 frames" --> BR
    NS <-- "TCP :5000" --> BR
    UI <--> WEB["apps/web<br/>Vite + React cockpit"]
    UI <--> MOB["apps/mobile<br/>Expo app"]
```

| Layer | Path | Tech |
|---|---|---|
| Firmware | [`firmware_esp32/`](firmware_esp32/) | C++17, Arduino-ESP32 3.x on FreeRTOS (100 Hz control on core 1, 50 Hz telemetry on core 0), PlatformIO; Unity tests |
| Wire protocol | [`protocol/`](protocol/) | Protocol v2.4: COBS framing, CRC16-CCITT, 17 message types, golden vectors ([spec](protocol/PROTOCOL.md)) |
| Robot brain | [`ros2_ws/src/`](ros2_ws/src/) | ROS 2 Jazzy, Python 3.12, CycloneDDS; `echomaze_{interfaces,bridge,brain,ui_bridge,sim}` |
| Simulation | [`ros2_ws/src/echomaze_sim/`](ros2_ws/src/echomaze_sim/) | Gazebo Harmonic, `ros_gz_bridge`, HC-SR04 timing/fault model, procedural mazes ([`tools/gen_maze_world.py`](tools/gen_maze_world.py)) |
| Web cockpit | [`apps/web/`](apps/web/) | React 19, Vite 6, Three.js, Web Speech API |
| Mobile app | [`apps/mobile/`](apps/mobile/) | Expo SDK 58, React Native |
| Shared TS | [`packages/`](packages/) | `shared-types`, `assistant-core` (EN/AR intent parser), `wow-core` (3D mesh, echo sound, anomaly sentinel), `protocol-codec` |
| Hardware | [`hardware/`](hardware/) | Wiring contract (`wiring.json` → `pins.h`), BOM, maze spec, staged bring-up, visual wiring guide |
| Dev environment | [`docker/`](docker/), [`scripts/`](scripts/) | One container for the whole Linux side; launchers for simulation and the real car |

## Repository layout

```text
.
├── apps/
│   ├── web/                 # Vite + React cockpit (unit tests: *.test.mjs, browser E2E: tests/*.py)
│   └── mobile/              # Expo app (Jest tests in __tests__/)
├── packages/                # shared TypeScript libraries (pnpm workspace)
├── firmware_esp32/          # ESP32 firmware: src/, lib/{core,proto,sim}, include/, test/
├── protocol/                # wire protocol v2 spec + Python reference codec + golden vectors
├── ros2_ws/src/
│   ├── echomaze_interfaces/ # msgs, srvs, ExecutePrimitive action
│   ├── echomaze_bridge/     # ROS ⇄ firmware TCP bridge
│   ├── echomaze_brain/      # autonomy (core/ is pure Python, no ROS)
│   ├── echomaze_ui_bridge/  # HTTP/WebSocket gateway + "Echo" assistant
│   └── echomaze_sim/        # Gazebo worlds, robot model, sim adapter
├── hardware/                # wiring contract, BOM, maze spec, bring-up, wiring guide
├── tools/                   # maze generator, pin generator, wiring checker
├── tests/                   # cross-package suites: contract, e2e, scenarios
├── scripts/                 # e2e_up/down, car_up/down, mac/echomaze launcher
├── docker/                  # dev image (ROS 2 Jazzy + Gazebo Harmonic + PlatformIO)
└── docs/                    # platform guides
```

## Quick start

### Prerequisites

| Tool | Version | Used for |
|---|---|---|
| Docker | Colima or Docker Desktop (macOS), Docker Engine (Linux) | ROS 2 + Gazebo + firmware simulator |
| Node.js | 26 (see [`.nvmrc`](.nvmrc)) | web and mobile apps |
| pnpm | 12 (pinned in `package.json`) | JS workspace |
| uv | any recent | flashing the ESP32 with PlatformIO |

### macOS (Apple Silicon or Intel)

```bash
brew install colima docker docker-buildx pnpm uv
scripts/mac/echomaze setup          # Docker VM, dev image, colcon build, native_sim build, pnpm install
scripts/mac/echomaze up --gui       # simulation + web cockpit + Gazebo GUI in the browser
```

Then open **http://127.0.0.1:5173/** → set the maze size → *Place the car* → pick a mission. The Gazebo view is at
http://127.0.0.1:6080/vnc.html. Stop everything with `scripts/mac/echomaze down`.
Details: [`docs/MAC-SETUP.md`](docs/MAC-SETUP.md).

### Linux

```bash
docker build -t echomaze-dev:jazzy -t echomaze-sim:jazzy -f docker/Dockerfile docker
docker run -d --name echomaze-dev --init --shm-size=1g --cap-add=SYS_NICE \
  -p 8080:8080 -p 127.0.0.1:6080:6080 -v "$PWD":/workspace echomaze-dev:jazzy
docker exec -w /workspace/ros2_ws echomaze-dev bash -c \
  'source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select echomaze_interfaces echomaze_bridge echomaze_brain echomaze_ui_bridge echomaze_sim'
docker exec -w /workspace echomaze-dev bash scripts/e2e_up.sh --size 6 --seed 7
pnpm install && pnpm dev:web -- --port 5173
```

### Maze options

Every launcher accepts the maze generator flags:

```bash
scripts/mac/echomaze up --size 4 --seed 11 --exit 3,3,E      # 4×4 with an exit (for ESCAPE)
scripts/mac/echomaze up --size 8 --seed 42 --loops 0.15      # 8×8 with cycles
scripts/mac/echomaze up --size 5x7 --start-cell 2,3 --start-heading E
scripts/mac/echomaze up --lan                                # reachable from phones on the same Wi-Fi
```

## Running on the real car

1. **Wire it** from [`hardware/WIRING.md`](hardware/WIRING.md) or the visual [`wiring-guide.html`](hardware/wiring-guide.html),
   then follow the staged power-on in [`hardware/BRINGUP.md`](hardware/BRINGUP.md).
2. **Wi-Fi credentials:** `cp firmware_esp32/include/secrets.h.example firmware_esp32/include/secrets.h` and edit it.
   Without a known network the car starts its own access point `EchoMaze-XXXX` (password `echomaze123`, 192.168.4.1).
3. **Flash** with the battery **unplugged**: `scripts/mac/echomaze flash` (or `cd firmware_esp32 && uv run --with platformio pio run -e esp32dev -t upload`).
4. **Start the laptop side:**
   `scripts/mac/echomaze car --host echomaze.local --rows 4 --cols 4` (Linux: `scripts/car_up.sh --host <car-ip> ...` inside the container).
5. Open the cockpit, place the car (tap its cell and facing), then pick a mission. There is no ARM button: the
   car is always armed. Keep a hand on the battery switch, because the battery cut-off is disabled on the car.

## Testing

| Suite | Command | Where |
|---|---|---|
| Firmware unit tests (139) | `pio test -e native` | `firmware_esp32/` |
| Firmware black-box tests | `pio run -e native_sim && python3 -m pytest firmware_esp32/test` | container |
| Protocol codec + golden vectors | `python3 -m pytest protocol` | any Python ≥ 3.9 |
| ROS packages | `python3 -m pytest ros2_ws/src/<pkg>/test` (ROS sourced, `ROS_DOMAIN_ID` ≠ 42) | container |
| Gateway contract (hermetic) | `ECHOMAZE_CONTRACT_MODE=fake-ros python3 -m pytest tests/contract` | container |
| Brain scenarios | `PYTHONPATH=ros2_ws/src/echomaze_brain python3 -m pytest tests/scenarios` | container |
| TypeScript packages | `pnpm -r --filter "./packages/**" run build && pnpm -r --filter "./packages/**" test` | host |
| Web | `node --test apps/web/src/*.test.mjs && pnpm --filter @rc-car/web build` | host |
| Mobile | `pnpm --filter @rc-car/mobile typecheck && pnpm --filter @rc-car/mobile test` | host |
| Hardware contract | `python3 tools/check_wiring.py && python3 tools/gen_pins.py && git diff --exit-code firmware_esp32/include/pins.h` | any |

`scripts/mac/echomaze test` runs the main suites in one go. All of them run in
[GitHub Actions](.github/workflows/ci.yml) on every push and pull request.

## Documentation

- [`protocol/PROTOCOL.md`](protocol/PROTOCOL.md) — wire protocol v2.4
- [`firmware_esp32/MOTION.md`](firmware_esp32/MOTION.md) — motion primitives and the motion model
- [`firmware_esp32/SIM_HAL.md`](firmware_esp32/SIM_HAL.md) — the simulator ⇄ firmware UDP HAL
- [`ros2_ws/src/echomaze_brain/REALIGN.md`](ros2_ws/src/echomaze_brain/REALIGN.md) — placing the robot and heading frames
- [`ros2_ws/src/echomaze_sim/README.md`](ros2_ws/src/echomaze_sim/README.md) — simulator, sonar fault injection
- [`hardware/`](hardware/README.md) — wiring, BOM, maze, bring-up
- [`docs/MAC-SETUP.md`](docs/MAC-SETUP.md) — macOS development environment
- [`AGENTS.md`](AGENTS.md) — conventions for contributors and AI coding agents

## Team

| Member | Student ID | Role |
|---|---|---|
| Ali Omar | 231014824 | Software, ROS 2 and the robot brain |
| Youssef Ibrahim | 231006132 | Mobile app |
| Yassin Rabie | 231006624 | Hardware connections |
| Engy Aly | 231017969 | Web app |
| Jaidaa Magdy | 231004747 | Algorithms and logic |

## Contributing

Issues and pull requests are welcome — see [`CONTRIBUTING.md`](CONTRIBUTING.md). Please report security issues
privately as described in [`SECURITY.md`](SECURITY.md).

## License

[MIT](LICENSE) © 2026 Ali Omar. Fritzing part artwork in `hardware/assets/` is CC-BY-SA 3.0
(see [`hardware/assets/ATTRIBUTION.md`](hardware/assets/ATTRIBUTION.md)).
