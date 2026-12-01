# EchoMaze on macOS (Apple Silicon)

The project was built on Ubuntu, where ROS 2 ran from a host rootfs (`environments/`) and only Gazebo was in
Docker. ROS 2 Jazzy does not run natively on macOS, so on the Mac **the whole Linux side runs in one
container** and only the web/mobile apps and ESP32 flashing run natively.

```
macOS (native)                         Colima VM (arm64 Linux) -> container "echomaze-dev"
-------------------------------        -------------------------------------------------------
web cockpit  (pnpm, Vite :5173)  --->  ui_bridge :8080  <- brain <- echomaze_bridge -TCP-> firmware
mobile app   (Expo / APK)        --->  (8080 published on all interfaces: phones on the Wi-Fi)    |
browser: Gazebo GUI via noVNC :6080    Gazebo Harmonic + ros_gz_bridge + sim_adapter  <-UDP-> native_sim
ESP32 flashing (uv + PlatformIO, USB)  real car: echomaze_bridge -> TCP <car-ip>:5000 over Wi-Fi
```

## What is installed (all via Homebrew, no sudo, removable with `brew uninstall`)

| Tool | Why | Disk |
|---|---|---|
| `colima` + `docker` CLI + `docker-compose` + `docker-buildx` | Docker engine in a lightweight VM (Apple Virtualization.framework, virtiofs) | VM disk is sparse, capped at 60 GB, ~5 GB used |
| image `echomaze-dev:jazzy` (also tagged `echomaze-sim:jazzy`) | `docker/Dockerfile`: ros-base + Gazebo Harmonic + only the Python deps the stack imports | ~4 GB |
| `pnpm` | JS workspace; its global store + copy-on-write clones mean packages are stored once | ~1 GB store |
| `uv` | runs PlatformIO on demand for flashing (`uv run --with platformio pio ...`) | small |
| `~/.platformio` | ESP32 toolchain, pinned to espressif32 8.0.0 (Arduino-ESP32 3.3.12) | ~4 GB |

VM size: 6 CPUs / 8 GB RAM (override with `ECHOMAZE_VM_CPUS`, `ECHOMAZE_VM_MEM_GB`). `scripts/mac/echomaze vm-stop`
gives the RAM back when you are not working; any command starts it again.

## Daily commands

```sh
scripts/mac/echomaze up --gui                          # 8x8 sim + web cockpit + Gazebo GUI in the browser
scripts/mac/echomaze up --gui --size 4 --seed 11 --exit 3,3,E   # every scripts/e2e_up.sh maze flag works
scripts/mac/echomaze up --lan                          # also reachable from the phone (prints the Mac's IP)
scripts/mac/echomaze down                              # stop sim / car stack + web (container stays ready)
scripts/mac/echomaze status | shell | build | test | gui
```

- Web cockpit: http://127.0.0.1:5173/ · gateway: http://127.0.0.1:8080/api/status
- Gazebo GUI: http://127.0.0.1:6080/vnc.html?autoconnect=1&resize=scale (software-rendered; uses ~3-4 cores)
- Logs: `logs/*.log` (sim), `logs/car/*.log` (car), `logs/mac-web.log` (web)

## Real car

1. Wi-Fi credentials: edit `firmware_esp32/include/secrets.h` (gitignored; created from `secrets.h.example`,
   which holds placeholder values). The car and the Mac must be on the same network.
2. Flash with the **battery unplugged** (hardware/BRINGUP.md): `scripts/mac/echomaze flash`
   (auto-detects `/dev/cu.usbserial-*` etc.; or pass the port). Serial monitor:
   `cd firmware_esp32 && uv run --with platformio pio device monitor -b 115200`.
3. Laptop side: `scripts/mac/echomaze car --host echomaze.local --rows 4 --cols 4 [--start-row R --start-col C --start-heading H] [--lan]`
   (mDNS is resolved on the Mac; or pass the IP the car prints on serial). This runs `scripts/car_up.sh`
   (bridge + `brain_car.launch.py` with cell pitch 0.365 m + ui_bridge). It never auto-arms.
4. Stop: `scripts/mac/echomaze down`.

Check the link in `logs/car/echomaze_bridge.log` (`CONNECTED`). Do **not** rely on `connected` in
`/api/status`: ui_bridge hard-codes it to `true` (`server.py:41`) and `source` defaults to `SIMULATION`.

## Changes made for the Mac (2026-12-01)

- `docker/` (new): Dockerfile, entrypoint, `gui.sh` (Xvfb + noVNC), `setup_ros2.sh` (container replacement for
  the Ubuntu-only `environments/setup_ros2.sh`; RMW = CycloneDDS like the Ubuntu setup; FastDDS made the
  brain's timing tests flaky).
- `scripts/e2e_up.sh`: in-container mode (`ECHOMAZE_IN_CONTAINER=1`): its `docker run/exec` become local commands.
  Linux hosts behave exactly as before.
- `scripts/car_up.sh` / `scripts/car_down.sh` (new): the one-command real-car launcher README.md listed as pending.
- `scripts/mac/echomaze` (new): the Mac launcher.
- `firmware_esp32/platformio.ini`: pinned `platformio/espressif32 @ 8.0.0` (9.0.0, released 2026-11-30, moved to
  Arduino-ESP32 4.x and drops `esp_adc_cal.h`); the Network include uses `${platformio.packages_dir}`, not a hard-coded home directory.
- `pnpm-workspace.yaml`: `esbuild: true` (was the unfilled placeholder `set this to true or false`).
- Portable paths: `echomaze_brain/core/completion_shadow.py` (ML model default; `$ECHOMAZE_ROOT` override),
  `echomaze_sim/test/test_robot_model.py`, `echomaze_brain/test/test_ml_sensor_model.py`.
- `scripts/spawn_robot.sh` honours `ECHOMAZE_SKIP_ROS_SOURCE=1` (as `sim_up.sh` does); its test uses it.

Not set up (large, not needed for sim/car testing): Android SDK/Gradle for building APKs, Rust toolchain for the
legacy `backend/car-gateway`, Nav2/SLAM for the legacy `car_bringup` stack.
