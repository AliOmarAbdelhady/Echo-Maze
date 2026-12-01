# EchoMaze Golden Contract Test Suite

A standalone, canonical contract verification suite for the EchoMaze HTTP REST and WebSocket APIs (`:8080`).

This suite establishes the **single source of truth** for all client interactions (Web Cockpit and Mobile App) and verifies the active Python `rclpy` `echomaze_ui_bridge` against client expectations. The Rust `car-gateway` is retired and is never started by this suite.

---

## 1. Quickstart

### Environment Setup (Virtualenv)

The contract suite uses an isolated virtual environment located in `tests/contract/.venv`:

```bash
# From repository root:
uv venv tests/contract/.venv
uv pip install -r tests/contract/requirements.txt --python tests/contract/.venv/bin/python
```

### Running the Suite (two modes + a no-ROS file)

The suite targets the ROS-attached UI bridge. ARM/DISARM/ESTOP fail closed (HTTP 503) when no ROS node
is attached, so a bare standalone `uvicorn` server can NOT pass the whole suite; that is intended.

**Mode 1 - hermetic fake ROS (CI / offline, `ECHOMAZE_CONTRACT_MODE=fake-ros`).** The fixture starts the
REAL `echomaze_ui_bridge_node` on `:8097` plus `tests/contract/fake_ros/fake_robot_node.py`, which serves the
real interfaces (`/arm /disarm /estop /cmd_wheels /maze/start /maze/stop /autonomy/set` services,
`/robot_state` and `/maze/state` topics) with firmware-like behaviour: DISARMED -> ARMED ACK, state published
as telemetry, wheels refused unless ARMED. Runs on `ROS_DOMAIN_ID=97`, never on :8080/:5000/domain 42.
Needs the project ROS environment (`environments/setup_ros2.sh`, installed `ros2_ws`); the fixture sources it
itself in child processes. Logs: `tests/contract/.logs/`.

```bash
ECHOMAZE_CONTRACT_MODE=fake-ros tests/contract/.venv/bin/pytest tests/contract -q
# run from a clean shell (do not source the ROS env into the pytest process: it shadows the venv)
```

**Mode 2 - real stack (default, `external`; this is E2E case S10, unchanged).** Start the live stack
explicitly, then point the suite at its UI bridge. Nothing is started by the suite.

```bash
ECHOMAZE_BASE_URL=http://127.0.0.1:8080 tests/contract/.venv/bin/pytest tests/contract -v
```

**No-ROS fail-closed tests (`test_no_ros_fail_closed.py`)** always start their own standalone bridge on
`:18097` (any mode): ARM/DISARM/ESTOP return 503 with "Bridge ROS node absent ... delivered", no optimistic
state change (still DISARMED), and no motion is possible (no PWM, autonomy needs ARM). Overrides:
`ECHOMAZE_FAKE_ROS_PORT`, `ECHOMAZE_NO_ROS_PORT`.

Tests that need an armed robot use the `arm_and_wait` fixture, which first places the robot (`POST /api/brain/realign`, accepted only while DISARMED; see `ros2_ws/src/echomaze_brain/REALIGN.md`) because every fresh DISARMED->ARM resets the firmware heading reference and the brain frame must be re-declared (otherwise autonomy start returns 400 'heading frame reset'). The ARM ACK only means "transmitted"; the
armed state is taken from firmware telemetry (EHA-APPS-008). `ECHOMAZE_ROS_INSTALL=<dir>` sources an extra colcon install after the shared one for the fake-ROS mode (isolated builds).

If no backend is responsive in external mode, the suite fails at setup and starts nothing. The old
`ECHOMAZE_AUTO_START` variable is ignored; it could launch the retired Rust gateway.

---

## 2. Test Coverage & Endpoint Inventory

The suite validates every endpoint and channel of the `echomaze_ui_bridge` gateway:

### HTTP REST Endpoints
- `GET /api/status`: Status code 200, JSON schema validation (`status.json`), hardware/simulation mode fields.
- `POST /api/arm`: Arms drive motors, verifies state transition in `/api/status` and `/ws/telemetry`.
- `POST /api/disarm`: Emergency disarms motors, asserts immediate PWM cutoff to 0.
- `POST /api/mode/toggle`: Dynamically switches between `SIMULATION` and `REAL_HARDWARE`.
- `POST /api/mode`: Explicitly sets operational transport mode via JSON payload.
- `GET /api/map`: Serves exported SLAM 80x80 OccupancyGrid (`map.json`).
- `GET /api/maze/heatmap`: Serves Wavefront potential field heatmap (`heatmap.json`).
- `POST /api/maze/solve`: Calculates shortest non-colliding path (`path_solution.json`).
- `POST /api/teleop/acquire`: Exclusive control lease acquisition with duration clamping (`lease_acquire_response.json`).
- `POST /api/teleop/release`: Release active control lease.
- `GET /api/teleop/lease`: Current active lease query (`control_lease.json`).
- `POST /ws/teleop`: Differential drive command dispatch returning applied PWM values (`teleop_post_response.json`).
- `POST /ws/nav`: Nav2 goal waypoint queueing returning 202 Accepted (`nav_post_response.json`).
- `POST /ws/maze`: Maze autonomous mode toggling (`maze_post_response.json`).

- `POST /api/autonomy/start` (operator modes): body `{"mode":"ESCAPE"}`, `{"mode":"A_TO_B","goal_cell":{"row":r,"col":c}}` (A = the robot's current tracked cell; row +north, col +east) or `{"mode":"MANUAL"}` (stop autonomy). 200 -> `autonomy_state.json`; 400 with `detail` for unknown mode / missing / out-of-bounds goal; 409 when the robot is not ARMED. Manual teleop input (non-zero `vx`/`wz`) automatically switches a running autonomous mode to MANUAL.
- `GET /api/autonomy`: current `autonomy_state.json` (mode, stage, goal, fault_reason, exit, pose, maze geometry). Stages: `IDLE`, `ESCAPING`, `NAVIGATING`, terminal `ESCAPED` / `ARRIVED`, failure `FAULT` (reason in `fault_reason`).
- Live pose: `/ws/telemetry` frames and `/ws/maze` updates carry `pose {row,col,heading(0=N..3=W),heading_label,x,y,theta,inside_maze}` plus `mode`/`stage`/`goal`.

### WebSocket Channels
- `GET /ws/telemetry`: 20 Hz telemetry stream validation (`telemetry.json`), cadence measurement (20 Hz ± 25%), clean reconnect resilience, and multi-client streaming.
- `GET /ws/teleop`: Bidirectional WebSocket teleop twist control.
- `GET /ws/maze`: Real-time `MazeStateUpdate` potential broadcast (`maze_update.json`).
- `GET /ws/map`: Occupancy grid change stream.

### Edge-Case & Error Behaviors
- **Lease Expiry & Timeout:** Verifies control lease expires automatically when duration elapses.
- **Multi-Client Contention:** Rejects competing client with `409 Conflict` while lease is held.
- **Unauthorized Release:** Non-holding client cannot release another's lease (`403 Forbidden`).
- **Malformed JSON Handling:** Every POST endpoint rejects invalid JSON syntax with `4xx` (never `500`).
- **Extreme Speed Input Clamping:** High velocities (e.g. `vx=9999`) are cleanly clamped to differential PWM `[-255, 255]`.

---

## 3. JSON Schemas (`tests/contract/schemas/`)

All schemas strictly enforce the client expectations defined in `packages/shared-types` and consumed by `apps/web` and `apps/mobile`:
- `status.json`
- `map.json`
- `heatmap.json`
- `telemetry.json`
- `teleop_post_response.json`
- `nav_post_response.json`
- `maze_post_response.json`
- `maze_update.json`
- `lease_acquire_response.json`
- `control_lease.json`
- `path_solution.json`
