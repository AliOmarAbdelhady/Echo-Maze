# EchoMaze E2E matrix

Run the suite from the project root with the isolated ROS 2 Jazzy environment:

```bash
source environments/setup_ros2.sh
tests/contract/.venv/bin/pytest tests/e2e -v
```

Each test starts and tears down its own Gazebo/native_sim/ROS stack. S1 cold boots
both 4x4 and 8x8 mazes with five seeds each. The other tests use a deterministic
4x4 or 8x8 generated ground-truth maze. Per-scenario deadlines are in
`test_e2e_matrix.py`; logs and generated SDF/JSON files are retained under
`logs/` for diagnosis. To manually keep a stack up, run
`scripts/e2e_up.sh --size 4 --seed 11` and stop it with `scripts/e2e_down.sh`.
The optional web dev server is started with `--web`.

The E2E contract step requires the :8080 service already started by
`echomaze_ui_bridge`; the contract fixture never starts a backend. Its old Rust
gateway auto-start was retired because it could silently test a different stack
than the Gazebo/ROS path, even when `ECHOMAZE_AUTO_START=1` is inherited.

S1 asserts the stage sequence EXPLORING -> COMPLETED (`/maze/start` explores to the goal;
there is no return/speed-run) and that Gazebo ground truth stands in a goal cell. A
`planned_path`, when exported, must be a valid walk on the generator's wall graph. S4 measures Gazebo `/odom` velocity after
the TCP bridge is dropped. S10 runs the canonical contract suite against the
live :8080 service. S11 uses `tcp_jitter_proxy.py` to add a random 50–200 ms
delay to each direction of the TCP stream.

The matrix deliberately fails on missing safety controls and observability. In
particular, sim_adapter needs controllable sonar noise/dropout and the live
teleop path must stop the motors when its lease expires. No test pretends a
missing control has passed.

## Execution notes (2026-11-15)

- Legacy Rust `car-gateway` auto-start baseline: 31 passed, 1 failed. `test_post_set_mode_twice_same_mode_within_1s` timed out on the second `/api/mode` call.
- Explicit ROS UI bridge run: 32 passed in 4.30s with `ECHOMAZE_BASE_URL=http://127.0.0.1:8080` and `ECHOMAZE_AUTO_START=0` while `echomaze_ui_bridge_node` served :8080.
- Gazebo-independent native_sim path: battery sag/ESTOP and sonar dropout/range injection passed. The motor watchdog check failed: the native firmware did not emit zero PWM by 350 ms after the last heartbeat; an earlier telemetry observation reached `FAULT_LINK` after 364 ms.
- The complete live Gazebo matrix was not run while the simulation worker's Gazebo checks were active. The native_sim artifact is present again; `uv run --with platformio pio --version` reports PlatformIO Core 6.2.0, and `e2e_up.sh` can use the documented `uv run --with platformio pio run -e native_sim` fallback when it is missing.
- The live S7 assertion currently detects that `sim_adapter` has no sonar-noise/dropout parameters. The contract suite and live scenarios must be rerun after the remaining component workers finish.
- Source review shows the `/ws/teleop` handler does not consult the active lease; S9 checks plant odometry after expiry and should expose that behavior if it remains.
- Source review also shows sim_adapter publishes actuator-derived motion on `/cmd_vel`, which the ROS bridge subscribes to as a motion command. The full S1/S4 tests are needed to establish whether the live graph loops that signal into repeated commands.

## Target modes (tests/e2e/test_modes.py)

ESCAPE, MANUAL keys, A->B and fault scenarios; see the module docstring and `modes_support.py`.
Run with `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` (the ROS pytest plugins need yaml otherwise) and
`ECHOMAZE_REQUIRE_MODES=1` for the full run. Stack ports :8080/:5000 are exclusive; the stack uses
ROS_DOMAIN_ID=42 (override with ECHOMAZE_E2E_DOMAIN).
