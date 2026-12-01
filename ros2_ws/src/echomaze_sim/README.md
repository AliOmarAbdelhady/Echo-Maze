# EchoMaze simulator

Run the headless simulator with `scripts/sim_up.sh` (the Docker Compose file
starts this script with the default 8x8 world). The `sim_adapter_node` accepts
live ROS 2 parameters for deterministic sonar fault injection. Set them from a
ROS 2 shell after the adapter starts:

```bash
source /opt/ros/jazzy/setup.bash
ros2 param set /sim_adapter_node sonar.front.noise_sigma_m 0.01
ros2 param set /sim_adapter_node sonar.left.dropout_probability 0.25
ros2 param set /sim_adapter_node sonar.right.stuck_value_m 0.20
ros2 param set /sim_adapter_node sonar.front.spike_probability 0.05
ros2 param set /sim_adapter_node sonar.front.spike_delta_m 0.75
```

Each sensor (`front`, `left`, `right`) has the same parameters:

| Parameter | Default | Meaning |
|---|---:|---|
| `sonar.<sensor>.noise_sigma_m` | `0.0` | Gaussian noise standard deviation in meters, sampled per sonar ping |
| `sonar.<sensor>.dropout_probability` | `0.0` | Probability that a ping returns no echo; encoded to firmware as invalid `-1` |
| `sonar.<sensor>.stuck_value_m` | `-1.0` | Fixed range in meters; `-1.0` disables the stuck sensor fault |
| `sonar.<sensor>.spike_probability` | `0.0` | Probability of adding a spike on a ping |
| `sonar.<sensor>.spike_delta_m` | `0.0` | Signed range offset in meters when a spike occurs |

Faults are applied when the sequential sonar emulator fires that sensor, so
probabilities are per ping rather than per Gazebo LaserScan update. Processing
order is dropout, stuck value, Gaussian noise, then spike. A dropout takes
precedence over all other configured faults. Values outside the sensor's
20–4000 mm range become invalid no-echo readings. The global
`sonar.random_seed` parameter defaults to `0`; changing it resets the random
sequence for reproducible scenarios.

## Gazebo GUI on the laptop screen (opt-in)

Headless stays the default (CI, `scripts/e2e_up.sh`). To see the window:

```bash
ECHOMAZE_SIM_GUI=1 scripts/sim_up.sh [world.sdf]     # from a desktop terminal
```

On a host without Gazebo this runs the container through
`docker-compose.yml` + `docker-compose.gui.yml`, which forward the X display
(works on X11 and on Wayland sessions via XWayland), mount your Xauthority
cookie read-only, set `QT_QPA_PLATFORM=xcb`, and call
`xhost +SI:localuser:root` (local user only, never network hosts; reverted on
exit). Inside the container the script then runs `gz sim -g` next to the
headless server. If the GPU path fails, `LIBGL_ALWAYS_SOFTWARE=1
ECHOMAZE_SIM_GUI=1 scripts/sim_up.sh`. Verified under Xvfb (`DISPLAY=:99`): the
Gazebo Sim window renders the maze and `echomaze_robot`.

## Maze flavours (tools/gen_maze_world.py)

* Default / `--no-exit`: sealed outer wall (Escape-with-no-exit test).
* `--exit ROW,COL,SIDE` (e.g. `7,3,N`): omits that outer-wall segment; the cell
  must be on the border and SIDE must face outside. Recorded as
  `metadata.exit` in the JSON.

## Fault: `fault.turn_stall`

`ros2 param set /sim_adapter_node fault.turn_stall true` suppresses chassis
yaw only (motors still driven, translation unaffected); used to test the
firmware turn-timeout path. Bool, live-settable; non-bool is rejected.

## Ground-truth pose

`gz topic -e -n 1 -t /world/echomaze_world/dynamic_pose/info` (inside the
container, after `source /opt/ros/jazzy/setup.bash`); entity `name:
"echomaze_robot"` in the `pose` list, world frame, yaw from the quaternion.

The adapter's authoritative wire and timing contract is
[`SIM_HAL.md`](SIM_HAL.md), which points to
[`firmware_esp32/SIM_HAL.md`](../../../firmware_esp32/SIM_HAL.md).
