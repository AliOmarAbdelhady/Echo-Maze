# Brain closed-loop integration harness

## Purpose and boundary

`tools/maze_stress.py` is intentionally fast, but it calls the pure `Navigator`
directly. It cannot detect bugs in ROS delivery, `/autonomy/set`, the
`/execute_primitive` action, post-motion `CELL_OBS`, front-ruler collection,
fore-aft Kalman fusion, or the node's SCAN/A_TO_B/ESCAPE recovery wiring.

`tools/brain_closed_loop.py` fills that gap. It runs the real
`EchoMazeBrainNode` in a `MultiThreadedExecutor` with a fake bridge that only
communicates over the production ROS topics, service, and action. The bridge
owns a hidden ground-truth maze and physical pose; the brain sees neither.
Every forward request is checked against ground truth before simulated motion,
and the runner reports terminal stages, obstacle-gate stops, physical
collisions, and learned-map contradictions.

The official ROS 2 integration-testing tutorial launches the system and the
active tests together, uses `ReadyToTest`, recommends RMW isolation, and uses
`WaitForTopics` instead of arbitrary startup sleeps:

- <https://github.com/ros2/ros2_documentation/blob/rolling/source/Developer-Tools/Debugging/Testing/Integration.rst>
- <https://github.com/ros2/launch/blob/rolling/launch_pytest/README.md>
- <https://github.com/ros2/examples/blob/rolling/launch_testing/launch_testing_examples/launch_testing_examples/hello_world_launch_test.py>

This repository's Jazzy container does not install `launch_testing`,
`launch_testing_ros`, or `launch_pytest`. More importantly, launching a new
process for every random maze would dominate a 60-scenario stress run. The
harness therefore follows the same in-process DDS pattern as
`test_brain_node_modes.py` and `test_scan_ros.py`: real ROS publishers,
subscriptions, service, action client/server, and a multi-threaded executor,
but deterministic construction and teardown in one Python process. The command
must still use `ROS_DOMAIN_ID=77`; it never uses the live-car domain 42.

## Sonar and motion model

The model is deliberately not an oracle:

- Each topic value is the median of three simulated echoes, matching the
  firmware `SonarChannel::samples[3]` boundary.
- Standard deviations are front 3.0 mm, left 5.45 mm, and right 5.0 mm. These
  are the conservative floors derived from the stationary real-car dataset in
  [KALMAN-FILTER.md](KALMAN-FILTER.md), not invented Gaussian noise.
- Near perpendicular walls echo with 99.5% probability. Far/oblique sides echo
  with 45% probability, and far front rays beyond the 760 mm reliable window
  echo with 35% probability. A missing echo remains invalid/UNKNOWN; it is
  never changed to OPEN.
- Rare 20--65 mm raw spikes are injected before the three-echo median.
- `CELL_OBS` mirrors `WallObservation`: twelve post-median channel readings,
  at least three valid readings, majority classification at 220 mm, and the
  170--220 mm flank-graze UNKNOWN band.
- The actual car refreshes each sonar about every 120 ms in a sequential cycle
  while telemetry republishes at about 44 Hz. The harness preserves the refresh,
  phase, repeat, and telemetry ratios at four-times wall-clock speed. This is a
  test-time scale only; sample counts and ordering do not change.
- A configurable default 2% primitive failure occurs before motion. A forward
  requested into a wall is stopped by the modeled firmware obstacle gate and
  counted as `obstacle_stops`, not as a physical collision.

The HC-SR04 sheet recommends cycles longer than 60 ms to avoid trigger/echo
interference, and ROS defines `Range.header.stamp` as the time the ranger
returned the reading:

- <https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf>
- <https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/Range.msg>

The current protocol contains no per-channel acquisition timestamp, so the
bridge stamps each repeated telemetry frame at receipt time. The integration
harness exposed a real node bug: `_collect_front_samples` counted three 44 Hz
repeats of the old pre-FWD range as three independent post-FWD samples. A
refresh-spaced sampler now admits at most one front value per 120 ms by default.
The regression test demonstrates the exact old `[426, 426, 426]` false
zero-travel median and the corrected `[426, 61, 61]` series. The interval is a
ROS parameter (`front_check_independent_sample_s`, default `0.12`) rather than a
magic number.

## Comparison with established designs

### Micromouse exploration

The mackorone MMS simulator provides a narrow motion/wall API and explicit
crash/reset simulation, which is the same fundamental separation used here:
the controller never reads simulator truth. Its Python example is only a
left-wall follower, so it does not address uncertain sonar, pose belief, or
safe recovery:

- <https://github.com/mackorone/mms>
- <https://github.com/mackorone/mms-python/blob/main/Main.py>

UKMARS `mazerunner-core` is the closest concrete embedded reference. Its
`Maze::flood()` is a queue-based cell-distance flood; during search it treats
UNKNOWN edges as open, senses walls at the current cell, updates shared edges,
and floods again. It prefers continuing straight among equal-cost neighbors.
It assumes calibrated reflective sensors and writes every boolean no-wall as
an exit. EchoMaze differs deliberately: HC-SR04 no-echo is UNKNOWN, never OPEN;
wall evidence is voted; a move may be provisional because there are no wheel
encoders; and unsafe ambiguity ends in a bounded fault rather than continued
motion.

- <https://github.com/ukmars/mazerunner-core>
- <https://micromouseonline.com/micromouse-book/mazes-and-maze-solving/solving-the-maze/>
- <https://ieee.ics.uci.edu/micromouse/floodfill.html>

The IEEE/UCI and Micromouse Online descriptions both present flood fill as a
goal-outward breadth-first distance field followed downhill by the mouse.
EchoMaze uses the same grid-search idea, but SCAN has a different objective:
resolve reachable physical edges safely, including an outer exit, despite
dropouts and uncertain pose. Green Ye's original `greenye.net` notes were also
searched, but the HTTPS endpoint currently presents an invalid certificate and
the HTTP paths return 404; Micromouse USA still identifies Green Ye's project
site. No unavailable text was treated as evidence:
<https://micromouseusa.com/?page_id=20>.

### Probabilistic mapping and localization

*Probabilistic Robotics* separates occupancy mapping from localization. Its
standard occupancy-grid posterior assumes the robot path is known, while
Markov localization maintains a belief over possible poses. That distinction
is central here: a sonar wall bit is not allowed to become certain map evidence
when fore-aft pose is uncertain. EchoMaze stores probabilities as bounded edge
votes rather than dense log-odds because a maze has a small discrete set of
shared wall edges, and uses a discrete Markov recovery only when pose becomes
ambiguous:
<https://docs.ufpr.br/~danielsantos/ProbabilisticRobotics.pdf> (sections 7.3 and
9.2).

### Recovery behavior

Nav2's default behavior tree wraps planning and control in bounded contextual
recoveries, then rotates through clear-costmap, spin, wait, and backup before
retrying navigation. EchoMaze follows the bounded retry/reobserve/replan
principle, but cannot copy those physical recoveries blindly: backing up or
spinning without encoders can make the cell pose less certain, and clearing
confirmed maze walls would be unsafe. It therefore uses evidence-specific
re-sensing, limited turns/recentering, Markov pose recovery, then a safe
terminal FAULT/INCOMPLETE state:

- <https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/detailed_behavior_tree_walkthrough/detailed_behavior_tree_walkthrough/>
- <https://github.com/ros-navigation/navigation2/blob/main/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml>
- <https://github.com/ros-navigation/navigation2/blob/main/nav2_behavior_tree/plugins/control/recovery_node.cpp>

## Commands

Small always-on pytest sample (two random mazes per mode):

```bash
docker exec -w /workspace/ros2_ws/src/echomaze_brain echomaze-dev bash -lc \
  'source /workspace/environments/setup_ros2.sh; export ROS_DOMAIN_ID=77; \
   python3 -m pytest test/test_brain_closed_loop.py -q -p no:cacheprovider'
```

Stress run (20 random mazes per mode, measured-noise model, 2% motion failures):

```bash
docker exec -w /workspace echomaze-dev bash -lc \
  'source /workspace/environments/setup_ros2.sh; export ROS_DOMAIN_ID=77; \
   python3 /workspace/tools/brain_closed_loop.py 20 --seed 11 --timeout 45'
```

Use `--ideal`, `--motion-fail-rate`, repeated `--mode`, and `--seed` for A/B
runs. The command exits nonzero if any collision or map contradiction occurs.

## Results

### Real-node harness

Measured-noise model, 2% pre-motion primitive failures, seed 11, 20 random
mazes per mode:

| Mode | Success | Collisions | Map errors | Obstacle stops | Mode elapsed |
|---|---:|---:|---:|---:|---:|
| SCAN | 20/20 | 0 | 0 | 0 | 137.7 s |
| A_TO_B | 20/20 | 0 | 0 | 0 | 85.6 s |
| ESCAPE | 20/20 | 0 | 0 | 0 | 200.2 s |

The total was 423.5 seconds (7:03.5), under the ten-minute target. Every run
reached its intended terminal success stage. The always-on sample ran two
random mazes per mode and the independent-refresh regression: `2 passed in
50.89s`. The final complete brain package suite on `ROS_DOMAIN_ID=77` was
`1183 passed, 30 warnings in 496.06s`; the warnings are pre-existing test
teardown races in older fake-bridge timers/executor threads, not failures in
the new harness (which explicitly drains terminal STOP before teardown).

### Pure Navigator cross-check

The exact requested final commands produced:

| Run | SCAN | A_TO_B | ESCAPE | DEMO |
|---|---:|---:|---:|---:|
| 300, full noise, indices 0--299 | 300/300 | 300/300 | 300/300 | 300/300 |
| 1000, full noise, indices 0--999 | 998/1000 | 1000/1000 | 1000/1000 | 999/1000 |
| 300, ideal, indices 3000--3299 | 300/300 | 300/300 | 300/300 | 300/300 |
| 300, Gaussian + dropout, indices 2000--2299 | 300/300 | 299/300 | 300/300 | 300/300 |
| 300, full noise, indices 1000--1299 | 298/300 | 300/300 | 299/300 | 300/300 |

The main 300/1000 runs had zero collisions and zero map errors. Remaining main
1000 failures were two bounded `Markov recovery unresolved after 6 steps`
SCAN_INCOMPLETE outcomes (mazes 552 and 588), plus one demo sequence where the
scan moved outside the configured grid and both later modes safely returned
LOST (maze 674). The Gaussian/dropout alternate range had one A_TO_B false
ARRIVED: belief `(1,2)` while truth was `(1,3)` (maze 2175), with zero map
errors. The alternate full-noise range had two bounded Markov failures and one
ESCAPE obstacle-repeat fault (maze 1132); that outlier accumulated 12 map
contradictions after nine safe obstacle stops, but zero physical collisions.
It is a reproducible remaining defect under that fault sequence and must not be
hidden by the aggregate success rate.

At dispatch start, before other Round 2 navigation changes landed in the shared
tree, the exact 300-maze baseline was SCAN 146/300, A_TO_B 298/300, ESCAPE
292/300, and DEMO 298/300 (zero collisions/map errors). The dispatch-start
1000 output retained only the SCAN line, 466/1000, before terminal output was
truncated; it cannot honestly be reconstructed from the subsequently modified
shared working tree.

## Limitations and remaining evidence

- The bridge/firmware wire codec and ESP32 motor control are outside this
  harness; native firmware and Gazebo tests cover those layers.
- Timing is ratio-faithful but accelerated four times. Run the same suite with
  `HARNESS_TIME_SCALE = 1.0` when validating absolute scheduler deadlines.
- Gaussian/dropout probabilities cannot replace a tape-measured, multi-distance
  calibration. The exact remaining real-car procedure is in
  [KALMAN-FILTER.md](KALMAN-FILTER.md).
- The harness intentionally reports safe SCAN_INCOMPLETE/FAULT outcomes rather
  than weakening no-echo or pose-certainty gates to inflate pass rate.

