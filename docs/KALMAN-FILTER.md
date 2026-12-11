# HC-SR04 Kalman filtering

## Decision summary

EchoMaze uses two deliberately narrow Kalman applications:

1. Each firmware sonar channel keeps the existing three-echo median, then applies a scalar random-walk Kalman filter while the scene is static. Missing echoes perform prediction only and remain invalid. A normalized-innovation gate rejects spikes; two mutually consistent rejected medians re-initialize the filter so it does not smooth across a turn or wall opening.
2. The brain fuses commanded FWD travel with the stable pre/post front-range difference. It only replaces the uncertainty contributed by that FWD after the existing travel ruler says both sample sets are consistent and both ranges are inside the 760 mm reliable window. Earlier pivot uncertainty is retained. A dropout, deflection, changed target or gated innovation cannot anchor the pose.

The front firmware Kalman stage is bypassed whenever `frontPriority` or `frontOnly` is active. Those modes cover FWD cruise and its at-rest alignment/creep phases. The primitive controller therefore sees exactly the previous median-only front path; the filter cannot delay a stop. The filter is active again for stationary wall observations.

No safety state or threshold changed: ARM still requires an operator action, E-STOP remains latched until DISARM -> ARM, the watchdog remains 200 ms, and no echo remains invalid/UNKNOWN rather than OPEN.

## Research

- Al Tahtawi, [“Kalman Filter Algorithm Design for HC-SR04 Ultrasonic Sensor Data Acquisition System”](https://journal.ugm.ac.id/ijitee/article/view/36646) ([PDF](https://journal.ugm.ac.id/ijitee/article/download/36646/21341)), uses the scalar discrete Kalman equations, determines measurement covariance from raw stationary variance, and tests `Q=1e-3`, `1e-5`, and `1e-6`. Smaller Q reduces variance but slows step response; its nominal `Q=1e-5` had about a one-second transient at the paper's sampling/setup. This supports measuring R and validating both steady state and steps, not copying its numbers.
- Setiawan et al., [“Distance Estimation on Ultrasonic Sensor Using Kalman Filter”](https://doi.org/10.12928/biste.v5i2.8089) ([PDF](https://journal2.uad.ac.id/index.php/biste/article/download/8089/3606/30216)), reports `R=100`, `Q=0.01` after trial-and-error in its centimetre-scale Arduino setup and notes a 4–6 second settling time. Those values are not portable to EchoMaze's millimetres, median prefilter, cadence, geometry or motion.
- The UGM JULIET paper, [“Implementasi Algoritma Filter Kalman pada Sensor Jarak HC-SR04”](https://journal.ugm.ac.id/juliet/article/download/71147/33328), reports mean standard deviation falling from 0.3831 to 0.0173 across five stationary distances, but samples every 0.5 seconds. It demonstrates stationary noise reduction, not safe response to a moving robot or a changing wall.
- Welch and Bishop, [“An Introduction to the Kalman Filter”](https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf), gives the scalar random-constant model used here: prediction `P-=P+Q`, gain `K=P-/(P-+R)`, update `x=x-+K(z-x-)`, and `P=(1-K)P-`.
- NASA's [Navigation Filter Best Practices](https://ntrs.nasa.gov/api/citations/20250002787/downloads/20250002787.pdf) describes editing outlying measurements with the squared innovation normalized by innovation covariance and compared with a chi-square threshold. For one scalar measurement, EchoMaze's firmware threshold `NIS=16` is a four-sigma gate; the brain travel fusion uses the stricter `NIS=9` three-sigma gate.
- The [HC-SR04 user manual](https://robu-prod-media.s3.ap-south-1.amazonaws.com/uploads/2014/08/edited_HC-SR04-User-Manual-1.pdf) specifies a nominal 2–400 cm range, 3 mm resolution, effective angle below 15 degrees and 30-degree measuring angle. The 20 mm lower limit is a nominal specification, not proof that every installed sensor is reliable at 20 mm.
- Ultrasound reflected from a smooth planar surface is predominantly specular; oblique incidence can direct energy away from the receiver ([Physics Education study](https://iopscience.iop.org/article/10.1088/1361-6552/ae99c3)). That agrees with the real-car smooth-wall dropouts. A Kalman filter must skip these updates; it cannot reconstruct an echo that did not return.

The papers agree that covariance selection determines the noise/response tradeoff. They use different units, sample periods, surfaces, and filters, so their numeric R/Q values disagree in scale but not in principle. EchoMaze therefore uses installed-car variance for R, conservative process uncertainty for Q, explicit innovation gating, and step re-initialization.

## Models

### Firmware range filter

For each median measurement `z_k` in millimetres:

```text
x^- = x
P^- = P + Q
innovation = z - x^-
S = P^- + R
NIS = innovation^2 / S
K = P^- / S
x = x^- + K * innovation
P = (1 - K) * P^-
```

If there is no echo, only `P=P+Q` runs and the channel's `valid` flag remains false. If NIS exceeds the gate, the measurement does not modify x or P. Two rejected median values within 25 mm of each other re-seed x: this distinguishes a persistent new wall/opening from a one-sample spike. Two consecutive misses also make the existing median history stale, so the next echo re-seeds both the median and Kalman stages immediately.

The path order is:

```text
echo pulse -> raw millimetres -> per-channel linear calibration -> median-of-3 -> Kalman -> consumers
```

Calibration is intentionally upstream so R and Q stay in corrected millimetres. During any front FWD/align mode, the last arrow is `median -> consumers`, with the Kalman state merely synchronized to that median.

### Brain commanded-travel fusion

For a commanded travel `u`, the prior is `travel ~ N(u, sigma_motion^2)`. If stable pre/post samples observe the same wall, `z = front_pre - front_post` with `R_travel = 2*sigma_range^2`. The same scalar equations fuse u and z. The result's signed error and posterior sigma replace only the 45 mm p90 contribution that `ForeAftUncertainty.on_fwd()` added for the latest unanchored move. Existing pivot/earlier-move uncertainty is kept and added conservatively.

This relative ruler cancels a fixed front-sensor bias. It does not provide an absolute lattice offset, so it cannot erase uncertainty accumulated before the move. Absolute front anchoring still uses the existing map/band checks and needs the tape-measured nominal-distance calibration below.

## Initial calibration

The coordinator collected `logs/calib/sonar_stationary_1.csv` on 2026-12-09 with the real car still and DISARMED for 30 seconds. This ignored log is evidence, not a source file. ROS published about 1,330 rows per channel, but consecutive messages repeat a slower sonar sample. Sampling every at least 100 ms leaves 270 front, 269 left and 268 right observations:

| Channel | Mean (mm) | Variance (mm^2) | Std dev (mm) | Selected R (mm^2) |
|---|---:|---:|---:|---:|
| Front | 559.8 | 0.42 | 0.65 | 9 (3 mm floor) |
| Left | 213.4 | 31.00 | 5.57 | 36 (6 mm floor) |
| Right | 485.8 | 11.10 | 3.33 | 36 (6 mm floor) |

Caveats:

- These are existing three-sample median outputs, not raw single echoes. Raw R is higher.
- Distances were not tape-measured, so the means cannot calibrate scale, offset, or `front_band_nominal_mm`.
- The left sensor saw an oblique/far surface, intentionally making the side R conservative for a difficult return.
- The capture had zero dropouts and therefore does not estimate real open-side dropout probability.

The firmware uses `R_front=9 mm^2`, `R_side=36 mm^2`, and static `Q=1 mm^2/sample`. Q is intentionally large enough that covariance does not collapse to false certainty, while the two-confirmation reset supplies prompt step response. The brain uses `sigma_motion=45 mm` from the existing unanchored-FWD model and conservative `sigma_range=5 mm`; for a clean 365 mm ruler this gives a posterior travel sigma of about 7 mm.

## Required tape-measured follow-up

Do this before claiming final real-car calibration. Do not flash or move the car without the operator.

1. Put the DISARMED car in a rigid jig, square to a hard flat wall. Tape-measure from each transducer face, not the bumper. Use at least 100 mm for each side and 150 mm plus 575 mm for the front. Add intermediate distances across the working range if time permits.
2. Log at least 500 independent raw echoes per channel and distance, including timestamp, raw pulse width, calibrated millimetres, validity/dropout, median and Kalman output. Do not treat repeated 44 Hz ROS publications as independent echoes.
3. Fit the per-channel scale/offset using the separate sonar calibration tool. On held-out runs, compute residual mean and unbiased sample variance `R = sum((e_i - mean(e))^2)/(N-1)`. Report dropout rate separately. Inspect a histogram/Q-Q plot; use the central Gaussian component for R and retain the NIS gate for the outlier component.
4. Repeat stationary captures perpendicular and at representative oblique angles. Choose R no smaller than the worst normal maze-wall case. Never reduce R merely to make a plot smoother.
5. For Q during motion, run repeated operator-approved one-cell moves from tape-marked starts, measure true travel/stop distance, and estimate the variance of motion-model residuals. Start from the current 45 mm p90 model, then tune on held-out moves.
6. Validate with constant-distance noise, dropouts, isolated 20–65 mm spikes, an abrupt wall opening/turn, and a moving front wall. Record RMS error, 95th-percentile error, dropout handling, false gate rate, two-sample re-initialization time, and FWD stop distance.
7. Check NIS on held-out inlier data. A systematically high NIS means R/Q is too small or the model is wrong; systematically low NIS means uncertainty is inflated. Optimize accuracy and response together, then rerun simulator and real-car supervised trials.

## Switches and tuning locations

- Firmware one-line rollback: `SONAR_KALMAN_ENABLE = false` in `firmware_esp32/include/robot_config.h`.
- Firmware R/Q/gate/step constants are adjacent to that switch in `robot_config.h`.
- Brain one-line rollback: ROS parameter `fa_kalman_enabled:=false`.
- Brain parameters: `fa_kalman_motion_sigma_mm`, `fa_kalman_range_sigma_mm`, and `fa_kalman_gate_nis`.

The firmware switch affects only the new Kalman stage; per-channel calibration and the pre-existing median remain active. The brain switch affects only the new FWD uncertainty correction; the travel checker and conservative `ForeAftUncertainty` behavior remain active.

## Test coverage

The C++ and Python unit tests cover constant-distance convergence, covariance growth on dropout, isolated spike rejection, confirmed step re-initialization, changed-target rejection, and commanded-travel fusion without FWD stop lag. The existing firmware adversarial tests continue to exercise sudden obstacles, blind periods, close-then-invalid behavior, FWD alignment and the E-STOP/watchdog invariants.

### Validation run on 2026-12-09

- `docker exec -w /workspace/firmware_esp32 echomaze-dev bash -lc 'pio test -e native'`: **118/118 passed** in 0.708 s.
- `docker exec -w /workspace/firmware_esp32 echomaze-dev bash -lc 'source /workspace/environments/setup_ros2.sh && pio run -e native_sim && python3 -m pytest test -q'`: **build passed** in 0.250 s. The immediately following isolated tests produced **37 passed, 2 failed, 1 xfailed** in 94.39 s: `test_watchdog_cutoff_within_350ms_over_50_trials` missed its wall-clock bound on trial 50, and `test_scan_bridge_stop_during_recentre_reaches_zero_pwm_within_500_ms` did not complete its TCP handshake. `native_sim` excludes `hal_esp32`, so the firmware range filter is not in either failing path; both failures are reported, not waived.
- `uv run --with platformio pio run -e esp32dev`: **passed** in 11.285 s; RAM 65,652/327,680 bytes (20.0%), flash 995,655/1,310,720 bytes (76.0%). The ESP32 was not flashed.
- `ROS_DOMAIN_ID=77 ... pytest test/test_range_kalman.py`: **6/6 passed** in 0.91 s.
- `docker exec -w /workspace/ros2_ws/src/echomaze_brain echomaze-dev bash -lc 'source /workspace/environments/setup_ros2.sh && export ROS_DOMAIN_ID=77 && python3 -m pytest test -q -p no:cacheprovider'`: **1161 passed, 5 failed, 21 warnings** in 525.80 s. The failures are in concurrently changed retry/early-stop behavior: two assertions expect a “twice” failure but the current code reports “4 times”; three front-check cases remain NAVIGATING. The Kalman-specific suite is green.
- Focused brain range/pose set (`test_range_kalman.py`, `test_front_check.py`, `test_r34_pose_axes.py`) before the concurrent early-stop edits settled: **124 passed, 2 teardown warnings** in 86.31 s.

The required `/tmp/maze_stress.py 300 1` run changed while the navigator and early-stop logic were being changed at the same time. Before this task it reported SCAN 38/300, A_TO_B 252/300, ESCAPE 247/300, DEMO 249/300. After the shared-worktree edits it reported SCAN 167/300, A_TO_B 243/300, ESCAPE 183/300, DEMO 161/300. This pure-core benchmark does not execute the ESP32 sonar HAL or `EchoMazeBrainNode` FWD Kalman hook, so the delta is not attributable to this filter; it is recorded exactly because the task required before/after evidence.

A live Gazebo stack and the real car were not exercised: the task explicitly prohibited starting/rebuilding the running stack, using ROS domain 42, calling the gateway, or flashing/touching the car. The coordinator must run the supervised simulator/real-car acceptance after the tape calibration above.
