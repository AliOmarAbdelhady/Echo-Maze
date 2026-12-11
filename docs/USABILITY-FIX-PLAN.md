# Real-car usability fix plan (2026-12-08)

Owner report: autonomy (Scan, Escape) often does not finish; "Target unreachable through the confirmed scan
openings" appears; go-to-cell should work without a full scan; switching between Escape / Scan / Manual /
Go-to-cell mid-run is hard; the car loses its position too often and needs Recover.

Status legend: ✅ fixed and tested · 🔧 in progress · 📋 planned · 🧑 needs the owner (hardware / decision)

| # | Problem | Root cause (evidence) | Fix | Status |
|---|---|---|---|---|
| 1 | "Target unreachable through the confirmed scan openings" | After ANY scan (even unfinished), go-to-cell only planned through openings the scan had confirmed (`brain_node.py` `known_only`). Brain log 2026-12-08: 6 refusals after a partial scan. | Use confirmed openings when they reach the goal; if the scan is **incomplete**, explore towards the goal treating unknown edges as open and re-plan at every new wall (micromouse flood-fill). Only a **complete** scan with no path is "unreachable". | ✅ |
| 2 | Go to any cell without scanning | Already supported with no scan (flood-fill exploration); blocked only by #1 after a partial scan. | Covered by #1. | ✅ |
| 3 | Hard to switch modes mid-run | Brain refuses every mode change while a scan runs ("Stop scanning and wait…"); gateway refuses while the scan is stopping (409). The operator had to press Stop, wait, then press the new mode. | Gateway does it in one tap: a new mode request while a scan runs sends SCAN_STOP, waits until the robot is parked (bounded), then starts the requested mode. Same for Manual. Matches the "new goal preempts the old one" pattern used by ROS 2 Nav2. Driving with the D-pad/tilt during a scan asks the scan to park and drives once it is paused. Done in `server.py` (`_park_scan_before_switch`, 8 s bound); tests in `echomaze_ui_bridge/test/test_scan_api.py` (fail on the old code). | ✅ |
| 4 | Autonomy rarely finishes | (a) Laptop Wi-Fi auto-switched away from the car hotspot → `link lost` (bridge log). (b) Right sonar blocked (always 2-6 cm) → false walls → Markov recovery fails. (c) Turns timed out (PWM cap 160, fixed). (d) Front-right motor reversed (fixed by owner). | (a) Put the car on the same Wi-Fi as the laptop (ESP32 station mode) so nothing switches networks. (b) Re-mount the right sonar. (c),(d) done. | 🧑 (a),(b) · ✅ (c),(d) |
| 5 | Position lost after manual driving; "IMU should know where it is" | The IMU gives **heading** well (gyro), but **position** from an accelerometer must be integrated twice and drifts quadratically (Cambridge TR-696: >150 m error after 60 s). The car has no wheel encoders, so manual driving cannot be dead-reckoned (log: "dead-reckon 9500 mm … leaves 0 candidate cells"). | Keep IMU for heading (already used). After manual driving, re-locate from the sonar wall signature against the **scanned map** (Markov / global localisation), using the IMU heading to cut the candidates, before asking for Recover. Make "Place robot" one tap from the map when it is still needed. | 📋 |

## Order of work

1. #1/#2 go-to-cell after a partial scan (brain) - regression test `test_scan_ros.py::test_go_to_cell_after_an_unfinished_scan_explores_instead_of_refusing`.
2. #3 one-tap mode switching (gateway) + regression test.
3. #5 sonar re-localisation after manual driving against the scanned map + test; simulator run.
4. #4(a) Wi-Fi topology: needs the owner's network choice and password in `secrets.h`.

## Sources

- Micromouse flood fill, unknown walls assumed open, re-flood on discovery: https://ieee.ics.uci.edu/micromouse/floodfill.html ,
  https://marsuniversity.github.io/ece387/FloodFill.pdf , https://micromouseonline.com/?p=281
- Goal preemption for mode switching (Nav2 maintainer): https://discourse.openrobotics.org/t/implementation-of-anytime-navigation-algorithms-in-ros-2/28126 ,
  https://www.mathworks.com/help/ros/gs/ros2-actions.html
- IMU-only position drift: https://www.cl.cam.ac.uk//techreports/UCAM-CL-TR-696.pdf
- Markov / global localisation on a known map: https://www.ri.cmu.edu/pub_files/pub1/fox_dieter_1999_3/fox_dieter_1999_3.pdf ,
  https://www.cs.columbia.edu/~allen/F19/NOTES/localization_1_to_4.pdf

## Per-sensor HC-SR04 calibration

- **Problem:** one generic sonar conversion feeds three physically different HC-SR04 installations, so per-unit scale and mounting offsets can move a side reading across the wall threshold or move a front stop away from cell centre.
- **Root cause:** valid echo pulse widths were converted directly to millimetres and then median/Kalman filtered; there was no independent front/left/right systematic-error model. Noise filtering cannot remove a fixed scale or offset error.
- **Fix:** `core/sonar_calibration.h` applies `true_mm = scale * raw_mm + offset_mm` at the ESP32 echo-conversion call site, before `SonarChannel::addSample` and therefore before both filters. Identity defaults preserve current behaviour; invalid/no-echo samples bypass calibration and remain UNKNOWN. `tools/calibrate_sonars.py` collects each ROS range independently or fits an offline CSV, rejects dropouts/outliers, reports residual and within-distance variance, and prints paste-ready constants. The owner procedure is in `docs/SONAR-CALIBRATION.md`.
- **Evidence:** `pio test -e native` passed all 117 cases; the four focused Python tests passed; `native_sim` and `esp32dev` builds succeeded. The reference-free stationary capture reported 0.419 front, 29.728 left and 11.200 right mm², but it cannot produce calibration coefficients. Real-car coefficients and withheld-distance/FWD_CELL verification still require the owner.
- **Sources:** HC-SR04 timing and range ([Elecfreaks datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf), [Multicomp datasheet](https://www.mouser.com/datasheet/2/813/HCSR04-2307007.pdf)); calibration and least squares ([NIST](https://www.itl.nist.gov/div898/handbook/mpc/section3/mpc366.htm), [Mekanova study](https://jurnal.utu.ac.id/jmekanova/article/viewFile/9333/pdf)); temperature dependence ([TI](https://www.ti.com/content/dam/videos/external-videos/en-us/7/3816841626001/6214448537001.mp4/subassets/physics_of_ultrasound_0.pdf), [Cramer 1993](https://doi.org/10.1121/1.405827)); HC-SR04 variance/filter context ([Al Tahtawi 2018](https://doi.org/10.22146/ijitee.36646), [Setiawan et al. 2023](https://doi.org/10.12928/biste.v5i2.8089)).

## Sonar path and native watchdog follow-up

- **Problems:** short HC-SR04 echoes let the next array sensor trigger after only about 40 ms despite the datasheet's >60 ms cycle recommendation; settled observations sampled cached side values three times faster than the physical F/L/R cadence; the one-shot classifier treated no echo as OPEN. Separately, the native watchdog test intermittently observed stale PWM after 350 ms.
- **Root causes:** the sonar delay was measured from echo completion instead of trigger start, `OBS_SAMPLE_MS` was 60 ms while a side updates every 180 ms, and only the accumulated classifier set UNKNOWN bits. The native mock plant consumed exactly one UDP output per 10 ms iteration, so normal jitter accumulated a stale datagram queue; `main_sim` also published one pre-safety-tick output.
- **Fix:** enforce 60 ms between every pair of array triggers, sample settled wall evidence at 180 ms, and mark invalid one-shot channels UNKNOWN. Drain the mock plant's receive queue, timestamp zero PWM in that receiver, and publish native-simulator outputs after `StateMachine::tick`; the 200 ms watchdog and 350 ms test bound are unchanged.
- **Evidence:** committed HEAD failed the watchdog test 3/5 repeated runs and the pre-fix shared tree failed 4/5, proving the failure predates this work; RECENTRE STOP passed 10/10 across those comparisons. After the fix, 250/250 watchdog trials passed (five runs, maxima 225.20–227.90 ms), RECENTRE STOP passed 5/5 (10.7–21.3 ms), and the 119-case native suite passed. Full details are in [SONAR-PATH-REVIEW.md](SONAR-PATH-REVIEW.md).
- **Sources:** [Elecfreaks HC-SR04 datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf), [Multicomp HC-SR04 datasheet](https://www.mouser.com/datasheet/2/813/HCSR04-2307007.pdf), [NewPing implementation](https://github.com/microflo/NewPing/blob/master/NewPing.cpp), [ESP-IDF timer](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32/api-reference/system/esp_timer.html), and [ESP-IDF RMT](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/rmt.html).

## SCAN early-stop recovery

- **Problem:** one failed turn immediately ended a scan as `SCAN_INCOMPLETE`, before the next stationary observation
  could report the gyro-derived absolute cardinal. Starting Scan again after an incomplete run reused its potentially
  disputed map; only a process restart made a clean attempt.
- **Root cause:** the SCAN branch in `Navigator.commit()` bypassed bounded stop/re-sense/retry recovery. Stress
  instrumentation found 211/262 failed full-noise scans ended on that first failed turn. The benchmark also omitted
  the ROS brain's verified-traversal callback after successful simulated forward moves, allowing later flank noise to
  erase an opening the simulated robot had physically crossed.
- **Fix:** SCAN now stops after a failed turn, consumes the absolute-heading observation, accepts a turn whose DONE was
  lost, or retries once only when the measured heading proves it did not turn. A second failure ends honestly. A new
  Scan after `SCAN_INCOMPLETE` creates a fresh map and explorer; explicit `SCAN_PAUSED` resume retains the map. The
  stress harness now mirrors the brain's verified-traversal callback for successful moves; failed moves stay
  unverified. ARM, E-STOP, watchdog, battery, and obstacle-gate rules are unchanged.
- **Evidence:** focused navigator/ROS lifecycle tests pass. The final 300-maze full-noise benchmark is 146/300
  (48.7%), versus 38/300 (12.7%) before; failed-move-only is 165/300 (55.0%), versus 60/300 (20.0%). SCAN had
  **zero collisions and zero map errors** in all final 300-maze runs. Completion is deliberately lower than the unsafe
  intermediate result because repeated interior no-echo is no longer promoted to OPEN: even the idealized benchmark is
  182/300 (60.7%) because its ray model uses no-echo for open corridors, while the real tilted/smooth-wall evidence
  proves no-echo cannot distinguish those corridors from a wall. An honest incomplete scan is required here.
- **Sources:** bounded recovery/retry after command failure ([Nav2 recovery control](https://docs.nav2.org/docs/getting_started/nav2_behavior_trees/nav2_specific_nodes/nav2_specific_nodes.html),
  [Nav2 requirements](https://github.com/ros-navigation/navigation2/blob/main/doc/requirements/requirements.md));
  multiple-hypothesis pose recovery ([Fox, Burgard and Thrun](https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/fox_dieter_1999_3/fox_dieter_1999_3.pdf));
  incremental map evidence ([Thrun](https://robots.stanford.edu/papers/thrun.occ-journal.pdf)); micromouse exploration
  ([IEEE UCI](https://ieee.ics.uci.edu/micromouse/floodfill.html), [IEEE ICARSC](https://ieeexplore.ieee.org/abstract/document/9096193)).

### SCAN recovery round 2

- **Failure diagnosis:** instrumented terminal-reason counts at the 48.7% baseline separated repeated unresolved
  edges (97/300 in the retry experiment), Markov exhaustion (29), disconnected belief (12), deferred look (2),
  out-of-grid travel (1), and repeated turn failure (1). A single flipped flank classification could contradict a
  physically traversed opening and start unnecessary localisation. Failed FWDs ignored the front range ruler before
  Markov recovery. Repeated no-echo readings were also promoted to OPEN, which produced a real wrong border wall in
  stress seed 604. Finally, Markov's contradiction flag referred to the pose before a recovery translation but stayed
  set after the belief and robot moved.
- **Fix:** physical traversal outranks one flank classification; failed SCAN FWD uses stationary pre/post front ranges
  before localisation; absolute gyro heading permits three bounded turn retries; provisional crossings are range
  checked before map access; and cancelling/deferred or sensor-unresolvable edges are parked as UNKNOWN. When all
  classifiable frontiers are surveyed, the result is explicitly `partial_complete` with the unresolved count/reason,
  rather than aborting or inventing occupancy. No-echo supplies zero occupancy evidence, even after a back-off. A
  translated Markov belief may survive exhaustion only when it matches the tracker, the current observation does not
  contradict it, and its posterior is strong (P >= 0.80 and ratio >= 8); it stays provisional until a physical front
  anchor. A new Scan after either incomplete or partial completion starts a fresh map, while Pause/Resume preserves it.
- **Reference comparison:** UKMARS `mazerunner-core` represents UNKNOWN separately and plans exploration through it,
  but its first binary observation locks an edge; that is unsafe for EchoMaze's measured side/no-echo faults. MMS's
  example API similarly assumes binary wall sensing and reports crashes after motion, not probabilistic occupancy.
  EchoMaze therefore keeps UNKNOWN and accumulates head-on evidence, following the log-odds principle that a missing
  measurement causes no update. Nav2's recovery tree informed the bounded retry/reobserve/continue structure rather
  than an unbounded recovery loop.
- **Evidence:** focused SCAN/Markov tests passed 122/122. Full-noise stress improved from 146/300 (48.7%) to 300/300
  (100.0%); a separate 1000-maze run passed 998/1000 (99.8%). Ideal, Gaussian-only, dropout-only, side-flip-only and
  failed-move-only each passed 300/300; full-noise ranges 300-599 and 700-999 passed 298/300 and 300/300. Every listed
  run had **zero collisions and zero map errors**. The two remaining 1000-run failures were honest Markov ambiguity:
  seed 552 ended with P=0.418/0.180 (ratio 2.33), and seed 588's best cell differed from the tracked cell; accepting
  either would weaken map correctness.
- **Noise-model check:** `docs/KALMAN-FILTER.md` measured stationary standard deviations of 0.65 mm front, 5.57 mm
  left and 3.33 mm right, so stress Gaussian sigma 15 mm is conservative. The capture contained no dropouts and cannot
  validate the benchmark's 3% dropout, 2% side flip, or 5% failed-motion rates. Those rates should remain adversarial,
  not be tuned down: the real tilted left sonar has produced no echo at 10 cm, which is precisely why UNKNOWN must not
  become OPEN.
- **Real-car check:** explicitly ARM; start a fresh Scan; inject one and then three turn timeouts while watching the
  next absolute heading; confirm bounded re-sense/retry and no duplicate physical turn. Inject a failed FWD first with
  unchanged pre/post front range and then with a known advance; verify belief/map follow only measured motion. Aim the
  tilted left sonar at the smooth wall and confirm repeated no-echo leaves the edge UNKNOWN and terminal status states
  partial survey. Compare the final map edge-by-edge with maze ground truth, then start a second Scan and verify the map
  is fresh while Pause/Resume retains it. Do not weaken the existing obstacle, E-STOP, watchdog, or ARM gates.
- **Sources:** [Probabilistic Robotics, chapters 7-9](https://docs.ufpr.br/~danielsantos/ProbabilisticRobotics.pdf),
  [Nav2 detailed recovery tree](https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/detailed_behavior_tree_walkthrough/detailed_behavior_tree_walkthrough/),
  [UKMARS mazerunner-core](https://github.com/ukmars/mazerunner-core),
  [Mackorone MMS](https://github.com/mackorone/mms), and
  [IEEE UCI micromouse flood fill](https://ieee.ics.uci.edu/micromouse/floodfill.html).

## ESCAPE and go-to-cell bounded recovery

- **Problem:** a second transient primitive failure ended ESCAPE/A_TO_B immediately; one noisy wall pattern could
  advance the pose after an unmeasured failed FWD; a single flipped side classification could seal every route as
  `UNREACHABLE`/`NO_EXIT`; and the stress model counted the firmware obstacle gate's safe refusal as a collision.
- **Root cause:** the retry budget was two, failed-FWD relocalisation accepted one observation, flood-fill had no
  bounded weak-evidence clearing recovery, and the benchmark sent wall refusals through the generic failure branch.
- **Fix:** non-exit navigation gets four bounded primitive attempts (exit crossing/clear-out stays at two); an
  unmeasured failed-FWD cell change requires two matching stationary observations; a fresh front WALL gates motion;
  one bounded recovery demotes only single-look WALL evidence and re-runs flood-fill; repeated obstacle stops are
  bounded at eight. The benchmark now sends a wall encounter as `OBSTACLE_BLOCKED`, with no travel, and reports it as
  an `obstacle_stop` rather than a collision. Link loss, E-STOP, watchdog, battery cut-off, and the firmware obstacle
  gate remain final/unchanged.
- **Evidence:** the same 300-maze full-noise benchmark improved from A_TO_B 252/300 (84.0%), ESCAPE 247/300 (82.3%),
  DEMO 249/300 (83.0%) to A_TO_B 298/300 (99.3%), ESCAPE 292/300 (97.3%), DEMO 298/300 (99.3%), with 0 collisions
  and 0 map errors. The earlier DEMO exception was traced to the SCAN leg advancing its belief outside the grid and
  was fixed by the SCAN owner. The final full brain suite passed 1170 tests; scenarios passed 30 tests.
- **Real-car check:** arm explicitly; start A_TO_B across at least six cells; inject two non-link-loss primitive
  timeouts and confirm STOP/re-sense/retry then ARRIVED; repeat for ESCAPE and confirm the robot remains inside the
  safety gate until the exit is confirmed. Then run Scan -> Go to cell -> Escape and verify no `FAULT`/`LOST`, while
  an E-STOP and a bridge disconnect still stop immediately and require the existing recovery procedure.
- **Sources:** bounded recovery and re-planning ([Nav2 behavior-tree walkthrough](https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/detailed_behavior_tree_walkthrough/detailed_behavior_tree_walkthrough/));
  micromouse flood-fill/replanning ([IEEE UCI](https://ieee.ics.uci.edu/micromouse/floodfill.html),
  [IEEE ICARSC](https://ieeexplore.ieee.org/document/9096193)); wall-following/Bug fallback principles
  ([University of Illinois Robotic Systems](https://motion.cs.illinois.edu/RoboticSystems/GeometricMotionPlanning.html));
  probabilistic motion/localisation ([Probabilistic Robotics](https://docs.ufpr.br/~danielsantos/ProbabilisticRobotics.pdf)).

### ESCAPE and go-to-cell round 2

- **Failure diagnosis:** terminal-reason instrumentation separated wrong `UNREACHABLE`/`NO_EXIT`, obstacle-stop
  exhaustion and failed-FWD pose offsets. Exit evidence used `set_wall`, permanently locking a noisy border vote;
  no-echo was incorrectly written as OPEN; soft walls were cleared only once; and a candidate directly behind the
  L/F/R field caused an infinite re-observe loop. The stress harness also withheld the pre/post front medians from
  non-SCAN commits even though `brain_node.py` supplies them to every mode, allowing repeated corridor patterns to
  advance the belief after a simulated no-motion failure. Impossible negative travel from independent range noise
  was treated as missing evidence rather than zero travel. Finally, an outside pose handed off by an incomplete Scan
  could index `MazeMap` and raise `IndexError`.
- **Fix:** exit OPEN/WALL observations now accumulate reversible evidence; no-echo remains UNKNOWN while repeated
  no-echo may nominate an exit for a fresh, front-facing check. Flood-fill may perform bounded repeated clearing and
  re-plan, while every translation retains the independent fresh-front wall gate. Candidate edges behind the robot
  cause a turn, not an unproductive HALT. Failed-motion ruler evidence is supplied in all stress modes and negative
  forward displacement clamps to zero; a physically anchored pose is not translated solely to match a repeated local
  wall pattern. Generic failures get four bounded attempts, obstacle stops eight. Outside-grid A_TO_B handoffs stop as
  LOST instead of indexing the map. Link loss, E-STOP, watchdog, explicit ARM and the firmware obstacle gate remain
  unchanged. Post-only failed-FWD evidence never translates the pose: it retains the no-motion/one-cell hypotheses
  until two fresh looks distinguish them, and records no map evidence meanwhile. Front samples are spaced by the
  HC-SR04's 60 ms minimum measurement cycle rather than exactly one full sonar cycle, preventing periodic interference
  from phase-locking all samples onto the same spike.
- **Reference comparison:** MMS/typical micromouse solvers re-flood after each discovered wall, but assume binary,
  reliable wall sensors. EchoMaze instead retains UNKNOWN and reversible evidence because its side classifier may flip
  and no-echo is not free space. This follows occupancy-grid log-odds accumulation rather than replacing a posterior.
  Nav2's clear/re-plan/retry tree informed the bounded recovery budget; unlike a general Nav2 robot, EchoMaze cannot
  safely back up because it has no wheel encoders.
- **Evidence:** the original all-noise 300 baseline was A_TO_B 252/300 (84.0%), ESCAPE 247/300 (82.3%) and DEMO
  249/300 (83.0%). The final seed 0 run is A_TO_B 299/300, ESCAPE 300/300 and DEMO 300/300; the 1000-maze seed 0 run is
  A_TO_B 999/1000, ESCAPE 997/1000 and DEMO 998/1000. The requested independent indices 1000-1299 are A_TO_B 300/300,
  ESCAPE 299/300 and DEMO 299/300. Every run has zero collisions and every reported non-SCAN failure has zero map
  errors, including the formerly contradictory ESCAPE seeds 292 and 1273. Remaining non-SCAN failures are deliberate
  safe `LOST` outcomes when post-failure evidence matches more than one cell; choosing either cell would invent motion
  without an encoder or other independent displacement measurement. Focused Navigator tests pass 509/509, scenarios
  pass 30/30, and front-check tests pass 51/51; regressions cover both no motion and a real one-cell advance with
  post-only evidence, with no map write until fresh looks resolve the hypothesis. The final full brain run completed
  with 1184 passed and one unrelated SCAN completion-shadow identity failure; its immediate isolated rerun passed.
  Isolated side-flip, failed-move, and Gaussian+dropout 300-maze runs each passed 300/300 in all four modes.
- **Real-car check:** explicitly ARM and run A_TO_B across at least six cells, then ESCAPE. Inject two no-motion
  timeouts with valid front echoes and confirm stationary re-sense/retry; repeat with the front channel blind and
  confirm the pose is not silently advanced. At a border, present one rear-side no-echo then verify the car turns to
  inspect that edge. Run Scan -> Go to cell -> Escape after both complete and partial scans. Verify E-STOP and bridge
  disconnect remain immediate/final, and compare every written map edge with ground truth.
- **Sources:** occupancy/log-odds mapping ([University of Washington](https://courses.cs.washington.edu/courses/cse571/12wi/slides/07-occupancy-mapping.pdf),
  [Probabilistic Robotics](https://docs.ufpr.br/~danielsantos/ProbabilisticRobotics.pdf)); bounded recovery
  ([Nav2 detailed behavior-tree walkthrough](https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/detailed_behavior_tree_walkthrough/detailed_behavior_tree_walkthrough/));
  flood-fill and re-planning ([IEEE UCI](https://ieee.ics.uci.edu/micromouse/floodfill.html),
  [Mackorone MMS](https://github.com/mackorone/mms), [UKMARS mazerunner-core](https://github.com/ukmars/mazerunner-core)).

## Web/mobile interaction restriction audit (2026-12-09)

This table is the demo operator contract. “Keep” means the restriction protects a named safety invariant or prevents an impossible duplicate request; every kept restriction has a visible reason and a direct resolution. “Automatic” means the app performs the prerequisite from the same operator tap. Web and mobile use the same decisions.

| Control or endpoint | Blocking condition / response | Why it exists | Decision and owner-facing resolution |
|---|---|---|---|
| ARM (`POST /api/arm`) | Bridge absent/unavailable `503`, timeout `504`, firmware refusal `409` | ARM must be an explicit operator action; firmware state is authoritative | **Keep.** ARM is never automatic. Show the gateway’s exact reason; the explicit ARM tap retries after the operator fixes it. |
| DISARM (`POST /api/disarm`) | Bridge absent/unavailable `503`, timeout `504` | A failed delivery must not be represented as success | **Keep**, but local motion is stopped immediately. A FAULT_LINK banner says “Press DISARM”; after success both apps show “keep still for 2 seconds.” |
| E-STOP (`POST /api/estop`) | Delivery failure `503/504`; firmware can answer BAD_STATE by design | E-STOP must remain latched until DISARM → ARM | **Keep.** E-STOP is always exposed; Recover/explicit DISARM then explicit ARM is the only reset path. |
| Place robot (`POST /api/brain/realign`) | Invalid row/col/heading `400`; armed `409`; brain unavailable `503/504` | Realignment while moving is unsafe and invalid coordinates cannot form a pose | **Automatic for armed state:** the same Place tap sends DISARM first, then realigns. The form remains visible while armed. Bounds stay inline; no confirmation dialog. ARM remains a separate explicit tap. |
| Scan | Robot not armed `409`; same scan already running; request in flight | Autonomous motion requires explicit ARM; duplicate starts are meaningless | **Keep only ARM and duplicate protection.** Scan is one tap after ARM. During the request all mode buttons show a named busy state rather than accepting duplicates. |
| Escape | Robot not armed `409`; Escape already active; request in flight | Autonomous motion requires explicit ARM; duplicates can race | **Keep only ARM and duplicate protection.** Escape stays enabled during Scan and automatically preempts it. |
| Go to cell | No selected cell; out-of-bounds goal `400`; robot not armed `409`; request in flight | A destination and explicit ARM are necessary | **Remove the dead disabled state.** With no target, tapping Go says to tap a map cell inline. During Scan, one tap parks Scan then starts A→B. Unknown edges are explored; a complete scan is not required. |
| Manual mode | Request in flight; gateway/brain unavailable | Switching ownership while another switch is pending could double-send | **Keep only the short in-flight lock.** Manual stays enabled during Scan and one tap parks Scan first. |
| D-pad / tilt drive (`POST /ws/teleop`) | No/expired lease `409`; first drive during Scan returns “Scan stop in progress” `409`; SCAN_STOPPING `409`; firmware obstacle gate | Lease ownership prevents competing clients; scan must park; obstacle gate is a safety invariant | **Automatic/friendly.** The first drive asks Scan to park and shows a short retry hint, not an error. Release and drive again. Only SCAN_STOPPING remains temporarily blocked. Obstacle/no-echo forward refusal stays; turn/reverse remain available. |
| Teleop acquire/release | Another live client owns the lease `409` | Two phones/browsers must not command wheels concurrently | **Keep.** Reuse one stable client ID and explain that another controller owns the car; release/expiry resolves it. |
| Stop Scan | No active scan (`400` from brain); stop already pending | There is nothing to stop or the car is already parking | **Keep contextually.** Button is enabled only while scanning; status shows STOPPING until parked. Other mode buttons remain available and perform this stop automatically. |
| Mode switch while Scan runs | Gateway waits up to 8 s; timeout `409` after safe stop request | The active primitive must finish/park before handing control to a new mode | **Automatic.** Show “Stopping scan, then starting …”, lock duplicate taps, then show “Scan parked. … started.” Timeout retains the safe parked/stopping state and reports a retry action. |
| New Scan after SCAN_INCOMPLETE | Previously looked like resume | A disputed partial map should not contaminate a new attempt | **No block.** Banner states that Scan starts a fresh map; Go/Escape remain available without a complete scan. |
| Recover modal position entry | Continue disabled until valid row, column and heading are entered | The brain cannot recover from an unspecified/out-of-bounds pose | **Keep with inline bounds.** Map-based Place is the faster main-screen alternative; no extra confirmation after a valid explicit position. |
| Assistant ARM / planned motion | Confirmation card/token required | Natural-language ambiguity must not arm or move the robot silently | **Keep.** One explicit Confirm tap executes; Cancel remains visible. Direct cockpit buttons need no assistant confirmation. |
| Offline web mode buttons / D-pad | No fresh gateway telemetry | The cockpit cannot know robot state or deliver a command | **Keep with visible reason.** Live sonar/IMU/map remain visible as stale/unknown rather than fabricated values; reconnecting the gateway resolves it. |
| Sonar `0` / missing echo | Forward safety gate refuses; UI formerly rendered `0 mm` | No echo is UNKNOWN, never OPEN | **Keep safety behavior.** Both apps display “-- (no echo)” and never convert it to free space. |
| Same mode already completed (ARRIVED/ESCAPED) | Completed button can be inactive until another target/mode is chosen | Prevents an accidental immediate repeat of a terminal maneuver | **Keep only for the exact completed action.** All other modes and target selection remain available. |
| Mobile tilt availability | Device has no motion sensor | Tilt cannot produce input without hardware | **Keep with reason.** D-pad stays available as the direct fallback. |

### Interaction references and design choice

- Nav2 treats navigation as a long-running action with feedback and supports bounded navigator preemption: the new goal asks the active navigator to stop, waits for it to finish, then hands over; a timeout rejects the new goal rather than running both. EchoMaze mirrors that behavior at the gateway, but uses an 8 s bound because a maze primitive may need to park. Sources: [Nav2 ROS 2 action overview](https://docs.nav2.org/rolling/getting_started/navigation_concepts/ros2/), [Nav2 navigator preemption parameters](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_bt_navigator/), and the [Nav2 RViz panel implementation](https://github.com/ros-navigation/navigation2/blob/main/nav2_rviz_plugins/src/nav2_panel.cpp), which exposes live action feedback/status.
- Foxglove’s robotics UI separates current discrete states from raw data and makes state transitions visibly inspectable. EchoMaze similarly keeps a named `SCANNING → SCAN_STOPPING → target mode` state instead of replacing it with a generic spinner. Sources: [Foxglove State Transitions panel](https://docs.foxglove.dev/docs/visualization/panels/state-transitions) and [Foxglove panels](https://docs.foxglove.dev/docs/visualization/panels).
- For a slow request, feedback must appear before duplicate-click suppression. EchoMaze therefore shows the requested target mode immediately and disables only the competing mode submissions until the response returns. Source: [GOV.UK button guidance on slow connections and duplicate submissions](https://design-system.service.gov.uk/components/button/).

The important difference from a general Nav2/RViz operator panel is deliberate: EchoMaze keeps Manual, Escape and A→B visible during Scan because its gateway owns the safe preemption sequence. It does not expose arbitrary recoveries such as backing up or clearing a costmap; its only automatic prerequisite is parking or DISARM, and explicit ARM/E-STOP invariants remain operator-controlled.
