# Motion model: absolute heading, wall correction, range odometry

All constants live in `include/robot_config.h` and are calibrated on the real
robot, not here. Source: `lib/core/primitive_controller.cpp`, `wall_classifier.cpp`.

## Absolute heading (no accumulated turn error)
* A successful `ARM` from `DISARMED` captures the current IMU yaw as the heading
  reference (`ref`). That pose is **heading 0**: zero means “the direction the
  robot is facing at ARM,” not geographic north or a compass bearing. Cardinals
  are `ref + k * 90 deg` (wrapped to -180..+180 deg).
* Positive heading is a left/counter-clockwise turn. From heading 0, `TURN_L90`
  targets +90 deg (one cardinal left), `TURN_R90` targets -90 deg (one cardinal
  right), and `TURN_180` targets 180 deg (two cardinals either way). From a
  snapped cardinal index `k`, L90 targets `k+1`, R90 targets `k-1`, and 180
  targets `k+2`. If an app numbers compass cardinals clockwise as N=0, E=1,
  S=2, W=3, L90 decrements and R90 increments that app index. `start_heading`
  must name the physical direction faced at ARM; firmware does not find north.
* A turn snaps the *current* heading to the nearest cardinal `k`, then targets
  cardinal `k + {+1,-1,+2}`. A previous turn that ended 3 deg short is corrected
  by the next one instead of being carried on (the old relative +-90 accumulated).
* Re-ARM after a recoverable fault (for example link or battery fault) retains
  the existing reference/frame; it does not redefine heading 0. A successful
  DISARM -> ARM captures a new reference and defines a new heading 0. During
  fault recovery, the app's pose estimate must retain the original `start_heading`.
* `FWD_CELL` holds the nearest cardinal (not the heading it happened to start at).
* The turn completion band stays +-3 deg.

## Side-wall yaw correction (`WALL_YAW_*`)
With both side sonars valid and < `SIDE_CENTER_MAX_MM`, the walls are cardinal
references. Per 100 ms window the median-of-3 of `right - left` is stored; over 8
windows a least-squares slope gives `d(right-left)/ds = 2 tan(psi)`, i.e. the true
yaw error `psi`. The gyro error is `e_gyro`, so the gyro has drifted by
`b = e_gyro - psi`; the cardinal reference is shifted by `WALL_YAW_GAIN * b`.
Guards: ignored when either wall is missing/invalid or while creeping, ignored when
`|b| > WALL_YAW_MAX_BIAS_CDEG`, and the total shift per primitive is capped at
`WALL_YAW_MAX_TOTAL_CDEG`. Centring (`SIDE_CENTER_KP_PWM_PER_MM`) is unchanged.

## FWD_CELL v6: cruise on the time model, then closed-loop align on the front wall

FWD_CELL has two phases and no range gating, creep zone or distance anchor (those layers are gone).

**Phase 1 - CRUISE (time model, safety only).** `CRUISE_PWM` with gyro heading hold and side-wall centring for
`cells * cellMs` (battery-compensated). Only safety rules can end it early, none of them centres the robot:
1. *Hard floor*: a valid front median below `FWD_FLOOR_CRUISE_MM` (= coast 33 + 372 mm/s x (2 x 120 ms front period + 50 ms hold)
   + 20 margin = 161 mm; one lost sample is budgeted) stops the cruise. If the implied wall position (`front + best travel
   estimate`) matches the expected end wall (`FRONT_STOP + cells*pitch`) within `FWD_OBSTACLE_TOL_MM (100) + travel uncertainty`
   it continues into the align phase (the wall is simply close); otherwise it ends `FAILED(OBSTACLE_BLOCKED)` (cause 6).
   A wall seen early therefore ends the cruise ~110 mm before its nominal end; the align phase covers the rest at creep speed.
2. *End wall cannot read this short*: `front - FWD_FILTER_LAG_MM + travelLow < expected - tol` (readings <= 350 mm only: a side
   wall grazed by the forward cone echoes at ~676 mm), held `FWD_OBSTACLE_CONFIRM_MS` (130 ms, two sonar periods) so one noisy
   sample cannot end the move: `FAILED(OBSTACLE_BLOCKED)` (cause 4), motors cut at once.
3. *Front blindness* (a wall/obstacle was in view, then no valid reading for > 150 ms of cruise travel (56 mm; twice that when the
   last reading was beyond 400 mm; none beyond 1500 mm)): stop, wait for a fresh reading (the median history is flushed so old
   far values cannot mask a new near obstacle), judge it with the rules above, resume from rest, or `FAILED` after 1000 ms
   blind (cause 7). A front that never saw anything (open space) is not blind.
4. The start-of-move check (reading <= 250 mm, or a wall nearer than the destination cell's end wall by more than half a cell) still
   refuses the primitive at once.
`travelLow/High` integrate cruise speed from `FWD_STARTUP_LAG_MS` (150 ms) / `FWD_STARTUP_MIN_LAG_MS` (80 ms) after each start from
rest, so the 150 ms motionless start-up and blind pauses do not count as travelled.

**Phase 2 - ALIGN (creep speed, closed loop).** At the end of the cruise (time or floor) the motors stop for
`FWD_ALIGN_SETTLE_MS` (250 ms), then the controller measures at rest: it discards the first `FWD_ALIGN_DISCARD_SAMPLES` (2) fresh samples
(the HAL median-of-3 still holds pre-stop values; distinct samples are counted by the sample generation, never by value), keeps
`FWD_ALIGN_SAMPLES` (8) and takes their trimmed mean. Then
- no valid echo at all for 700 ms, or the samples are beyond `FWD_ALIGN_CAPTURE_MM` (250 mm; a next-cell wall reads >= ~340): no wall of
  the destination cell, DONE (open cell, time-model position). If a wall was close just before and no echo comes back, the robot is
  inside the sonar minimum range (20 mm): back off 40 mm and measure again;
- otherwise `e = measurement - FWD_ALIGN_TARGET_MM` (50 mm minus the 5 mm sim sonar bias). |e| <= 4 mm: DONE. Else a straight creep move of
  `e` mm (forward toward the wall or reverse, never more than 80 mm back; there is no rear sensor) at `FWD_CREEP_PWM`, heading held,
  duration = `LAG + (|e| - coast) / creep speed` (sim: moved distance = speed x on-time), then a second settle + measurement. The
  second estimate is the sample-weighted average of both measurements (the first one corrected for the move), so measurement noise
  averages down; a residual > 5 mm gets one last correction, then DONE without a third measurement.
DONE is only emitted with the robot at rest, after the last move. Typical x1 total: 3.5-4.5 s under sigma 20 mm / 25% dropout (cruise
~0.9 s + two measurements ~1.2 s each + moves), 1.9 s with no wall in range.

**Calibration (all sim values, to be re-measured in hardware/BRINGUP.md):** creep 115 mm/s at PWM 100 with ~0 start-up lag and ~2 mm
coast in the sim (sim motor mapping 3.2 mm/s per PWM above a dead band of 64); cruise coast 33 mm; sonar bias -5 mm; front period
120 ms worst case (ESP32 F-L-F-R schedule).

## FWD_CELL v6: safety limits (honest, physical)

Numbers are sim values (sonar_model:=firmware, 120 ms front period worst case, 372 mm/s cruise, 33 mm cruise coast); recompute them
from the hardware measurements in hardware/BRINGUP.md.
- **Braking distance.** After the last valid front sample the robot needs: sample period + one lost sample (2 x 120 ms) + median
  hold (50 ms) of travel at cruise = 106 mm, plus coast 33 mm, plus a 20 mm margin: the hard floor of **161 mm**. An obstacle that appears
  CLOSER than ~140 mm in front of the sonar (noise-free: ~100 mm) cannot be avoided; it still ends FAILED (never DONE) unless it
  reads as the end wall.
- **Blind obstacle.** Total front dropout of T ms at the moment an obstacle appears costs `T + 150 ms` of unobserved cruise: contact is unavoidable
  when the appearance gap < 0.372 m/s x (T + 0.15 s) + 33 mm + one sonar period (~45 mm). For the 400 ms blackout tests that is ~ 250 mm.
  The blindness stop only protects a move that has already seen an echo this move; with NO echo so far (open space, no wall in range) a
  blackout cannot be told from open space, so a move with no wall ahead and a blackout at the appearance is inside the unavoidable limit.
- **Obstacle near the end wall.** Anything closer than the tolerance band to the end wall (`FWD_OBSTACLE_TOL_MM` 100 mm + travel
  uncertainty, ~130-150 mm: the sum of start offset +-40 mm, speed +-10% and sonar noise that legitimate walls must tolerate) is the
  wall for all the controller can tell: after the cruise the align phase positions the robot ~45 mm in front of it and reports DONE. The
  robot does not touch it (clearance ~42 mm in the tests), but the brain's pose is off by up to that band. Obstacles farther than the band
  from the end wall (x2/x3 any, x1 D >= ~200 mm) are FAILED. With the offset-start anchor (see the next section) the acceptance band
  also covers a static object inside the anchor window at the START: the move ends FAILED (cause 8) when it covered < 61.6% of the
  pitch, or DONE in the right cell (>= 62% travel, ~42 mm clearance) inside the documented band above - never a silent short DONE.
- **Wheels vs primitives.** `CMD_WHEELS` is rejected (BAD_STATE) while a primitive runs, and any `CMD_PRIMITIVE` (accepted or rejected at
  start) clears the wheels lease first. `STOP` preempts a running primitive (PRIMITIVE_FAILED, reason DISARMED_ABORT).
- **Alignment accuracy** is limited by the sonar noise: with N = 20 samples (trimmed mean of 14) the standard error of one measurement is
  ~sigma/sqrt(N_eff) = 4.5 mm at sigma 20 mm; two averaged measurements and the final correction give ~6 mm rms; at the nominal
  HC-SR04 noise (sigma ~5 mm) the error is dominated by the 2 mm creep resolution.

## Offset-start anchor (safety-review F1/F2, 2026-11-17)

A FWD_CELL whose start front reading is within `FWD_START_OFFSET_WINDOW_MM` (150 mm) of the
expected centred position anchors the safety invariants to the MEASURERED distance, not the
assumed one, so a robot displaced by pivot-turn translation (+87..+110 mm measured in the soak)
is not false-blocked. The anchor is the average of the fresh samples that arrive before first
motion is possible (`FWD_ANCHOR_SAMPLE_WINDOW_MS` 130 ms; measured first motion 120-250 ms, so
those samples carry no travel), and it works even when the t=0 sample is dropped (25% dropout).
An average outside the window un-anchors (v6 assumed-position rules).

Two bounds keep this honest:
- While anchored, the "end wall cannot read this short" invariant only arms after
  `FWD_ANCHOR_ARM_TRAVEL_MM` (60 mm) of lower-bound travel: every measured false block of a
  legitimate offset start fired at 0-21 mm of travel (anchor-sample noise before the robot
  moves). Appearing obstacles arm the invariant with the FULL tolerance as soon as the robot
  has rolled; the hard braking floor is untouched at all travels.

### C2 hardening (safety-review pass 2 residual, 2026-11-18)

The reviewer's adversarial family (seeds k*131; 917/1310) still false-blocked cause 4 at
0-41 mm of travel by two mechanisms. Both are closed:

1. **Anchor sampling extends to provably-pre-motion.** When EVERY sample inside the normal
   130 ms window was dropped (25% dropout can eat both the t=0 and the t=120 sample), the
   window now stays open while the travel model proves the robot cannot have moved yet
   (`travelLo == 0`, i.e. until `FWD_STARTUP_LAG_MS` 150 ms), capped at
   `FWD_ANCHOR_MAX_WAIT_MS` 300 ms. A fixed-time extension past first motion was tried and
   REJECTED: late samples read short (the robot has started moving) and biased the anchor,
   producing cause-8 end-check misses at full travel.
2. **The arm-travel grace is symmetric and settles first.** The invariant now waits until the
   anchor question is SETTLED (`anchorRefined_`) AND 60 mm of lower-bound travel, for BOTH
   anchored and unanchored starts (previously an unanchored start armed the assumed-position
   rules at once - the seed-1704 class false trip at 140 ms). Obstacles inside 0-60 mm of
   travel remain covered by the start gates and the hard braking floor; the sudden-obstacle
   placements are beyond that band.

Measured after hardening: fixer family (k*7919+1) 160/160 DONE across +-(110,120);
reviewer family (k*131) zero cause-4 early blocks, 157/160 DONE, 3/160 end as
FAILED(cause 8) at 245-255 mm of a ~250 mm nominal move. Those cause-8 outcomes are the
documented, physically unavoidable band overlap between legit -120 starts
(achieved travel ~248 +- 13 mm) and obstacles at 265 mm (~223 +- 14 mm): the 225 mm
threshold must stay on the obstacle side so real obstacles never end DONE. A cause 8 at
full travel routes the brain to partial-travel re-localisation (a safe re-route), never a
silent wrong cell.
- End-of-move travel check: a move that finishes against a captured surface (align reading <=
  250 mm) must have covered `FWD_ANCHOR_MIN_TRAVEL_MM` (225 mm = 61.6% of the pitch) of ground,
  measured as start-reference minus final estimate. Below that the anchored surface was an
  obstacle inside the window, not the destination wall: the move ends FAILED(OBSTACLE_BLOCKED,
  diagnostic cause 8) so the brain re-localises. DONE therefore always implies >= 61.6% of a
  cell of travel - never a silent one-cell pose error; obstacles in the 62-100% band end DONE
  in the RIGHT cell with ~42 mm clearance (documented band, the brain's wall votes own the map
  consequence). 61.6% (not the ~70% first considered) because the smallest legitimate anchored
  move is a -120 mm offset start = 250 mm = 68.5% travel; the threshold must sit ~2.5 sigma of
  anchor+measurement noise (~10 mm) below that to never false-fail the -120 starts the anchor
  exists for.

## Post-turn re-centre (safety-review F3/F4/F5, 2026-11-17)

After a TURN completes, if the front sonar reads a wall in `(30, 570]` mm that is off a
canonical centred position `45 + k*365` by more than `RECENTER_TOL_MM` (8 mm), is not in the
ambiguous half-cell band (+-40 mm around 227 mm), and needs no more than 120 mm of correction,
the firmware re-centres by creeping to the nearest canonical position. This undoes the chassis
translation of skid-steer pivots (measured 10-110 mm in Gazebo). The first raw reading only
GATES the attempt; the move is decided on a re-measured median at rest.

Bounds (design review condition and measurements):
- **Hard cap 120 mm total** (`RECENTER_MAX_MOVE_MM`), reverse capped at 80 mm
  (`RECENTER_REVERSE_MAX_MM`, the align phase's no-rear-sensor bound); a larger reverse error
  skips the re-centre (the FWD anchor absorbs it).
- Every creep's on-time is computed from a worst-case speed model
  (`RECENTER_SPEED_MODEL_FACTOR` 1.45): the heading-hold correction is clamped to
  `RECENTER_CORR_MAX_PWM` (15) during the creep, because the `MIN_PWM` floor lifts the slow
  wheel and raised the mean PWM enough to oversoot a naive timed creep by +61% (193 mm for a
  120 mm command, measured). The model makes each physical move <= its commanded distance.
- Closed loop: creep -> settle -> re-measure -> at most one bounded correction
  (`RECENTER_MAX_STEPS` 2). The budget is CHARGED at command time and only overshoot vs the
  next at-rest median can add to it (never refunded): a frozen front reading cannot re-open
  the caps.
- The re-measured median must itself be a usable reading (30..570 mm) or the re-centre skips
  (safety-review F4).
- A turn that already burned its stall budget skips the re-centre (`RECENTER_TOTAL_BUDGET_MS`
  14 s < the brain's 15 s primitive wait), so TURN + re-centre can never outlive the brain's
  result timeout.
Typical delivery is 70-100% of the error per re-centre (the worst-case speed model under-runs
on purpose); the residual is left in place and absorbed by the FWD anchor above. All re-centre
phases re-issue `setPwm`/`stop` every 10 ms tick, so E-STOP / STOP / watchdog preemption lands
within one tick (covered by native tests).

## CELL_OBS
Median of up to 12 samples (60 ms apart, stop at 5 valid per side), invalid
readings ignored, majority vote for the wall, fewer than 3 valid readings =
UNKNOWN (walls bits 3..5). See `protocol/PROTOCOL.md`.

The emitted `heading` is the nearest cardinal index relative to the current ARM
reference: `k = nearest_cardinal(wrap(imu_yaw - ref))`, normalized to `0..3`.
Positive `k` is counter-clockwise; L90 increments, R90 decrements, and 180 adds
2 modulo 4. A successful ARM from DISARMED resets `ref`; re-ARM after a
recoverable fault preserves it. Firmware does not know the maze/world cardinal:
the brain converts with `maze_heading = (start_heading - k) mod 4` when maze
cardinal indices increase clockwise. `cell_x` and `cell_y` remain zero.
