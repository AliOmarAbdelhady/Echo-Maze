#ifndef ECHOMAZE_ROBOT_CONFIG_H
#define ECHOMAZE_ROBOT_CONFIG_H

#include <stdint.h>

namespace echomaze {
namespace config {

// Starting values for the v2.2, 35 cm cell, no-encoder robot. Tune these from
// measured chassis data; no value here is a claim of real-robot calibration.
// --- Cell geometry (hardware/MAZE.md): 350 mm interior + 15 mm wall = 365 mm pitch ---
// Wi-Fi transmit power in 0.25 dBm steps (34 = 8.5 dBm, Arduino-ESP32 WIFI_POWER_8_5dBm).
// The default ~19.5 dBm draws TX current peaks the L298N 78M05 5 V rail cannot hold on battery:
// the SoftAP came up (boot log stage 6) but was invisible until USB power was added. 8.5 dBm still
// covers a room. ESP32-WROOM-32 datasheet: supply must deliver >= 500 mA.
constexpr int8_t WIFI_TX_POWER_QDBM = 34;
// Settle time between WiFi start and setTxPower (TX power set right after softAP() is ignored on some cores).
constexpr uint16_t WIFI_TX_POWER_SETTLE_MS = 200;

// --- Gyro zero-rate re-calibration while the motors are off (core/gyro_bias_estimator.h) ---
// 100 samples = 1 s at the 100 Hz IMU loop. A still car shows ~0.1 deg/s rms noise; handling it
// by hand gives several deg/s, so a window steadier than 1 deg/s (GYRO_LSB_PER_DPS LSB) is "still".
constexpr uint16_t GYRO_ZARU_WINDOW_SAMPLES = 100;
// ZARU also runs while ARMED and idle (core/zaru_gate.h): both motor PWMs must have been zero this
// long first, so the drivetrain has stopped coasting (TURN_SETTLE_MS 150, FWD_ALIGN_SETTLE_MS 250).
constexpr uint32_t GYRO_ZARU_ARMED_SETTLE_MS = 500;
// Yaw-gyro full scale. FS_SEL=1: datasheet +-500 deg/s, 65.5 LSB/(deg/s) (InvenSense PS-MPU-6000A-00 rev 3.4 sec. 6.1;
// GYRO_CONFIG 0x1B, FS_SEL in bits 4:3, RM-MPU-6000A). FS_SEL=0 (+-250 deg/s) clipped on the real car: the skid-steer
// pivot runs at PWM 200-255 and this chip's zero-rate offset (~23.5 deg/s, 3079 LSB at FS_SEL=0) leaves only ~226 deg/s
// of headroom one way. A clipped gyro under-counts the rotation, so the car over-turns (a commanded 90 deg looked like
// 135 deg in the 2026-12-09 logs: blind/oblique echoes after every R90, exact on the way back).
constexpr uint8_t GYRO_FS_SEL = 1;
// MEASURED on this car's chip, not the datasheet 65.5: one full hand-rotation (360 deg against floor tape) read
// -756.3 deg and +758.8 deg at 65.5 LSB/(deg/s) (2026-12-09, both directions, DISARMED): x2.104, so the chip gives
// 65.5 * 2.104 = 137.8 LSB/(deg/s) at FS_SEL=1 (not a genuine-spec part: InvenSense allows +-3 %). The operator saw a
// commanded 90 deg turn end at ~45 deg, the same factor. With it the boot offset is 11.2 deg/s (within the +-20 deg/s
// ZRO spec; at 65.5 it looked like 23.5). Re-measure with tools/calibrate_gyro_scale.py after replacing the IMU.
constexpr float GYRO_LSB_PER_DPS = 137.8f;
constexpr float GYRO_ZARU_MAX_STD_LSB = GYRO_LSB_PER_DPS;   // 1 deg/s
// |raw| at or above this is treated as clipped (int16 full scale 32767) and logged.
constexpr int16_t GYRO_CLIP_RAW = 32000;
// Yaw is integrated over the MEASURED time between gyro reads (core/gyro_integrator.h): a delayed or skipped 10 ms
// control cycle no longer loses rotation. Gaps longer than this are clamped (a stalled loop, not motion).
constexpr float GYRO_MAX_DT_S = 0.05f;
// Scale correction (core/gyro_scale.h): tolerance -3..+3 % per unit (sec. 6.1). GYRO_SCALE_CORRECTION = true /
// measured rotation from tools/calibrate_gyro_scale.py (hand-rotate N full turns). 1.0 = uncalibrated.
constexpr float GYRO_SCALE_CORRECTION = 1.0f;
static_assert(GYRO_SCALE_CORRECTION >= 0.90f && GYRO_SCALE_CORRECTION <= 1.10f,
              "GYRO_SCALE_CORRECTION outside +-10 %: re-measure (datasheet tolerance is +-3 %, a tilted mount adds a little)");
// MPU-6050 gyro start-up time is 30 ms (datasheet); skip the first samples after wake-up.
constexpr uint16_t GYRO_BOOT_SETTLE_MS = 100;

constexpr int16_t CELL_INNER_MM = 350;
constexpr int16_t CELL_LENGTH_MM = 365;   // centre-to-centre pitch = one FWD_CELL
constexpr int16_t CHASSIS_LENGTH_MM = 250;

// --- HC-SR04 range Kalman filter (core/range_kalman.h) ---
// One-line demo rollback. The front channel bypasses this stage while FWD_CELL is
// moving or aligning, so stopping retains the existing median-only latency.
constexpr bool SONAR_KALMAN_ENABLE = true;
// R is variance in mm^2. A 2026-12-09 stationary-car capture of the existing
// median output measured 0.42 front / 29.73 left / 11.20 right mm^2; these
// conservative floors (3 mm front, 6 mm sides) cover quantisation, the oblique
// left wall, and the fact that single echoes are noisier than the median output.
// Tape calibration 2026-12-09 (logs/calib/sonar_*.csv, Kalman off, 4 distances x 30): within-distance
// variance front 6.3 / left 0.8 / right 0.1 mm^2 on a bench board, so these floors still bound the
// in-maze worst case (left 31 mm^2 above). R must be re-measured on the installed car; published R/Q values are setup- and
// unit-specific (Al Tahtawi: https://journal.ugm.ac.id/ijitee/article/view/36646 ;
// Setiawan et al.: https://doi.org/10.12928/biste.v5i2.8089).
constexpr float SONAR_KALMAN_FRONT_R_MM2 = 9.0f;
constexpr float SONAR_KALMAN_SIDE_R_MM2 = 36.0f;
constexpr float SONAR_KALMAN_STATIC_Q_MM2 = 1.0f;
constexpr float SONAR_KALMAN_GATE_NIS = 16.0f;          // 4-sigma scalar gate
constexpr float SONAR_KALMAN_STEP_AGREE_MM = 25.0f;
constexpr uint8_t SONAR_KALMAN_STEP_CONFIRMATIONS = 2;
constexpr int16_t CHASSIS_WIDTH_MM = 150;   // lateral extent (R1 lateral PD target derives from it)
constexpr int16_t SONAR_FRONT_INSET_MM = 0; // front sonar face behind the bumper (calibrate)

// Per-unit correction applied to every valid raw echo before median/Kalman
// filtering: true_mm = scale * raw_mm + offset_mm. Measured on the installed car
// 2026-12-09 with tools/calibrate_sonars.py (logs/calib/sonar_*.csv; fit RMSE front
// 2.9 / left 4.3 / right 5.0 mm). Coefficients are per unit: recalibrate after
// re-mounting or replacing a sensor. Method references:
// https://www.itl.nist.gov/div898/handbook/mpc/section3/mpc366.htm
// https://jurnal.utu.ac.id/jmekanova/article/viewFile/9333/pdf
constexpr float SONAR_FRONT_SCALE = 1.07563385f;
constexpr float SONAR_FRONT_OFFSET_MM = -7.5667f;
constexpr float SONAR_LEFT_SCALE = 0.90900969f;
constexpr float SONAR_LEFT_OFFSET_MM = 13.3817f;
constexpr float SONAR_RIGHT_SCALE = 1.04777678f;
constexpr float SONAR_RIGHT_OFFSET_MM = -6.0873f;

// --- Forward speed: THE number to calibrate on the real robot ---
// Measured straight-line speed at CRUISE_PWM and REF_BATTERY_MV (sim: 0.376 mm/ms).
// CELL_MS is derived from it: new CRUISE_SPEED_MM_S = old * measured_mm / CELL_LENGTH_MM.
constexpr int16_t CRUISE_PWM = 180;
#ifdef ECHOMAZE_REAL_CAR
// Real car, measured 2026-12-09 on a fresh pack by the front sonar (flat wall ahead), two FWD_CELL per run:
//   372 (cruise 971 ms): 150, 163 mm -> mean 156;  160 (cruise 2281 ms): 391, 437 mm -> mean 414.
// d = v * (T - t0) through both: v = 258 / 1.310 = 197 mm/s, t0 = 0.18 s spin-up. One 365 mm cell needs
// T = 365 / 197 + 0.18 = 2.03 s, i.e. CRUISE_SPEED_MM_S = 365000 / 2030 = 180 (a timed value, not the true top speed).
constexpr int32_t CRUISE_SPEED_MM_S = 180;
#else
constexpr int32_t CRUISE_SPEED_MM_S = 372;   // simulation plant (0.376 mm/ms)
#endif
constexpr uint16_t REF_BATTERY_MV = 7400; // pack voltage when CRUISE_SPEED_MM_S was measured
constexpr uint32_t CELL_MS =
    (static_cast<uint32_t>(CELL_LENGTH_MM) * 1000u + CRUISE_SPEED_MM_S / 2) / CRUISE_SPEED_MM_S; // 971
constexpr uint32_t CELL_TIMEOUT_MARGIN_MS = 1000;
// Battery compensation: speed ~ pack voltage, so cell time scales REF/actual,
// clamped so a bad ADC reading cannot stretch a move wildly.
constexpr uint16_t CELL_MS_COMP_MIN_PERMILLE = 850;
constexpr uint16_t CELL_MS_COMP_MAX_PERMILLE = 1250;

// --- Robust CELL_OBS (median of several sonar cycles at settle) ---
// Normal F/L/R scheduling produces one independent sample per channel every 180 ms.
// Sampling cached values faster would falsely count duplicates as independent evidence.
constexpr uint32_t OBS_SAMPLE_MS = 180;
constexpr uint8_t OBS_MIN_VALID = 5;       // stop sampling once every side has this many valid readings
constexpr uint8_t OBS_MAX_SAMPLES = 12;    // hard cap on samples per observation
constexpr uint8_t OBS_UNKNOWN_BELOW = 3;   // fewer valid readings than this = side UNKNOWN

// --- Absolute heading / wall yaw correction (see MOTION.md) ---
constexpr int16_t CARDINAL_CDEG = 9000;
constexpr uint32_t FWD_FILTER_HOLD_MS = 50;    // a held sonar value is re-sampled this often
constexpr uint32_t FWD_FILTER_STALE_MS = 300;  // no valid front reading this long = no range data
// Maximum duration without fresh valid front sonar in manual drive before forward inhibit kicks in.
// Sits above 3 sequential sonar cycles (180ms) and FWD_FILTER_STALE_MS (300ms) to tolerate dropouts.
constexpr uint32_t MANUAL_SONAR_STALE_MS = 500;

// --- Manual forward obstacle gate (wedge fix, 2026-11-18) ---
// Measured 2026-11-18 (browser S-ESTOP debug): with ArrowUp held the robot wedged
// nose-first into a wall - front 181 -> 131 mm (gate stopped the motors) -> sonar
// INVALID 0xFFFF (range below the 20 mm minimum / origin past the wall face). The old
// gate only judged VALID readings: invalid meant "not blocked", the next held
// CMD_WHEELS re-applied full PWM blind, and the robot drove into the wall.
//
// (a) Close-then-invalid hold: the HC-SR04 cannot report an echo nearer than its
// minimum range (datasheet 2 cm; the transducer ring-down masks early echoes -
// electronics.stackexchange.com/questions/551887, forum.arduino.cc/t/585818; the sim
// sonar emulator mirrors this at min_range 20 mm). So an INVALID sample that follows
// a CLOSE valid one means "obstacle nearer than the sensor can see", never "clear".
// Forward stays blocked until a valid reading at/above MANUAL_INVALID_HOLD_MM returns.
constexpr int16_t MANUAL_INVALID_HOLD_MM = 250;
//
// (b) Speed-scaled stop threshold. Two latency terms, both measured live 2026-11-18
// (strace firmware probe, full-PWM hold toward a wall, logs/fw_probe.strace):
//   1. SAMPLE AGE: the cached front sample can be a whole sonar cycle old. Measured
//      new-sample cadence 90-160 ms with front priority, 180 ms non-priority
//      (FRONT_SENSE_PERIOD_MS) + 20 ms pipeline -> 200 ms worst case.
//   2. ACTUATION HALT: the PWM cut does not stop the chassis at once. Measured: gate
//      fired on a 172 mm sample, PWM 0 twelve ms later, yet the robot travelled a
//      further ~75-130 mm while the sim actuation chain (adapter TT motor model ->
//      /cmd_vel -> Gazebo DiffDrive) decelerated, settling ~250 ms after the cut.
//      The 2026-11-15 plant table's 12.6 mm was the ELECTRICAL cut coast only.
// Threshold = clearance + speed*(age + halt)/1000, floored at SAFE_ARM_MIN_FRONT_MM
// (150) so slow manual driving keeps its current behaviour. Full-PWM ground speed
// 0.602 m/s (2026-11-15 plant table); PWM below the 66 breakaway floor does not move:
//   PWM 255 -> 50 + 602*(200+250)/1000 = 321 mm;  PWM <= ~275 -> 150 mm.
// Worst-case stop distance at full PWM: 321 - 108 (age) - 150 (halt) = 63 mm >= 50.
// RE-MEASURE both terms on the real car in BRINGUP (H-bridge/motor braking halt time,
// real sonar cycle, full-PWM speed); the real halt may differ from the sim chain.
constexpr uint16_t MANUAL_SONAR_WORST_AGE_MS = 200;
constexpr uint16_t MANUAL_ACTUATION_HALT_MS = 250;
constexpr uint16_t MANUAL_MIN_CLEARANCE_MM = 50;
constexpr uint16_t MANUAL_FULL_SPEED_MM_S = 602;
constexpr uint16_t MANUAL_PWM_BREAKAWAY = 66;
constexpr uint32_t FWD_GATE_WINDOW_MS = 100;   // decrease rule compares median-of-3 once per window
constexpr bool WALL_YAW_ENABLE = true;         // both side walls present: fold wall parallelism into the heading
constexpr uint8_t WALL_YAW_WINDOWS = 8;        // regression over this many 100 ms windows
constexpr float WALL_YAW_GAIN = 0.25f;
constexpr int16_t WALL_YAW_MAX_BIAS_CDEG = 800; // ignore wall/gyro disagreement larger than this
constexpr int16_t WALL_YAW_MAX_TOTAL_CDEG = 500; // total reference shift allowed per primitive

// Motor direction per SIDE (one L298N channel drives both motors of a side in parallel).
// Set true if that whole side spins backwards on a forward command: same as swapping OUT1/OUT2
// (left) or OUT3/OUT4 (right). A single motor fighting its partner on the SAME side cannot be fixed
// here - both share one channel - swap that motor's two leads instead.
constexpr bool MOTOR_LEFT_INVERTED = false;
constexpr bool MOTOR_RIGHT_INVERTED = false;
constexpr int16_t MIN_PWM = 100; // above the simulated TT motor deadband (64)

// --- Front-wall range gating for FWD_CELL ---
// Centred in a cell the bumper is (inner - chassis)/2 = 50 mm from the wall ahead,
// so a move that ends in a cell with a front wall ends when the sonar reads this.
constexpr int16_t FRONT_STOP_MM = (CELL_INNER_MM - CHASSIS_LENGTH_MM) / 2 + SONAR_FRONT_INSET_MM;
// Hard near-field obstacle stop; longer-range early echoes need closing evidence
// before they are treated as a real front wall (the forward cone may graze a side wall).
constexpr int16_t FRONT_IMMEDIATE_OBSTACLE_MM = 250;
// Sudden-obstacle invariants for FWD_CELL (see MOTION.md "Sudden obstacle invariants").
// A wall that is in view keeps (front reading + distance travelled) constant. A reading that
// breaks that sum by more than FWD_OBSTACLE_TOL_MM + travel/FWD_OBSTACLE_SPEED_ERR_DIV is an
// obstacle, not the wall. Tolerance = 4 sigma of the difference of two median-of-3 readings
// (20 mm raw sigma in the sim noise model) plus a 12.5% error of the speed model (battery
// compensation clamps at +-25%).
constexpr int16_t FWD_OBSTACLE_TOL_MM = 100;
constexpr int16_t FWD_OBSTACLE_SPEED_ERR_DIV = 8;
// Pre-gate invariants only judge readings this close: a side wall grazed by the forward cone in
// a 350 mm corridor echoes at ~175/sin(15 deg) = 676 mm, well above this.
constexpr int16_t FWD_SUDDEN_OBSTACLE_MAX_MM = 350;
// The robot is still at rest this long after the command (slew + motor/drivetrain start-up,
// measured 120-250 ms to first motion in Gazebo): LOWER bound of distance travelled. Re-measure.
constexpr uint32_t FWD_STARTUP_LAG_MS = 150;
// Shortest start-up lag seen in Gazebo (first motion 120-250 ms): UPPER bound of distance travelled
// counts cruise speed from this instant on (the speed-error divisor below covers the rest). The
// start REFERENCE itself is averaged from the fresh samples inside FWD_ANCHOR_SAMPLE_WINDOW_MS
// (all pre-first-motion); see the offset-start anchor block below.
constexpr uint32_t FWD_STARTUP_MIN_LAG_MS = 80;
// FRONT BLINDNESS (no valid raw front reading while FWD runs and a wall/obstacle WAS in view): the robot
// is STOPPED once the unobserved travel exceeds FWD_BLIND_STOP_MS at cruise speed (= 150 ms * 372 mm/s =
// 56 mm, so ~490 ms in creep) when the last reading was nearer than FWD_BLIND_NEAR_MM, twice that when it
// was nearer than FWD_BLIND_FAR_MM. It then WAITS (motors off, the time model frozen) for a valid reading;
// the normal obstacle rules judge that reading before the move resumes. If the front stays blind for
// FWD_BLIND_FAIL_MS the move ends FAILED(OBSTACLE_BLOCKED). Failing at once was measured: with the sim
// noise profile (sigma 20 mm, 25% dropout) 25% of legitimate x1 moves would fail, and a false
// OBSTACLE_BLOCKED makes the brain record a phantom wall. A front that never saw anything (open space,
// no echo within 4 m) is NOT blind: those moves run on the time model. Sim cadence is 120 ms: one lost
// sample passes, two in a row (240 ms) pause a near move.
constexpr uint32_t FWD_BLIND_STOP_MS = 150;
constexpr uint32_t FWD_BLIND_FAIL_MS = 1000;
constexpr int16_t FWD_BLIND_FAR_MM = 1500;
// Close-then-blind history for the blind FWD finish (cause-9 hardening, design review
// 2026-11-19; requirement A the same day). HC-SR04 invalid means either TOO CLOSE (< 20 mm
// dead zone / origin past the wall face) or NOTHING IN RANGE; the sides cannot separate the
// two (a junction jam has both sides open like outside; a real doorway crossing has jamb
// echoes on the sides like a jam). HISTORY can: the last VALID front reading close + now
// blind = the nose is inside the blind zone against something -> FAILED(OBSTACLE_BLOCKED,
// cause 9) whatever the sides read. Aged-out or absent close history + whole-move-blind is
// no longer DONE either (requirement A, run2: six blind DONEs advanced the belief 3->6 on
// a robot that never moved): it ends FAILED(TRAVEL_UNVERIFIED) and the brain never
// advances the cell; only the exit clear-out legs outside the maze legitimately see it,
// and the brain's bounded side-echo confirm rule judges those. The ARM seeds this history
// CLOSE/fresh when the front is invalid at ARM (state_machine.cpp arm()), which also
// refuses a blind FWD start and holds manual forward (reason 3) until a valid reading -
// the E-STOP -> Recover-while-jammed path stays closed. The arm must age out faster than
// a genuine turn+cruise crossing finishes (~4.2 s from the pre-turn align: a 90 deg turn
// ~2.2-3 s, cruise 971 ms, align no-echo 700 ms) but slower than a back-to-back jammed
// move finishes (~2 s); a jam after a turn whose corner gives no echo at the turn gate is
// contained by the brain's confirm stage instead (documented limit).
constexpr int16_t FWD_CLOSE_BLIND_MM = 250;         // == MANUAL_INVALID_HOLD_MM
constexpr uint32_t FWD_CLOSE_BLIND_AGE_MS = 3000;
// Front-sonar cadence while a FWD primitive runs: front is fired every other slot (F L F R).
// The HC-SR04 datasheet requires a measurement cycle >60 ms to avoid acoustic overlap; this is
// enforced between every array trigger, so the front-to-front interval is 2 x 60 = 120 ms.
// https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf
// UNMEASURED on the real car - verify in hardware/BRINGUP.md. Without priority (F L R) it is 180 ms.
constexpr uint32_t FRONT_SENSE_PERIOD_MS = 120;
// HARD SAFETY FLOOR (independent of obstacle classification): a valid front median below
//   coast + speed * (front period + filter hold + control tick) + margin
// ends the move at once. Cruise coast 33 mm is the measured worst case (16-33 mm, Gazebo);
// the creep coast is scaled by speed (33*115/372 = 10 mm, NOT measured).
constexpr int16_t FWD_BRAKE_COAST_CRUISE_MM = 33;
constexpr int16_t FWD_BRAKE_COAST_MIN_MM = 16;   // smallest measured coast after a cut
constexpr int16_t FWD_BRAKE_COAST_CREEP_MM = 10;
constexpr int16_t FWD_FLOOR_MARGIN_MM = 20;
// One front period + one LOST sample (25% dropout: the next valid reading comes a second period later) + filter hold;
// the 120 ms period already contains the 10 ms control tick.
constexpr uint32_t FWD_FLOOR_LATENCY_MS = 2 * FRONT_SENSE_PERIOD_MS + FWD_FILTER_HOLD_MS;
constexpr int16_t FWD_FLOOR_CRUISE_MM = static_cast<int16_t>(
    FWD_BRAKE_COAST_CRUISE_MM + (CRUISE_SPEED_MM_S * FWD_FLOOR_LATENCY_MS) / 1000 + FWD_FLOOR_MARGIN_MM);
// Sonar-to-stop latency (sequential 3-sensor cycle + slew): stop this much early.
// Computed at the CREEP speed because the robot has slowed down by then.
constexpr uint16_t SONAR_LATENCY_MS = 100;
// Approach creep inside a range-gated move: when the front reading is within
// FRONT_CREEP_ZONE_MM of the stop distance, drop to FWD_CREEP_PWM (calibrate: slow
// enough to stop within a few mm, fast enough never to stall; above MIN_PWM).
constexpr int16_t FWD_CREEP_PWM = 100;
constexpr int16_t FWD_CREEP_SPEED_MM_S = 115; // speed at FWD_CREEP_PWM and REF_BATTERY_MV
constexpr int16_t FRONT_STOP_LEAD_MM =
    static_cast<int16_t>(FWD_CREEP_SPEED_MM_S * SONAR_LATENCY_MS / 1000);
// Window around the expected wall distance in which a reading may gate the move.
constexpr int16_t FRONT_GATE_WINDOW_MM = CELL_LENGTH_MM / 2;
// Maximum acceptable offset from the centred start position (mm). When the
// measured front distance at FWD start is within expectedMm ± this, the safety
// invariants use the measured distance as the reference. Outside this window the
// reading is not a plausible wall at the destination cell's end (open space, or
// a real obstacle). Ref: https://micromouseonline.com/2011/10/12/using-the-front-sensors-for-triggering-turns
constexpr int16_t FWD_START_OFFSET_WINDOW_MM = 150;
// --- Offset-start anchor refinement (safety-review F2 fix, 2026-11-17) ---
// The anchor is not one raw sample: the first samples that arrive before the robot can
// move (measured first motion 120-250 ms after the command; the front fires every 120 ms
// during FWD) are averaged, so the anchor has the same noise statistic the median filter
// it is compared against sees. Samples are only taken inside this window (t <= 130 ms
// means at most the sample at t=120, which is still 0 mm of travel even at the earliest
// documented motion onset).
constexpr uint32_t FWD_ANCHOR_SAMPLE_WINDOW_MS = 130;
// C2 hardening (safety-review pass 2, reviewer seeds 917/1310 = k*131): when EVERY sample
// inside the normal window was dropped (25% dropout can eat both t=0 and t=120), keep
// waiting for the first fresh sample until this age - still at/below the measured worst
// first-motion onset (250 ms) plus margin - instead of falling back to the v6
// assumed-position rules, which false-tripped cause 4 at 0-41 mm of travel.
constexpr uint32_t FWD_ANCHOR_MAX_WAIT_MS = 300;
// While an anchor is active, the 'end wall cannot read this short' invariant only arms once
// this much LOWER-bound travel has accrued (safety-review F2). All measured false blocks of
// legitimate offset starts fire at 0-21 mm of travel (anchor sample noise vs the filter
// before the robot meaningfully moves); disarming that window removes them without widening
// the obstacle tolerance at real approach travels. Static obstacles inside the window are
// excluded by the start gates + anchor consistency + the end-of-move travel check below;
// appearing obstacles arm the invariant (full tolerance) as soon as the robot has rolled.
// C2 hardening: 30 -> 60 mm. The reviewer's remaining seeds tripped the invariant exactly
// as travelLo crossed 30 with the anchor/filter disagreement not yet dead; 60 mm keeps the
// invariant disarmed through that band. An obstacle APPEARING beyond 60 mm of roll is
// caught with full tolerance, and the hard braking floor below is unchanged at all travels.
constexpr int16_t FWD_ANCHOR_ARM_TRAVEL_MM = 60;
// An anchored FWD_CELL that ends DONE must have covered at least this much ground
// (225 mm = 61.6% of the pitch). The smallest legitimate anchored move is a -120 mm
// offset start (anchor 295 -> align to 45 = 250 mm of travel); 225 sits ~2.5 sigma of
// anchor+measurement noise below that. Below it, the anchored surface was not the
// destination wall (an obstacle inside the anchor window): finish FAILED(OBSTACLE_BLOCKED,
// diagnostic cause 8) so the brain re-localises instead of silently advancing the pose.
// Note ~70% was considered and rejected: it would false-fail legitimate -120 starts
// (68.5% travel) - the two requirements meet at ~62%.
constexpr int16_t FWD_ANCHOR_MIN_TRAVEL_MM = 225;
constexpr int16_t SIDE_CENTER_MAX_MM = 220;

#ifdef ECHOMAZE_REAL_CAR
// Real 4-wheel skid-steer on one L298N (esp32dev build): a pivot drags the wheels sideways,
// so breakaway needs far more torque than straight driving, and the L298N drops ~2-3 V
// (Fast Robots lab 4: on-axis turn needed PWM 145 vs ~40-60 straight,
// https://shaostassen.github.io/ShaoFastRobots/Fast%20Robots%20Stuff/lab-4 ; ST L298 datasheet
// Vsat up to ~4.9 V total at 2 A). Matches the gateway manual pivot floor (TELEOP_PIVOT_MIN_PWM=200).
// The sim values below stalled every TURN_L90 on the real car (timeout, no rotation).
constexpr int16_t TURN_PWM = 255;
constexpr int16_t TURN_PWM_BREAKAWAY = 200; // minimum PWM to start a pivot from rest
constexpr int16_t TURN_PWM_FLOOR = 170;     // minimum PWM to keep a pivot moving
#else
constexpr int16_t TURN_PWM = 160;
// Pivot floor, CALIBRATE ON THE REAL ROBOT (hardware/BRINGUP.md). Sim measured
// breakaway 72 (3/3) and keep-moving 66 (3/3, 62 stalls); defaults add margin.
constexpr int16_t TURN_PWM_BREAKAWAY = 80; // minimum PWM to start a pivot from rest
constexpr int16_t TURN_PWM_FLOOR = 72;     // minimum PWM to keep a pivot moving
#endif
constexpr int16_t TURN_BRAKE_PWM_MAX = 100; // bound on reverse torque used to brake
constexpr int16_t TURN_STALL_RATE_CDEG_S = 200; // |yaw rate| below this = not turning
constexpr uint32_t TURN_STALL_MS = 300;    // not turning this long outside band = stall
constexpr int16_t TURN_STALL_STEP_PWM = 8; // PWM added per stall detection
constexpr uint32_t TURN_SETTLE_MS = 150;   // motors off before the final error is read
// Post-turn front gate (batch-6 RCA P6): a VALID front value must be backed by this many distinct fresh samples taken after
// the motors stopped (the HAL median-of-3 lags the nose by up to two samples), waiting at most TURN_GATE_FRESH_MAX_MS from
// the moment the heading entered the band (>= 3 front periods at the 180 ms no-priority cadence).
constexpr uint32_t TURN_GATE_MIN_FRESH_SAMPLES = 2;
constexpr uint32_t TURN_GATE_FRESH_MAX_MS = 600;
// Batch-7 RCA P-C: an INVALID front sample never bumps the generation, so a blind -> blind turn (open corridor on both
// headings) never looked "fresh" and never got its back-off / probe credit. An invalid latest sample that PERSISTS this
// long after the motors stopped (two sonar periods) is evidence taken after the pivot.
constexpr uint32_t TURN_GATE_INVALID_PERSIST_MS = 2 * FRONT_SENSE_PERIOD_MS;
constexpr int16_t TURN_TOLERANCE_CDEG = 300;
constexpr int32_t TURN_EXPECTED_RATE_CDEG_S = 4000; // 40 deg/s from plant trials
constexpr int16_t TURN_MAX_RATE_CDEG_S = 18000;
constexpr uint32_t TURN_TIMEOUT_MARGIN_MS = 1000;
constexpr uint8_t TURN_TIMEOUT_MULTIPLIER = 2;

// Forward heading/side-wall and turn cascade gains.
constexpr float FWD_HEADING_KP_PWM_PER_CDEG = 0.15f;
// (SIDE_CENTER_KP_PWM_PER_MM 0.20 retired by F1: see the SIDE_CENTER_* cascade block below.)
// --- R1 lateral PD wall-centering during FWD_CELL cruise (LATERAL-PD-DRAFT.md / NEXT-FIXES.md 1,
// 2026-11-20 replay RCA: robots ended 134-182 mm off the corridor centre line and grazed wall
// stubs). Dual-wall corridor: e_lat = d_left - d_right; single-wall corridor: 2*(d - target).
// F1 (2026-11-20 tester round, design decision): a CASCADE, not a parallel PWM trim — the
// lateral PD demands a HEADING OFFSET (capped at SIDE_CENTER_MAX_YAW_CDEG) and the existing
// cardinal yaw-hold tracks the shifted target; the earlier PWM-domain trim (+-20 PWM clamp,
// KP 0.20 PWM/mm) fought the yaw-hold and oscillated (tester instrumentation: PWM diff +-10,
// lateral error 25 -> 9.7 mm after 0.9 cell) and is retired. Guards kept: acoustic deadband,
// doorway step (derivative suppressed), 8 deg authority gate, one-wall tracking. ---
constexpr int16_t SIDE_CENTER_TARGET_MM = (CELL_INNER_MM - CHASSIS_WIDTH_MM) / 2;  // (350-150)/2 = 100 mm centred
constexpr int16_t SIDE_CENTER_DEADBAND_MM = 35;      // HC-SR04 ringdown: closer readings are invalid
constexpr int16_t SIDE_CENTER_DOORWAY_STEP_MM = 70; // one-cycle step => doorway: freeze the D term
constexpr int16_t SIDE_CENTER_MAX_YAW_CDEG = 800;   // 8 deg: cap on the demanded heading offset AND the authority gate
// Gains from the closed-loop plant model (yaw rate 0.4 deg/s per PWM of differential, lateral speed
// v*sin(yaw), v ~ 372 mm/s): KP 8 cdeg/mm commands half the 8 deg cap at a 25 mm offset (no slam into
// saturation at the typical replay offset), and the D term IS the lateral velocity (d(latErr)/dt = 2*x-dot),
// so the velocity lead KD/KP = 0.25 s matches the yaw momentum of the inner loop - the damping that the
// tester's oscillation (+-10 PWM, 25 -> 9.7 mm after 0.9 cell) was missing. Robustness swept over +-40 %
// yaw-rate and cruise-speed variation and 25-40 mm initial offsets: |x| <= 4 mm by ~1.5 cells, <= 2 mm
// by 2 cells, no limit cycle. CALIBRATE ON HARDWARE with the real skid-steer's yaw response.
constexpr float SIDE_CENTER_KP_CDEG_PER_MM = 8.0f;
constexpr float SIDE_CENTER_KD_CDEG_PER_MM_S = 2.0f;
constexpr float TURN_HEADING_KP_RATE_PER_CDEG = 2.0f;
constexpr float TURN_RATE_KP_PWM_PER_CDEG_S = 0.010f;
// Rate-loop integral (PWM per cdeg/s per s) and creep rate. Without them the
// tail of the heading cascade decays to the PWM floor, where the sim pivot only
// turns 3-5 deg/s, and the turn runs out the clock short of the band.
constexpr float TURN_RATE_KI_PWM_PER_CDEG_S_S = 0.05f;
constexpr int16_t TURN_MIN_RATE_CDEG_S = 2000; // never ask for less than 20 deg/s outside the band

// Retained for encoder-equipped builds; baseline wiring has no encoders.
constexpr int32_t TICKS_PER_CELL = 500;

// --- FWD_CELL v6: two phases (see MOTION.md) ---
// Phase 1 CRUISE on the battery-compensated time model with safety only (hard floor, "reading shorter than the
// end wall can be", blind handling). Phase 2 ALIGN after the time end: closed loop at creep speed to the target
// front distance, from the median of fresh samples measured at rest. DONE only after the align (or when no wall is
// in range). All values below are sim values: calibrate on the real car (hardware/BRINGUP.md).
constexpr uint32_t FWD_ALIGN_SETTLE_MS = 250;      // standstill before a measurement (cruise coast dies out)
constexpr uint8_t FWD_ALIGN_DISCARD_SAMPLES = 2;   // first fresh samples after a stop still contain pre-stop values (median-of-3)
constexpr int16_t FWD_ALIGN_PRIOR_MAX_MOVE_MM = 30;  // a longer creep move is not trusted as exact: measure afresh
constexpr uint8_t FWD_ALIGN_SAMPLES = 20;          // fresh distinct valid samples per measurement
constexpr uint8_t FWD_ALIGN_MIN_SAMPLES = 8;       // needed to act on a measurement
constexpr uint32_t FWD_ALIGN_MEAS_TIMEOUT_MS = 3000;
constexpr uint32_t FWD_ALIGN_NOVALID_MS = 700;     // no valid sample at all this long after settling: no wall in range
constexpr int16_t FWD_ALIGN_CAPTURE_MM = 250;      // a reading within this is the destination cell's wall (floor stop ~130-160; a next-cell wall reads >= ~340)
constexpr int16_t FWD_ALIGN_TOL_MM = 4;            // |reading - target| below this: aligned
constexpr int16_t FWD_SONAR_READING_BIAS_MM = 5;   // sim sonar reads 5 mm short of the true distance (sonar truth -5)
constexpr int16_t FWD_ALIGN_TARGET_MM = FRONT_STOP_MM - FWD_SONAR_READING_BIAS_MM;
constexpr int16_t FWD_FILTER_LAG_MM = 40;           // distance driven while a reading ages in the filter (~100 ms at cruise)
constexpr uint32_t FWD_OBSTACLE_CONFIRM_MS = 130;   // the "end wall can't read this short" rule must hold this long (two sonar periods of noise)
constexpr uint8_t FWD_ALIGN_MAX_ITER = 2;          // creep moves per FWD_CELL
constexpr int16_t FWD_ALIGN_REFINE_TOL_MM = 5;     // after the first move only a larger error is chased (noise hysteresis)
constexpr int16_t FWD_ALIGN_MAX_BACK_MM = 80;      // never reverse further than this (no rear sensor)
constexpr uint32_t FWD_ALIGN_LAG_MS = 20;          // motors on before the robot moves (sim creep: ~0; real car: calibrate)
constexpr int16_t FWD_ALIGN_COAST_MM = 2;          // creep coast after the cut (sim: moved distance = speed * on-time)
constexpr uint32_t FWD_ALIGN_MOVE_MAX_MS = 1500;
constexpr uint32_t FWD_ALIGN_FINAL_SETTLE_MS = 120;  // after the last move (creep coast is ~0)
constexpr int16_t FWD_ALIGN_BACKOFF_MM = 40;        // no echo at rest while a wall was close: inside the 20 mm minimum range
// Batch-7 RCA A3 (F1/F2). The FORWARD creep on-time uses a worst-case speed model so the move can only undershoot (A3: the
// +26% real creep speed turned a 162 mm command into 204 mm and drove the nose 56 mm past the target into the dead zone);
// the closed-loop measurement after the move then corrects the residual. CALIBRATE ON HARDWARE: the sim value (+26% over
// 115 mm/s, same family as RECENTER_SPEED_MODEL_FACTOR) is NOT a hardware truth.
constexpr float FWD_ALIGN_FWD_SPEED_MODEL_FACTOR = 1.30f;
// After the last creep move the position is MEASURED once more; no valid echo at rest while the wall was predicted this
// close (target + 20 mm) = the nose is inside the dead zone -> one bounded back-off (tail gap only grows with an overshoot).
constexpr int16_t FWD_ALIGN_DEADZONE_EST_MM = FWD_ALIGN_TARGET_MM + 20;
// The measurement after the LAST allowed creep move only judges (finish / dead-zone recovery), it never refines: three fresh
// valid samples (or no echo for FWD_ALIGN_NOVALID_MS) are enough, bounded by its own short timeout. The FWD deadline is
// extended once when that last move (and once more for the recovery back-off) starts, so the extra measurement can never
// turn a converged move into a false TIMEOUT (batch-7 tester run: 33/40 noisy legit moves timed out at 9 s + margin).
// Worst case stays below the bridge's 15 s primitive wait for the x1 moves the SCAN issues.
constexpr uint8_t FWD_ALIGN_VERIFY_SAMPLES = 3;
constexpr uint32_t FWD_ALIGN_VERIFY_TIMEOUT_MS = 1500;
constexpr uint32_t FWD_ALIGN_VERIFY_EXTRA_MS = 2500;
constexpr uint32_t FWD_ALIGN_MAX_MS = 9000;        // budget added to the deadline for the whole align phase

// --- Post-turn front re-centre (see MOTION.md "Post-turn re-centre") ---
// After a TURN completes, if the front sonar reads a wall within this distance,
// creep to the nearest canonical position k*CELL_LENGTH_MM + FRONT_STOP_MM.
// This corrects the chassis translation caused by skid-steer pivot turns (measured
// 10–110 mm in Gazebo with the 4WD TT motor chassis). Without it the offset accumulates
// through multiple turns, causing false OBSTACLE_BLOCKED on the next FWD.
// Ref: micromouse "post/peg detection" front-wall distance correction.
constexpr int16_t RECENTER_MAX_FRONT_MM = 570;     // ~1.5 cells: wall must be within this to re-centre
constexpr int16_t RECENTER_MAX_MOVE_MM = 120;       // never move more than this (design condition c)
constexpr int16_t RECENTER_TOL_MM = 8;              // within this of canonical: skip
constexpr int16_t RECENTER_MIN_FRONT_MM = 30;       // reading below this is unreliable (sonar minimum range)
// Reverse re-centre is capped at the align phase's no-rear-sensor bound (MOTION.md): a
// larger reverse error skips the re-centre entirely (the FWD anchor absorbs the offset).
constexpr int16_t RECENTER_REVERSE_MAX_MM = 80;
// --- Re-centre creep bounding (safety-review F3 fix, 2026-11-17) ---
// The heading-hold correction is clamped during the creep, and the creep on-time is
// computed from a worst-case speed, so the mean-wheel PWM floor-lift (MIN_PWM floors the
// slow wheel: mean PWM rises to ~107 for corr 15, sim speed +21%) can never make the
// robot out-run the modeled distance. The move is closed-loop: re-measured at rest and
// corrected once. Re-check this factor in BRINGUP if the real creep speed calibration
// changes (it must cover floor-lift + battery compensation).
constexpr int16_t RECENTER_CORR_MAX_PWM = 15;
constexpr float RECENTER_SPEED_MODEL_FACTOR = 1.45f;
constexpr uint8_t RECENTER_MAX_STEPS = 2;           // creep moves per re-centre (measure -> creep -> re-measure)
// Ambiguous half-cell band: skip re-centre when the front reading is within this of a cell boundary
// (the robot might be in either cell, and driving toward the wrong canonical would be destructive).
constexpr int16_t RECENTER_AMBIGUOUS_BAND_MM = 40;  // half a cell ± this
// Re-measure timeout for the second pass (only 3+ samples are needed to re-decide).
constexpr uint32_t RECENTER_REMEAS_TIMEOUT_MS = 800;
// Total wall-clock budget granted to the re-centre when it starts (settle 250 + measure
// <=2000 + creep <=1500 + settle 120 + re-measure <=800 + creep <=1500 + final settle 120
// + margin). Extends the TURN deadline so the re-centre can never fail the turn itself
// with a false TIMEOUT.
constexpr uint32_t RECENTER_MAX_MS = 6500;
// A re-centre only starts if TURN + re-centre fit inside this budget, safely below the
// brain's 15 s primitive-result timeout (brain_node.py t_res_end): a turn that burned its
// whole stall budget (10 s) skips the re-centre instead of outliving the brain's wait.
constexpr uint32_t RECENTER_TOTAL_BUDGET_MS = 14000;

// --- Brain-requested (wide) fore-aft re-centre: PrimitiveType::RECENTRE (batch-7 RCA A2, design question Q4) ---
// Same closed loop as the post-turn re-centre, but for offsets the automatic one skips (A2: +124 / +125 / +171 mm). Only
// started by an explicit command, only after the brain saw a valid stable front echo; every <= RECENTER_WIDE_STEP_MM step
// is re-measured and must move the reading by the right sign and about the right amount, else the re-centre ends there
// (no blind continuation). Reverse is safe by the lattice argument: tail gap to the nearest wall behind = 50 + f > f.
constexpr int16_t RECENTER_WIDE_MAX_MOVE_MM = 190;
constexpr int16_t RECENTER_WIDE_REVERSE_MAX_MM = 190;
constexpr int16_t RECENTER_WIDE_STEP_MM = 80;
constexpr uint8_t RECENTER_WIDE_MAX_STEPS = 3;
constexpr int16_t RECENTER_WIDE_SPREAD_MAX_MM = 25;     // the samples of one measurement must agree (a graze flickers)
constexpr int16_t RECENTER_WIDE_VERIFY_MIN_PCT = 40;    // (retired by R4: an undershoot in the right direction continues)
constexpr int16_t RECENTER_WIDE_VERIFY_MIN_MM = 15;     // R4: a step must move the reading at least this far the right way
constexpr uint32_t RECENTER_WIDE_MAX_MS = 10000;        // whole primitive, below the brain's 15 s result wait

// --- Horn (protocol v2.4 CMD_HORN, core/horn.h) ---
// Longest lease one CMD_HORN may ask for. The apps repeat on=1 every 150 ms with a 400 ms lease while the
// button is held, so a lost release (or a dropped link) silences the horn within 1 s at worst.
constexpr uint16_t HORN_MAX_TTL_MS = 1000;

} // namespace config
} // namespace echomaze

#endif // ECHOMAZE_ROBOT_CONFIG_H
