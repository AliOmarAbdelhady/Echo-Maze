#ifdef ECHOMAZE_FWD_TRACE
#include <stdio.h>
#define FWD_TRACE(...) do { printf(__VA_ARGS__); fflush(stdout); } while (0)
#else
#define FWD_TRACE(...) do {} while (0)
#endif
#include "primitive_controller.h"
#include <stdlib.h>
#include <math.h>

namespace echomaze {
namespace core {

int16_t PrimitiveController::wrapDegC(int32_t cdeg) {
    while (cdeg > 18000) cdeg -= 36000;
    while (cdeg < -18000) cdeg += 36000;
    return static_cast<int16_t>(cdeg);
}

// Close-then-blind history (cause-9 hardening, 2026-11-19): the last valid front reading,
// shared with the state machine when wired (manual-driving samples included).
void PrimitiveController::noteFrontValid(int16_t mm, uint32_t nowMs) {
    if (sharedHistFrontMm_) *sharedHistFrontMm_ = mm;
    else ownHistFrontMm_ = mm;
    if (sharedHistFrontMs_) *sharedHistFrontMs_ = nowMs;
    else ownHistFrontMs_ = nowMs;
}

int16_t PrimitiveController::median3(int16_t a, int16_t b, int16_t c) {
    if (a > b) { int16_t t = a; a = b; b = t; }
    if (b > c) { int16_t t = b; b = c; c = t; }
    if (a > b) { b = a; }
    return b;
}

// Nearest cardinal index k such that ref + k*90deg is closest to headingCdeg.
int16_t PrimitiveController::cardinalIndexOf(int16_t headingCdeg) const {
    const int32_t rel = wrapDegC(static_cast<int32_t>(headingCdeg) - headingRefCdeg_);
    const int32_t half = config::CARDINAL_CDEG / 2;
    return static_cast<int16_t>(rel >= 0 ? (rel + half) / config::CARDINAL_CDEG
                                         : -((-rel + half) / config::CARDINAL_CDEG));
}

// Feed the median-of-3 front filter: new value, or a held value re-sampled every
// FWD_FILTER_HOLD_MS (the real sonar holds a reading between sequential cycles).
void PrimitiveController::pushFront(int16_t mm, bool valid, uint32_t nowMs) {
    if (valid && mm > 0) {
        frontLastValidMs_ = nowMs;
        frontSeenValid_ = true;
        noteFrontValid(mm, nowMs);
        const bool changed = (frontHistN_ == 0) || mm != frontHist_[frontHistN_ - 1];
        if (changed || nowMs - frontLastPushMs_ >= config::FWD_FILTER_HOLD_MS) {
            if (frontHistN_ < 3) {
                frontHist_[frontHistN_++] = mm;
            } else {
                frontHist_[0] = frontHist_[1];
                frontHist_[1] = frontHist_[2];
                frontHist_[2] = mm;
            }
            frontLastPushMs_ = nowMs;
        }
    }
    if (frontHistN_ == 0) {
        frontFiltValid_ = false;
    } else {
        frontFiltMm_ = frontHistN_ == 3 ? median3(frontHist_[0], frontHist_[1], frontHist_[2])
                       : frontHistN_ == 2 ? static_cast<int16_t>((frontHist_[0] + frontHist_[1]) / 2)
                                          : frontHist_[0];
        frontFiltValid_ = (nowMs - frontLastValidMs_) <= config::FWD_FILTER_STALE_MS;
    }
}

PrimitiveController::PrimitiveController()
    : status_(PrimitiveStatus::IDLE),
      failReason_(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
      startTimeMs_(0),
      deadlineMs_(0),
      targetHeadingCdeg_(0),
      initialHeadingCdeg_(0),
      startTicksL_(0),
      startTicksR_(0),
      targetTicks_(0),
      netTicksTraveled_(0),
      encoderMode_(false),
      batteryMv_(0),
      cellMs_(config::CELL_MS),
      rangeFallback_(false),
      headingRefCdeg_(0),
      fwdCardinalIdx_(0),
      wallYawTotalCdeg_(0),
      frontHistN_(0),
      frontFiltMm_(0),
      frontFiltValid_(false),
      frontLastPushMs_(0),
      frontLastValidMs_(0),
      travelHiMm_(0.0f),
      travelLoMm_(0.0f),
      lastTickMs_(0),
      blockCause_(0),
      blindPaused_(false),
      blindPauseStartMs_(0),
      blindFlushed_(false),
      blindPauseAgeMs_(0),
      moveStartMs_(0),
      frontSeenValid_(false),
      ownHistFrontMm_(-1),
      ownHistFrontMs_(0),
      sharedHistFrontMm_(nullptr),
      sharedHistFrontMs_(nullptr),
      fwdPhase_(0),
      phaseStartMs_(0),
      alignN_(0),
      shortSinceMs_(0),
      alignAnyValid_(false),
      alignDiscard_(0),
      alignLastGen_(0),
      alignLastSampleMs_(0),
      alignIter_(0),
      alignDir_(1),
      alignMoveMs_(0),
      alignMoveDist_(0),
      alignPrevEst_(0),
      alignPrevN_(0),
      wallDiffHistN_(0),
      wallLastPushMs_(0),
      wallWindowStartMs_(0),
      wallRingN_(0),
      fwdStartFrontMm_(0),
      anchorN_(0),
      anchorLastGen_(0),
      anchorLastSampleMs_(0),
      anchorRefined_(true),
      alignEstMm_(0),
      alignEstValid_(false),
      turnSettling_(false),
      turnSettleStartMs_(0),
      turnStallStartMs_(0),
      turnMovingStartMs_(0),
      turnBoostPwm_(0),
      turnIntegral_(0.0f),
      turnLastMs_(0),
      finalTurnErrorCdeg_(0),
      turnStartFrontGen_(0),
      turnSettleStartGen_(0),
      turnStartFrontTsMs_(0),
      recentreActive_(false),
      recentreWide_(false),
      alignRecoverDone_(false),
      recentrePhase_(0),
      recentrePhaseStartMs_(0),
      recentreTargetMm_(0),
      recentreDir_(0),
      recentreMoveMs_(0),
      recentreIntendedMm_(0),
      recentreSteps_(0),
      recentreStepCapMm_(0),
      recentreMaxSteps_(0),
      recentreMovedMm_(0),
      recentreMovedRevMm_(0),
      recentrePendingMm_(0),
      recentreLastMeasMm_(0),
      recentreSampleN_(0),
      recentreLastGen_(0),
      recentreLastSampleMs_(0),
      recentreDiscard_(0) {}

bool PrimitiveController::start(const proto::CmdPrimitiveMsg &cmd,
                                IMotor &motor,
                                IRange &range,
                                IImu &imu,
                                uint32_t nowMs) {
    currentCmd_ = cmd;
    startTimeMs_ = nowMs;
    status_ = PrimitiveStatus::RUNNING;
    failReason_ = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
    netTicksTraveled_ = 0;

    encoderMode_ = motor.hasEncoders();
    motor.getTicks(startTicksL_, startTicksR_);
    initialHeadingCdeg_ = imu.getHeadingCdeg();

    // A re-centre (post-turn, or the brain-requested RECENTRE primitive) that was preempted/aborted mid-way must never leak its
    // state into the NEXT primitive, whatever that is (FWD_CELL, STOP, TURN_*, RECENTRE): clear it on EVERY start. The RECENTRE
    // case below re-arms what it needs. (Adversarial case 8: STOP/E-STOP mid-RECENTRE, then FWD_CELL.)
    recentreActive_ = false;
    recentreWide_ = false;
    recentrePhase_ = 0;
    recentreSampleN_ = 0;
    recentreDiscard_ = 0;
    recentreSteps_ = 0;
    recentreStepCapMm_ = 0;
    recentreMaxSteps_ = 0;

    switch (cmd.primitive_type) {
        case static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL): {
            uint8_t cellCount = (cmd.param >= 1) ? cmd.param : 1;
            targetTicks_ = cellCount * config::TICKS_PER_CELL;
            cellMs_ = config::CELL_MS;
            if (batteryMv_ > 0) {
                uint32_t permille = (static_cast<uint32_t>(config::REF_BATTERY_MV) * 1000u) / batteryMv_;
                if (permille < config::CELL_MS_COMP_MIN_PERMILLE) permille = config::CELL_MS_COMP_MIN_PERMILLE;
                if (permille > config::CELL_MS_COMP_MAX_PERMILLE) permille = config::CELL_MS_COMP_MAX_PERMILLE;
                cellMs_ = (config::CELL_MS * permille + 500) / 1000;
            }
            // Cruise (time model) + the whole align phase + margin.
            deadlineMs_ = nowMs + cellCount * cellMs_ + config::FWD_ALIGN_MAX_MS + config::CELL_TIMEOUT_MARGIN_MS;
            rangeFallback_ = false;
            // Hold the nearest absolute cardinal heading, not the heading we happened
            // to start at, so turn/travel errors never accumulate.
            fwdCardinalIdx_ = cardinalIndexOf(initialHeadingCdeg_);
            targetHeadingCdeg_ = cardinalHeading(fwdCardinalIdx_);
            wallYawTotalCdeg_ = 0;
            frontHistN_ = 0;
            frontFiltValid_ = false;
            frontLastPushMs_ = nowMs;
            frontLastValidMs_ = nowMs;
            travelHiMm_ = 0.0f;
            travelLoMm_ = 0.0f;
            lastTickMs_ = nowMs;
            blockCause_ = 0;
            frontSeenValid_ = false;
            blindPaused_ = false;
            blindPauseStartMs_ = 0;
            blindPauseAgeMs_ = 0;
            blindFlushed_ = false;
            moveStartMs_ = nowMs;
            fwdPhase_ = 0;
            phaseStartMs_ = nowMs;
            alignN_ = 0;
            alignDiscard_ = 0;
            alignLastGen_ = 0;
            alignLastSampleMs_ = 0;
            alignIter_ = 0;
            alignDir_ = 1;
            alignMoveMs_ = 0;
            alignMoveDist_ = 0;
            alignPrevEst_ = 0;
            alignPrevN_ = 0;
            alignRecoverDone_ = false;
            wallDiffHistN_ = 0;
            wallLastPushMs_ = nowMs;
            wallWindowStartMs_ = nowMs;
            wallRingN_ = 0;
            fwdStartFrontMm_ = 0;  // reset; set below if a valid reading is within the offset window
            anchorN_ = 0;
            anchorLastGen_ = 0;
            anchorLastSampleMs_ = nowMs;
            // Always arm the refinement: even when the very first sample is dropped (25%
            // dropout), the fresh pre-motion samples inside the window can still anchor.
            anchorRefined_ = false;
            alignEstMm_ = 0;
            alignEstValid_ = false;
            // R1 lateral PD: fresh derivative state at every cruise start.
            latLastErrMm_ = 0;
            latLastErrMs_ = nowMs;
            latLastErrValid_ = false;
            latLastLeftMm_ = 0;
            latLastRightMm_ = 0;

            // A wall already closer than the destination cell's end wall can be means the path is blocked.
            int16_t frontMm = 0;
            bool valid = false;
            range.getFrontSonar(frontMm, valid);
            const int expectedMm = config::FRONT_STOP_MM + cellCount * config::CELL_LENGTH_MM;
            if (valid && frontMm > 0) {
                noteFrontValid(frontMm, nowMs);
                const bool closeNow = frontMm <= config::FRONT_IMMEDIATE_OBSTACLE_MM;
                const bool closeEarlyWall =
                    frontMm <= config::FRONT_STOP_MM + config::CELL_LENGTH_MM &&
                    frontMm < expectedMm - config::FRONT_GATE_WINDOW_MM;
                if (closeNow || closeEarlyWall) {
                    motor.stop();
                    status_ = PrimitiveStatus::FAILED;
                    failReason_ = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
                    return false;
                }
                pushFront(frontMm, true, nowMs);
                // Offset-start: when the reading is within ±FWD_START_OFFSET_WINDOW_MM of the
                // expected centred position, record it as the actual start distance. The safety
                // invariants will use this instead of the assumed position, so an offset robot
                // (e.g. +110 mm forward after a 180° pivot) does not trip a false OBSTACLE_BLOCKED.
                // The first sample only PROVISIONALLY anchors (safety-review F2): updateFwd
                // refines it from the further fresh samples that arrive before first motion.
                const int diff = frontMm - expectedMm;
                if (diff >= -config::FWD_START_OFFSET_WINDOW_MM &&
                    diff <=  config::FWD_START_OFFSET_WINDOW_MM) {
                    fwdStartFrontMm_ = frontMm;
                    anchorBuf_[0] = frontMm;
                    anchorN_ = 1;
                    anchorLastGen_ = range.getFrontSampleGeneration();
                    anchorLastSampleMs_ = nowMs;
                    anchorRefined_ = false;
                }
            } else {
                // Blind start with a FRESH close history (the ARM seed of requirement A,
                // 2026-11-19, or a real close read moments ago): the nose may sit in the
                // sonar dead zone against a wall - inside a maze an invalid front at rest
                // means jammed or sensor-dead, never "open field" (an open corridor only
                // goes blind after the last close read ages out). Refuse the START so the
                // wheels never grind blind against whatever the nose touches; the brain
                // re-senses and decides. Turns/reverse are unaffected (no front read),
                // and after FWD_CLOSE_BLIND_AGE_MS without a close read the move starts
                // and is judged by the TRAVEL_UNVERIFIED finish rule below instead.
                const int16_t lastValidMm = histFrontMm();
                if (lastValidMm >= 0 && lastValidMm <= config::FWD_CLOSE_BLIND_MM &&
                    (nowMs - histFrontMs()) <= config::FWD_CLOSE_BLIND_AGE_MS) {
                    motor.stop();
                    blockCause_ = 9;
                    status_ = PrimitiveStatus::FAILED;
                    failReason_ = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
                    return false;
                }
            }
            motor.setPwm(config::CRUISE_PWM, config::CRUISE_PWM);
            break;
        }

        case static_cast<uint8_t>(proto::PrimitiveType::TURN_L90):
        case static_cast<uint8_t>(proto::PrimitiveType::TURN_R90):
        case static_cast<uint8_t>(proto::PrimitiveType::TURN_180): {
            const int16_t turnAngleCdeg =
                cmd.primitive_type == static_cast<uint8_t>(proto::PrimitiveType::TURN_L90) ? 9000 :
                cmd.primitive_type == static_cast<uint8_t>(proto::PrimitiveType::TURN_R90) ? -9000 : 18000;
            // Absolute: snap where we are to the nearest cardinal, then add the turn,
            // so a previous 3 deg short/long turn is corrected rather than carried on.
            const int16_t deltaIdx = turnAngleCdeg / config::CARDINAL_CDEG;
            targetHeadingCdeg_ = cardinalHeading(cardinalIndexOf(initialHeadingCdeg_) + deltaIdx);
            const uint32_t expectedMs =
                (static_cast<uint32_t>(abs(turnAngleCdeg)) * 1000) /
                config::TURN_EXPECTED_RATE_CDEG_S;
            deadlineMs_ = nowMs + expectedMs * config::TURN_TIMEOUT_MULTIPLIER +
                          config::TURN_TIMEOUT_MARGIN_MS;
            turnSettling_ = false;
            turnSettleStartMs_ = nowMs;
            turnSettleStartGen_ = range.getFrontSampleGeneration();
            turnStallStartMs_ = nowMs;
            turnMovingStartMs_ = nowMs;
            turnBoostPwm_ = 0;
            turnIntegral_ = 0.0f;
            turnLastMs_ = nowMs;
            finalTurnErrorCdeg_ = wrapDegC(targetHeadingCdeg_ - initialHeadingCdeg_);
            turnStartFrontGen_ = range.getFrontSampleGeneration();
            turnStartFrontTsMs_ = range.getFrontSampleTimestampMs();
            // A previous turn aborted mid-re-centre would otherwise leak its state here.
            recentreActive_ = false;
            recentreWide_ = false;
            recentrePhase_ = 0;
            recentreSampleN_ = 0;
            recentreDiscard_ = 0;
            recentreSteps_ = 0;
            recentreStepCapMm_ = 0;
            recentreMaxSteps_ = 0;
            recentreMovedMm_ = 0;
            recentreMovedRevMm_ = 0;
            recentrePendingMm_ = 0;
            recentreLastMeasMm_ = 0;
            motor.stop();
            break;
        }

        case static_cast<uint8_t>(proto::PrimitiveType::RECENTRE): {
            // Brain-requested wide fore-aft re-centre (batch-7 RCA A2, design question Q4): standing still, heading held,
            // measure -> fold onto the lattice -> creep in verified steps. No heading change, no turn.
            cellMs_ = config::CELL_MS;
            if (batteryMv_ > 0) {
                uint32_t permille = (static_cast<uint32_t>(config::REF_BATTERY_MV) * 1000u) / batteryMv_;
                if (permille < config::CELL_MS_COMP_MIN_PERMILLE) permille = config::CELL_MS_COMP_MIN_PERMILLE;
                if (permille > config::CELL_MS_COMP_MAX_PERMILLE) permille = config::CELL_MS_COMP_MAX_PERMILLE;
                cellMs_ = (config::CELL_MS * permille + 500) / 1000;
            }
            deadlineMs_ = nowMs + config::RECENTER_WIDE_MAX_MS;
            fwdCardinalIdx_ = cardinalIndexOf(initialHeadingCdeg_);
            targetHeadingCdeg_ = cardinalHeading(fwdCardinalIdx_);
            recentreActive_ = true;
            recentreWide_ = true;
            recentrePhase_ = 0;                       // settle
            recentrePhaseStartMs_ = nowMs;
            recentreSampleN_ = 0;
            recentreDiscard_ = config::FWD_ALIGN_DISCARD_SAMPLES;
            recentreSteps_ = 0;
            if (cmd.param > 0) {
                recentreStepCapMm_ = (cmd.param > config::RECENTER_MAX_MOVE_MM)
                                         ? config::RECENTER_MAX_MOVE_MM
                                         : static_cast<int16_t>(cmd.param);
                recentreMaxSteps_ = 1;
            } else {
                recentreStepCapMm_ = config::RECENTER_WIDE_STEP_MM;
                recentreMaxSteps_ = config::RECENTER_WIDE_MAX_STEPS;
            }
            recentreMovedMm_ = 0;
            recentreMovedRevMm_ = 0;
            recentrePendingMm_ = 0;
            recentreLastMeasMm_ = 0;
            recentreDir_ = 0;
            recentreLastGen_ = range.getFrontSampleGeneration();
            recentreLastSampleMs_ = nowMs;
            motor.stop();
            break;
        }

        case static_cast<uint8_t>(proto::PrimitiveType::STOP):
            motor.stop();
            status_ = PrimitiveStatus::COMPLETED;
            break;

        default:
            motor.stop();
            status_ = PrimitiveStatus::FAILED;
            failReason_ = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
            return false;
    }

    return true;
}

void PrimitiveController::abort(IMotor &motor, proto::PrimitiveFailReason reason) {
    motor.stop();
    netTicksTraveled_ = 0;
    status_ = PrimitiveStatus::FAILED;
    failReason_ = reason;
}

// Both side walls present => the walls are cardinal-aligned references. Over
// ~0.8 s of travel the slope of (right - left) gives the true yaw error:
// d(right-left)/ds = 2*tan(psi). The gyro's own error is e_gyro, so the gyro has
// drifted by b = e_gyro - psi; shift the cardinal reference by a fraction of b.
void PrimitiveController::updateWallYaw(IRange &range, int16_t headingErr, uint32_t nowMs, bool creeping) {
    if (!config::WALL_YAW_ENABLE) return;
    int16_t leftMm = 0, rightMm = 0;
    bool leftValid = false, rightValid = false;
    range.getLeftSonar(leftMm, leftValid);
    range.getRightSonar(rightMm, rightValid);
    const bool both = leftValid && rightValid && leftMm > 0 && rightMm > 0 &&
                      leftMm <= config::SIDE_CENTER_MAX_MM && rightMm <= config::SIDE_CENTER_MAX_MM;
    if (!both || creeping) {
        wallDiffHistN_ = 0;
        wallRingN_ = 0;
        wallWindowStartMs_ = nowMs;
        return;
    }
    const int16_t diff = static_cast<int16_t>(rightMm - leftMm);
    if (wallDiffHistN_ == 0 || diff != wallDiffHist_[wallDiffHistN_ - 1] ||
        nowMs - wallLastPushMs_ >= config::FWD_FILTER_HOLD_MS) {
        if (wallDiffHistN_ < 3) {
            wallDiffHist_[wallDiffHistN_++] = diff;
        } else {
            wallDiffHist_[0] = wallDiffHist_[1];
            wallDiffHist_[1] = wallDiffHist_[2];
            wallDiffHist_[2] = diff;
        }
        wallLastPushMs_ = nowMs;
    }
    if (nowMs - wallWindowStartMs_ < config::FWD_GATE_WINDOW_MS) return;
    wallWindowStartMs_ = nowMs;
    const int16_t smoothed = wallDiffHistN_ == 3
        ? median3(wallDiffHist_[0], wallDiffHist_[1], wallDiffHist_[2]) : wallDiffHist_[wallDiffHistN_ - 1];
    if (wallRingN_ < config::WALL_YAW_WINDOWS) {
        wallRing_[wallRingN_++] = smoothed;
    } else {
        for (uint8_t i = 1; i < config::WALL_YAW_WINDOWS; ++i) wallRing_[i - 1] = wallRing_[i];
        wallRing_[config::WALL_YAW_WINDOWS - 1] = smoothed;
    }
    if (wallRingN_ < config::WALL_YAW_WINDOWS) return;

    // Least-squares slope of the ring (mm of diff per window), then yaw.
    const float n = config::WALL_YAW_WINDOWS;
    float sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (uint8_t i = 0; i < config::WALL_YAW_WINDOWS; ++i) {
        sx += i; sy += wallRing_[i]; sxx += static_cast<float>(i) * i; sxy += static_cast<float>(i) * wallRing_[i];
    }
    const float slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    const float stepMm = config::CRUISE_SPEED_MM_S * (config::FWD_GATE_WINDOW_MS / 1000.0f);
    const float psiRad = atanf(slope / (2.0f * stepMm));
    const float psiCdeg = psiRad * (18000.0f / 3.14159265f);
    const float bias = static_cast<float>(headingErr) - psiCdeg;
    if (fabsf(bias) > config::WALL_YAW_MAX_BIAS_CDEG) return; // wall and gyro disagree wildly: trust neither
    int16_t shift = static_cast<int16_t>(bias * config::WALL_YAW_GAIN);
    if (wallYawTotalCdeg_ + shift > config::WALL_YAW_MAX_TOTAL_CDEG) shift = config::WALL_YAW_MAX_TOTAL_CDEG - wallYawTotalCdeg_;
    if (wallYawTotalCdeg_ + shift < -config::WALL_YAW_MAX_TOTAL_CDEG) shift = -config::WALL_YAW_MAX_TOTAL_CDEG - wallYawTotalCdeg_;
    headingRefCdeg_ = wrapDegC(static_cast<int32_t>(headingRefCdeg_) + shift);
    wallYawTotalCdeg_ = static_cast<int16_t>(wallYawTotalCdeg_ + shift);
}

int16_t PrimitiveController::headingHoldCorr(IImu &imu) {
    const int16_t curHeading = imu.getHeadingCdeg();
    targetHeadingCdeg_ = cardinalHeading(fwdCardinalIdx_);
    const int16_t headingErr = wrapDegC(curHeading - targetHeadingCdeg_);
    return static_cast<int16_t>(-headingErr * config::FWD_HEADING_KP_PWM_PER_CDEG);
}

// FWD_CELL, phase 2: closed-loop align to the front wall at creep speed, entered when the cruise ended (time model or
// hard floor). Motors are at rest while measuring; only fresh distinct valid samples count; DONE only after the align
// converged, ran out of iterations, or when no wall of the destination cell is in range.
PrimitiveStatus PrimitiveController::updateAlign(IMotor &motor, IRange &range, IImu &imu, uint32_t nowMs, uint8_t cells) {
    auto finish = [&](bool fallback) {
        FWD_TRACE("TRACE finish phase=%d t=%u alignN=%d iter=%d fb=%d\n", fwdPhase_, (unsigned)(nowMs-startTimeMs_), alignN_, alignIter_, fallback);
        motor.stop();
        rangeFallback_ = fallback;
        // Safety-review F1 end check: a move that finishes against a CAPTURED surface must have
        // covered at least FWD_ANCHOR_MIN_TRAVEL_MM of ground. Less means the surface it anchored
        // to (or aligned against) was an obstacle inside the window, not the destination wall: a
        // DONE here would silently advance the pose a full cell on ~60% of a cell of travel.
        // FAILED(OBSTACLE_BLOCKED, diagnostic cause 8) sends the brain to its re-localisation path.
        if (alignEstValid_) {
            const int startRefMm = fwdStartFrontMm_ > 0
                ? static_cast<int>(fwdStartFrontMm_)
                : static_cast<int>(config::FRONT_STOP_MM) + static_cast<int>(cells) * config::CELL_LENGTH_MM;
            const int achievedMm = startRefMm - alignEstMm_;
            if (achievedMm < config::FWD_ANCHOR_MIN_TRAVEL_MM) {
                FWD_TRACE("TRACE FAIL8 t=%u anchor=%d est=%d achieved=%d\n", (unsigned)(nowMs-startTimeMs_), startRefMm, alignEstMm_, achievedMm);
                blockCause_ = 8;
                status_ = PrimitiveStatus::FAILED;
                failReason_ = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
                return status_;
            }
        }
        // S-MIX false-escape fix (2026-11-18, matrix s_mix_run1_212958), HARDENED twice
        // after design reviews. A FWD_CELL that never produced ONE valid front echo
        // sails past every gate (start gates, anchor, floor, blind rules all need a valid
        // reading) and this finish(false) used to report DONE with ZERO measured travel, so
        // the brain advanced the pose a full cell per blocked move and declared ESCAPED with
        // the body still inside. Rule 1 (close-then-blind HISTORY): if the last VALID front
        // reading - before or during the move, manual driving included via the shared state
        // - was close and the front then went blind, the nose is inside the blind zone
        // against something: FAILED(OBSTACLE_BLOCKED, cause 9), WHATEVER the sides read.
        // Rule 2 (2026-11-19, requirement A, matrix s_mix_run2): a blind front with NO
        // recent close reading must not be a plain DONE either - the age window released
        // run2's six blind DONEs (belief 3->6 on a robot that never moved). It is now
        // FAILED(TRAVEL_UNVERIFIED): the brain never advances the cell, re-senses from
        // evidence or reaches a SAFE FAULT, and judges the exit clear-out legs by its
        // bounded side-echo confirm rule (outside the maze every channel reads invalid -
        // measured live 2026-11-18). Age limit and the turn-then-crossing symmetry:
        // robot_config.h, FWD_CLOSE_BLIND_*.
        if (!alignEstValid_ && !alignAnyValid_ && !frontSeenValid_) {
            const int16_t lastValidMm = histFrontMm();
            const bool closeThenBlind = lastValidMm >= 0 &&
                                        lastValidMm <= config::FWD_CLOSE_BLIND_MM &&
                                        (nowMs - histFrontMs()) <= config::FWD_CLOSE_BLIND_AGE_MS;
            if (closeThenBlind) {
                FWD_TRACE("TRACE FAIL9 t=%u lastValid=%d age=%u\n",
                          (unsigned)(nowMs - startTimeMs_), lastValidMm,
                          (unsigned)(nowMs - histFrontMs()));
                blockCause_ = 9;
                status_ = PrimitiveStatus::FAILED;
                failReason_ = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
                return status_;
            }
            // Requirement A, step 2 (review 2026-11-19, S-MIX run2): a FWD whose
            // front was invalid for the WHOLE move must not be a plain DONE. Inside a
            // maze a working front sonar always sees a wall within range (walls every
            // CELL_LENGTH_MM; only a >= ~11-cell fully-open corridor exceeds the 4 m
            // max range - documented limit), so a whole-move-blind front means jammed
            // or broken, never "travelled". run2's six blind DONEs advanced the belief
            // 3->6 while the robot stood still and claimed ESCAPED 19 cm inside. The
            // age window above released those moves (the last close read aged out mid-
            // sequence), so blind-with-no-recent-close can no longer be trusted either:
            // FAILED(TRAVEL_UNVERIFIED) tells the brain the travel is unproven. The
            // brain then never advances the cell; the ONLY place this is expected is
            // the exit clear-out outside the maze (open field: every channel blind),
            // which the brain's bounded side-echo confirm rule judges instead.
            FWD_TRACE("TRACE FAIL10 t=%u travel_unverified\n", (unsigned)(nowMs - startTimeMs_));
            blockCause_ = 10;
            status_ = PrimitiveStatus::FAILED;
            failReason_ = proto::PrimitiveFailReason::TRAVEL_UNVERIFIED;
            return status_;
        }
        netTicksTraveled_ = static_cast<int32_t>(cells) * config::TICKS_PER_CELL;
        status_ = PrimitiveStatus::COMPLETED;
        return status_;
    };
    const float speedScale = static_cast<float>(config::CELL_MS) / static_cast<float>(cellMs_);
    // Start a creep move of `dist` mm in direction dir (+1 toward the wall).
    auto startMove = [&](int dir, int dist) {
        if (dir < 0 && dist > config::FWD_ALIGN_MAX_BACK_MM) dist = config::FWD_ALIGN_MAX_BACK_MM;
        // Forward moves (toward the wall) use the worst-case speed model and the creep coast, so a speed error can only
        // UNDERSHOOT (batch-7 A3: +26% real speed overshot a 162 mm command by 42 mm into the dead zone); the measurement
        // after the move corrects the residual. Reverse moves keep the nominal model (bounded by FWD_ALIGN_MAX_BACK_MM).
        const int coastMm = dir > 0 ? config::FWD_BRAKE_COAST_CREEP_MM : config::FWD_ALIGN_COAST_MM;
        const float modelFactor = dir > 0 ? config::FWD_ALIGN_FWD_SPEED_MODEL_FACTOR : 1.0f;
        const int moving = dist > coastMm ? dist - coastMm : 0;
        uint32_t onMs = config::FWD_ALIGN_LAG_MS + static_cast<uint32_t>((moving * 1000.0f) / (config::FWD_CREEP_SPEED_MM_S * speedScale * modelFactor));
        if (onMs > config::FWD_ALIGN_MOVE_MAX_MS) onMs = config::FWD_ALIGN_MOVE_MAX_MS;
        alignDir_ = static_cast<int8_t>(dir);
        alignMoveDist_ = static_cast<int16_t>(dist);
        alignMoveMs_ = onMs;
        // Keep the end-check estimate current: the reading should land dist closer to the wall
        // after a forward move (dir +1), dist farther after a reverse one.
        if (alignEstValid_) alignEstMm_ = static_cast<int16_t>(alignEstMm_ - dir * dist);
        ++alignIter_;
        // The verification measurement after the last allowed move gets its own time (see robot_config.h).
        if (alignIter_ == config::FWD_ALIGN_MAX_ITER) deadlineMs_ += config::FWD_ALIGN_VERIFY_EXTRA_MS;
        fwdPhase_ = 3;
        phaseStartMs_ = nowMs;
    };

    if (fwdPhase_ == 1 || fwdPhase_ == 4) {            // at rest: let the coast die out
        motor.stop();
        if (nowMs - phaseStartMs_ >= config::FWD_ALIGN_SETTLE_MS) {
            fwdPhase_ = 2;
            phaseStartMs_ = nowMs;
            alignN_ = 0;
            alignAnyValid_ = false;
            alignDiscard_ = config::FWD_ALIGN_DISCARD_SAMPLES;   // the HAL median-of-3 still holds samples from before the stop
            alignLastGen_ = range.getFrontSampleGeneration();
            alignLastSampleMs_ = nowMs;
        }
        return status_;
    }

    if (fwdPhase_ == 5) {                                // last correction done: short settle, then DONE
        motor.stop();
        if (nowMs - phaseStartMs_ >= config::FWD_ALIGN_FINAL_SETTLE_MS) return finish(false);
        return status_;
    }

    if (fwdPhase_ == 2) {                                // measure: fresh distinct valid samples at rest
        motor.stop();
        int16_t mm = 0; bool valid = false;
        range.getFrontSonar(mm, valid);
        if (valid && mm > 0) {
            alignAnyValid_ = true;
            noteFrontValid(mm, nowMs);
            const uint32_t gen = range.getFrontSampleGeneration();
            const bool fresh = (gen != 0) ? (gen != alignLastGen_)
                                          : (nowMs - alignLastSampleMs_ >= config::FRONT_SENSE_PERIOD_MS);
            if (fresh && alignDiscard_ > 0) {
                --alignDiscard_;
                alignLastGen_ = gen;
                alignLastSampleMs_ = nowMs;
            } else if (fresh && alignN_ < config::FWD_ALIGN_SAMPLES) {
                alignBuf_[alignN_++] = mm;
                alignLastGen_ = gen;
                alignLastSampleMs_ = nowMs;
            }
        }
        const uint32_t inPhaseMs = nowMs - phaseStartMs_;
        if (!alignAnyValid_ && inPhaseMs >= config::FWD_ALIGN_NOVALID_MS) {
            // No valid echo at rest. If a wall WAS seen closer than the capture distance, the robot is probably inside
            // the sonar's minimum range (< 20 mm): back off and measure again; otherwise nothing is in range.
            if (frontSeenValid_ && frontFiltMm_ <= config::FWD_ALIGN_CAPTURE_MM && alignIter_ < config::FWD_ALIGN_MAX_ITER &&
                alignPrevN_ == 0) {
                alignPrevN_ = 0;
                startMove(-1, config::FWD_ALIGN_BACKOFF_MM);
                return status_;
            }
            // Batch-7 RCA A3 (F1): creep moves were made against a measured wall (predicted reading <= target + 20 mm) and
            // there is no echo at rest now = the nose is inside the dead zone. One bounded back-off (<= 40 mm, cap 80): an
            // overshoot only grows the tail gap (50 mm nominal + the overshoot), so the reverse cannot reach a rear wall.
            if (!alignRecoverDone_ && alignIter_ >= 1 && alignPrevN_ > 0 && alignEstValid_ &&
                alignEstMm_ <= config::FWD_ALIGN_DEADZONE_EST_MM) {
                alignRecoverDone_ = true;
                alignPrevN_ = 0;
                deadlineMs_ += config::FWD_ALIGN_VERIFY_EXTRA_MS;     // the recovery back-off + its measurement
                startMove(-1, config::FWD_ALIGN_BACKOFF_MM);
                return status_;
            }
            return finish(false);
        }
        // A few samples all beyond the destination cell's wall: no wall to align to.
        if (alignN_ >= 3) {
            int16_t lo = alignBuf_[0];
            for (uint8_t i = 1; i < alignN_; ++i) if (alignBuf_[i] < lo) lo = alignBuf_[i];
            if (lo > config::FWD_ALIGN_CAPTURE_MM + config::FWD_ALIGN_TOL_MM) return finish(false);
        }
        // After the last allowed creep move the measurement only judges (it never starts another approach move): 3 samples.
        const bool verifyOnly = alignIter_ >= config::FWD_ALIGN_MAX_ITER;
        const uint8_t needSamples = verifyOnly ? config::FWD_ALIGN_VERIFY_SAMPLES : config::FWD_ALIGN_SAMPLES;
        const uint8_t minSamples = verifyOnly ? config::FWD_ALIGN_VERIFY_SAMPLES : config::FWD_ALIGN_MIN_SAMPLES;
        const uint32_t measTimeoutMs = verifyOnly ? config::FWD_ALIGN_VERIFY_TIMEOUT_MS : config::FWD_ALIGN_MEAS_TIMEOUT_MS;
        const bool enough = alignN_ >= needSamples;
        const bool timedOut = inPhaseMs >= measTimeoutMs;
        if (!enough && !timedOut) return status_;
        if (alignN_ == 0) return finish(true);                                                      // valid echoes, but none after the discards
        if (alignN_ < minSamples) return finish(true);                                              // could not measure
        // Trimmed mean of the samples (drop the extremes) = this measurement.
        int16_t tmp[config::FWD_ALIGN_SAMPLES];
        for (uint8_t i = 0; i < alignN_; ++i) tmp[i] = alignBuf_[i];
        for (uint8_t i = 1; i < alignN_; ++i) { int16_t v = tmp[i]; int j = i - 1; while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; --j; } tmp[j + 1] = v; }
        const uint8_t trim = alignN_ >= 16 ? 3 : (alignN_ >= 12 ? 2 : (alignN_ >= 5 ? 1 : 0));
        int32_t sum = 0;
        for (uint8_t i = trim; i < alignN_ - trim; ++i) sum += tmp[i];
        const uint8_t used = alignN_ - 2 * trim;
        const int m = static_cast<int>(sum / used);
        // Combine with the earlier measurement(s), already corrected for the creep move made since: the plant moves by
        // speed * on-time, so only the (small) measurement noise is averaged down.
        // A long move carries a speed error (e.g. +-10% of 100 mm = 10 mm, larger than the averaging gain): only short
        // corrections are trusted enough to average with the earlier measurement.
        const bool usePrior = alignPrevN_ > 0 && alignMoveDist_ <= config::FWD_ALIGN_PRIOR_MAX_MOVE_MM;
        const int est = usePrior ? (alignPrevEst_ * alignPrevN_ + m * used) / (alignPrevN_ + used) : m;
        const int estN = (usePrior ? alignPrevN_ : 0) + used;
        // Track the surface estimate for the end-of-move travel check (F1): only a reading within
        // the capture window references the surface the move is finishing against.
        alignEstMm_ = static_cast<int16_t>(est);
        alignEstValid_ = est <= config::FWD_ALIGN_CAPTURE_MM;
        if (est > config::FWD_ALIGN_CAPTURE_MM) return finish(false);                               // wall belongs to a later cell
        const int e = est - config::FWD_ALIGN_TARGET_MM;
        FWD_TRACE("TRACE measure t=%u n=%d m=%d est=%d e=%d iter=%d samples=%d,%d,%d,%d\n",(unsigned)(nowMs-startTimeMs_),alignN_,m,est,e,alignIter_,alignBuf_[0],alignBuf_[1],alignBuf_[2],alignBuf_[3]);
        const int tol = alignIter_ == 0 ? config::FWD_ALIGN_TOL_MM : config::FWD_ALIGN_REFINE_TOL_MM;
        if (abs(e) <= tol) return finish(false);
        if (alignIter_ >= config::FWD_ALIGN_MAX_ITER) return finish(abs(e) > config::FWD_ALIGN_REFINE_TOL_MM);
        const int dir = e > 0 ? 1 : -1;
        int dist = abs(e);
        if (dir < 0 && dist > config::FWD_ALIGN_MAX_BACK_MM) dist = config::FWD_ALIGN_MAX_BACK_MM;
        alignPrevEst_ = static_cast<int16_t>(est - dir * dist);                                   // where the wall should read after the move
        alignPrevN_ = static_cast<uint8_t>(estN > 60 ? 60 : estN);
        startMove(dir, dist);
        return status_;
    }

    // fwdPhase_ == 3: creep move toward the target (forward) or away from the wall (reverse), heading held
    if (nowMs - phaseStartMs_ >= alignMoveMs_) {
        motor.stop();
        // Batch-7 RCA A3 (F1): ALWAYS measure after a move, also after the last allowed one. The old shortcut (phase 5:
        // short settle, DONE) let an over-long creep end 0 mm from the wall unseen. At FWD_ALIGN_MAX_ITER the measurement
        // only judges (finish) or recovers from the dead zone, it never starts another approach move.
        fwdPhase_ = 4;
        phaseStartMs_ = nowMs;
        return status_;
    }
    const int16_t corr = headingHoldCorr(imu);
    int16_t pwmL = static_cast<int16_t>(alignDir_ * config::FWD_CREEP_PWM - corr);
    int16_t pwmR = static_cast<int16_t>(alignDir_ * config::FWD_CREEP_PWM + corr);
    auto clampDir = [&](int16_t v) {
        if (alignDir_ > 0) return v < config::MIN_PWM ? static_cast<int16_t>(config::MIN_PWM) : (v > 255 ? static_cast<int16_t>(255) : v);
        return v > -config::MIN_PWM ? static_cast<int16_t>(-config::MIN_PWM) : (v < -255 ? static_cast<int16_t>(-255) : v);
    };
    motor.setPwm(clampDir(pwmL), clampDir(pwmR));
    return status_;
}

PrimitiveStatus PrimitiveController::updateFwd(IMotor &motor, IRange &range, IImu &imu, uint32_t nowMs) {
    const uint8_t cells = (currentCmd_.param >= 1) ? currentCmd_.param : 1;
    if (fwdPhase_ != 0) return updateAlign(motor, range, imu, nowMs, cells);

    // 1. Front range: median-of-3 filter (noise/dropout robust)
    int16_t rawFrontMm = 0;
    bool rawValid = false;
    range.getFrontSonar(rawFrontMm, rawValid);
    // After a blind pause the median history holds OLD values: drop them on the first fresh sample so the
    // restart decision (and any obstacle check) is made on fresh data only.
    if (blindPaused_ && !blindFlushed_ && rawValid && rawFrontMm > 0) {
        frontHistN_ = 0;
        frontFiltValid_ = false;
        blindFlushed_ = true;
    }
    pushFront(rawFrontMm, rawValid, nowMs);
    // Anchor refinement (safety-review F2): average the fresh samples that arrive before the
    // robot can first move (measured 120-250 ms to first motion; window 130 ms), so the anchor
    // carries the same noise statistic as the median filter it is compared against instead of
    // one raw sample. Works with or without a valid reading at t=0; an average that falls
    // outside the offset window un-anchors (the reading was not a plausible destination wall
    // after all - v6 assumed-position rules apply).
    if (!anchorRefined_) {
        const uint32_t elapsedAnchorMs = nowMs - startTimeMs_;
        // C2 hardening: if every sample inside the normal window was dropped (25% dropout
        // can eat both the t=0 and the t=120 sample), keep waiting for the FIRST fresh
        // sample while the travel model proves the robot cannot have moved yet
        // (travelLoMm_ == 0 until FWD_STARTUP_LAG_MS after the command), capped at
        // FWD_ANCHOR_MAX_WAIT_MS. A sample taken past first motion would read short and
        // bias the anchor (measured: cause-8 end-check misses with late-sample anchors),
        // so the gate is provably-pre-motion, not a fixed time guess.
        const bool windowOpen = (elapsedAnchorMs < config::FWD_ANCHOR_SAMPLE_WINDOW_MS ||
                                 (anchorN_ == 0 && travelLoMm_ <= 0.0f)) &&
                                elapsedAnchorMs < config::FWD_ANCHOR_MAX_WAIT_MS;
        if (windowOpen) {
            const uint32_t gen = range.getFrontSampleGeneration();
            const bool fresh = (gen != 0) ? (gen != anchorLastGen_)
                                          : (nowMs - anchorLastSampleMs_ >= config::FRONT_SENSE_PERIOD_MS);
            if (rawValid && rawFrontMm > 0 && fresh && anchorN_ < 3) {
                anchorBuf_[anchorN_++] = rawFrontMm;
                anchorLastGen_ = gen;
                anchorLastSampleMs_ = nowMs;
            }
        } else {
            if (anchorN_ >= 1) {
                int32_t sum = 0;
                for (uint8_t i = 0; i < anchorN_; ++i) sum += anchorBuf_[i];
                const int16_t refined = static_cast<int16_t>(sum / anchorN_);
                const int diff = refined - (static_cast<int>(config::FRONT_STOP_MM) +
                                            static_cast<int>(cells) * config::CELL_LENGTH_MM);
                fwdStartFrontMm_ = (diff >= -config::FWD_START_OFFSET_WINDOW_MM &&
                                    diff <=  config::FWD_START_OFFSET_WINDOW_MM) ? refined : 0;
            }
            anchorRefined_ = true;
        }
    }
    const bool valid = frontFiltValid_;
    const int16_t frontMm = frontFiltMm_;
    if (blindPaused_) {   // the time model and the timeout stand still while waiting for the front sonar
        const uint32_t pausedDt = nowMs - lastTickMs_;
        startTimeMs_ += pausedDt;
        deadlineMs_ += pausedDt;
    }
    const uint32_t elapsedMs = nowMs - startTimeMs_;
    // Use the MEASURED start front distance when available (offset-start fix);
    // fall back to the assumed centred position when the front was open at the start.
    const int expectedStartMm = fwdStartFrontMm_ > 0
        ? static_cast<int>(fwdStartFrontMm_)
        : static_cast<int>(config::FRONT_STOP_MM) + cells * config::CELL_LENGTH_MM;

    // Distance-travelled BOUNDS for the safety checks (the robot sits still for ~150 ms at start and after a pause).
    {
        const uint32_t dtMs = nowMs - lastTickMs_;   // a stalled control loop still moved the robot
        const float speed = blindPaused_ ? 0.0f :
                            config::CRUISE_SPEED_MM_S * (static_cast<float>(config::CELL_MS) / static_cast<float>(cellMs_));
        const uint32_t sinceMoveMs = nowMs - moveStartMs_;
        if (sinceMoveMs > config::FWD_STARTUP_MIN_LAG_MS) {
            const uint32_t hiMovingMs = sinceMoveMs - config::FWD_STARTUP_MIN_LAG_MS;
            travelHiMm_ += speed * (hiMovingMs < dtMs ? hiMovingMs : dtMs) / 1000.0f;
        }
        if (sinceMoveMs > config::FWD_STARTUP_LAG_MS) {
            const uint32_t movingMs = sinceMoveMs - config::FWD_STARTUP_LAG_MS;
            travelLoMm_ += speed * (movingMs < dtMs ? movingMs : dtMs) / 1000.0f;
        }
        lastTickMs_ = nowMs;
    }
    // Dead-reckon over missing samples: while the raw front reading is invalid the held value ages by the distance driven.
    const uint32_t ageMs = nowMs - frontLastValidMs_;
    const uint32_t staleAgeMs = (blindPaused_ && ageMs > blindPauseAgeMs_) ? blindPauseAgeMs_ : ageMs;
    const int staleMm = static_cast<int>((static_cast<uint64_t>(config::CRUISE_SPEED_MM_S) * staleAgeMs) / 1000);
    const int frontEstMm = frontMm - staleMm;

    // Front blindness: a wall/obstacle WAS in view and the raw reading has been invalid too long -> stop and wait.
    bool blindNow = false;
    if (frontSeenValid_ && frontHistN_ > 0) {
        const uint32_t blindMs = nowMs - frontLastValidMs_;
        const uint32_t speedMmS = config::CRUISE_SPEED_MM_S;
        const uint32_t budgetMm = (config::FWD_BLIND_STOP_MS * config::CRUISE_SPEED_MM_S) / 1000;
        const int lastEstMm = frontFiltMm_ - static_cast<int>((speedMmS * staleAgeMs) / 1000);
        // One tier: braking after a blind stretch is the same whether the wall is near or far (a hidden obstacle can be anywhere).
        uint32_t limitMs = 0;
        if (lastEstMm <= config::FWD_BLIND_FAR_MM) limitMs = (budgetMm * 1000) / speedMmS;
        blindNow = limitMs > 0 && blindMs > limitMs;
        if (blindNow && !blindPaused_) { blindPaused_ = true; blindPauseStartMs_ = nowMs; blindPauseAgeMs_ = ageMs; blindFlushed_ = false; motor.stop();
            travelLoMm_ += config::FWD_BRAKE_COAST_MIN_MM;   // the robot coasts after the cut: measured 16-33 mm
            travelHiMm_ += config::FWD_BRAKE_COAST_CRUISE_MM; }
        if (blindNow && nowMs - blindPauseStartMs_ > config::FWD_BLIND_FAIL_MS) {
            FWD_TRACE("TRACE FAIL7 t=%u\n",(unsigned)elapsedMs);
            blockCause_ = 7;
            motor.stop();
            status_ = PrimitiveStatus::FAILED;
            failReason_ = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
            return status_;
        }
    }

    // Safety 1: the end wall of the destination cell can never read closer than FRONT_STOP + remaining distance.
    // front + travelLow is the lowest wall position; below the end wall by more than the tolerance = obstacle.
    const int hiMm = static_cast<int>(travelHiMm_);
    const int loMm = static_cast<int>(travelLoMm_);
    const int obstacleTolMm = config::FWD_OBSTACLE_TOL_MM + hiMm / config::FWD_OBSTACLE_SPEED_ERR_DIV;
    // Safety-review F2: while an anchor is active the 'end wall reads too short' invariant only
    // ARMS once this much lower-bound travel has accrued. Every measured false block of a
    // legitimate offset start fires in the first moments (anchor sample vs filter noise at
    // travel 0-21 mm, all of them before the robot has meaningfully moved); a static obstacle
    // inside the window is already excluded by the start gates + anchor consistency and the
    // end-of-move travel check, and an obstacle APPEARING mid-move re-arms this invariant with
    // the full tolerance as soon as the robot has rolled. The hard braking floor below is
    // untouched at all travels.
    // C2: the invariant also waits until the anchor question is SETTLED (anchorRefined_):
    // during the extended no-anchor sampling window the start reference is unknown, and
    // assuming-position rules firing there were the reviewer's seed-1704 class false trip.
    // The arm-travel grace is SYMMETRIC for anchored and unanchored starts (all-samples-
    // dropped starts keep the v6 rules, but only after 60 mm of roll, when the anchor/
    // filter noise disagreement is dead). Obstacles inside 0-60 mm of travel remain
    // covered by the start gates and the hard braking floor below; the sudden-obstacle
    // tests place appearances beyond that band.
    const bool anchoredStartArmed = anchorRefined_ && loMm > config::FWD_ANCHOR_ARM_TRAVEL_MM;
    const bool nearForInvariant = valid && frontMm > 0 && frontMm <= config::FWD_SUDDEN_OBSTACLE_MAX_MM &&
                                  anchoredStartArmed;
    // Persistence: a single noisy sample (sigma 20 mm) must not end the move; real obstacles persist.
    // The filtered reading lags the truth by ~100 ms of travel (sonar period + median hold): compensate it.
    const int lagCompMm = (blindPaused_ && blindFlushed_) ? 0 : config::FWD_FILTER_LAG_MM;   // a fresh reading after a pause is not aged
    if (nearForInvariant && frontMm - lagCompMm + loMm < expectedStartMm - obstacleTolMm) {
        if (shortSinceMs_ == 0) shortSinceMs_ = nowMs;
    } else {
        shortSinceMs_ = 0;
    }
    // The first fresh reading after a blind pause is judged at once: the robot must not restart on a doubtful reading.
    const bool judgeNow = blindPaused_ && blindFlushed_ && shortSinceMs_ != 0;
    if (shortSinceMs_ != 0 && (judgeNow || nowMs - shortSinceMs_ >= config::FWD_OBSTACLE_CONFIRM_MS)) {
        FWD_TRACE("TRACE FAIL4 t=%u front=%d lo=%d hi=%d exp=%d tol=%d\n",(unsigned)elapsedMs,frontMm,loMm,hiMm,expectedStartMm,obstacleTolMm);
        blockCause_ = 4;
        motor.stop();
        status_ = PrimitiveStatus::FAILED;
        failReason_ = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
        return status_;
    }
    // Safety 2: HARD FLOOR. A valid front median below coast + sonar latency travel + margin ends the cruise at once.
    // It continues into the align phase only if the reading matches the expected end wall within the tolerance
    // (implied wall position front + best-estimate travel); otherwise it is an obstacle.
    if (valid && frontMm > 0 && frontEstMm < config::FWD_FLOOR_CRUISE_MM) {
        FWD_TRACE("TRACE floor t=%u front=%d est=%d hi=%d lo=%d\n",(unsigned)elapsedMs,frontMm,frontEstMm,hiMm,loMm);
        motor.stop();
        const int midMm = (hiMm + loMm) / 2;
        const int uncMm = (hiMm - loMm) / 2 + hiMm / config::FWD_OBSTACLE_SPEED_ERR_DIV;
        const int impliedErr = frontEstMm + midMm - expectedStartMm;
        if (impliedErr <= config::FWD_OBSTACLE_TOL_MM + uncMm && impliedErr >= -(config::FWD_OBSTACLE_TOL_MM + uncMm)) {
            blindPaused_ = false;
            fwdPhase_ = 1;
            phaseStartMs_ = nowMs;
            return status_;
        }
        FWD_TRACE("TRACE FAIL6 t=%u front=%d est=%d implied=%d tol=%d\n",(unsigned)elapsedMs,frontMm,frontEstMm,impliedErr,config::FWD_OBSTACLE_TOL_MM + uncMm);
        blockCause_ = 6;
        status_ = PrimitiveStatus::FAILED;
        failReason_ = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
        return status_;
    }

    // 2. Gyro heading-hold on the absolute cardinal (reference may be nudged by the side-wall parallelism estimate)
    const int16_t curHeading = imu.getHeadingCdeg();
    targetHeadingCdeg_ = cardinalHeading(fwdCardinalIdx_);
    const int16_t headingErr = wrapDegC(curHeading - targetHeadingCdeg_);

    // 3. Side sonar wall-centering, as a CASCADE (R1 + F1, design decision 2026-11-20): the lateral
    //    PD demands a HEADING OFFSET (positive = left, capped at SIDE_CENTER_MAX_YAW_CDEG) and the
    //    cardinal yaw-hold above tracks the shifted target. A positive offset (closer to the RIGHT wall)
    //    makes headingErr go negative -> headingCorr positive -> pwmR > pwmL -> yaw LEFT, away from the
    //    wall; the yaw-hold is the ONLY PWM source, so nothing fights it (the retired parallel PWM trim
    //    oscillated against it: tester measured diff +-10 PWM, 25 -> 9.7 mm after 0.9 cell).
    //    Modes: dual-wall e = dL - dR; single left wall e = 2*(dL - target); single right wall
    //    e = -2*(dR - target); open cell -> no offset. Guards (all kept): readings inside the acoustic
    //    deadband are invalid (not zero; negatives are garbage); a one-cycle step
    //    > SIDE_CENTER_DOORWAY_STEP_MM on either sonar is a doorway: the D term is frozen that tick;
    //    |headingErr vs the CARDINAL| > 8 deg hands full authority back to the cardinal hold.
    //    The offset only steers (equal and opposite wheel deltas via the yaw-hold), so net traction and
    //    the no-encoder longitudinal time model are preserved.
    int16_t leftMm = 0, rightMm = 0;
    bool leftValid = false, rightValid = false;
    range.getLeftSonar(leftMm, leftValid);
    range.getRightSonar(rightMm, rightValid);
    if (leftValid && leftMm < config::SIDE_CENTER_DEADBAND_MM) leftValid = false;   // ringdown zone; negatives are garbage
    if (rightValid && rightMm < config::SIDE_CENTER_DEADBAND_MM) rightValid = false;

    bool doorwayStep = false;
    if (leftValid && latLastLeftMm_ > 0 && abs(leftMm - latLastLeftMm_) > config::SIDE_CENTER_DOORWAY_STEP_MM) {
        doorwayStep = true;   // an opening appeared/passed on the left: fade out, do not jerk toward it
    }
    if (rightValid && latLastRightMm_ > 0 && abs(rightMm - latLastRightMm_) > config::SIDE_CENTER_DOORWAY_STEP_MM) {
        doorwayStep = true;
    }
    latLastLeftMm_ = leftValid ? leftMm : 0;
    latLastRightMm_ = rightValid ? rightMm : 0;

    int16_t latOffsetCdeg = 0;
    const bool leftInCorridor = leftValid && leftMm <= config::SIDE_CENTER_MAX_MM;
    const bool rightInCorridor = rightValid && rightMm <= config::SIDE_CENTER_MAX_MM;
    if (abs(headingErr) <= config::SIDE_CENTER_MAX_YAW_CDEG) {
        int16_t latErr = 0;
        bool hasLatErr = false;
        if (leftInCorridor && rightInCorridor) {
            latErr = leftMm - rightMm;                    // > 0: closer to the right wall -> demand yaw left
            hasLatErr = true;
        } else if (leftInCorridor) {
            latErr = static_cast<int16_t>(2 * (leftMm - config::SIDE_CENTER_TARGET_MM));
            hasLatErr = true;
        } else if (rightInCorridor) {
            latErr = static_cast<int16_t>(-2 * (rightMm - config::SIDE_CENTER_TARGET_MM));
            hasLatErr = true;
        }
        if (hasLatErr) {
            float dErrDt = 0.0f;
            const uint32_t dtMs = nowMs - latLastErrMs_;
            if (latLastErrValid_ && dtMs > 0 && dtMs < 100 && !doorwayStep) {
                dErrDt = (static_cast<float>(latErr - latLastErrMm_) * 1000.0f) / static_cast<float>(dtMs);
            }
            float offset = static_cast<float>(latErr) * config::SIDE_CENTER_KP_CDEG_PER_MM +
                           dErrDt * config::SIDE_CENTER_KD_CDEG_PER_MM_S;
            if (offset > static_cast<float>(config::SIDE_CENTER_MAX_YAW_CDEG)) offset = config::SIDE_CENTER_MAX_YAW_CDEG;
            if (offset < -static_cast<float>(config::SIDE_CENTER_MAX_YAW_CDEG)) offset = -static_cast<float>(config::SIDE_CENTER_MAX_YAW_CDEG);
            latOffsetCdeg = static_cast<int16_t>(offset);   // positive offset = yaw LEFT (away from the nearer wall)
            latLastErrMm_ = latErr;
            latLastErrMs_ = nowMs;
            latLastErrValid_ = true;
        } else {
            latLastErrValid_ = false;   // open cell / both sides dropped out: no lateral statement
        }
    } else {
        latLastErrValid_ = false;       // heading error vs the cardinal > 8 deg: the cardinal hold has full authority
    }
    // The yaw-hold (unchanged gain) now tracks the lateral-shifted target; updateWallYaw keeps
    // estimating wall parallelism against the CARDINAL error, as before.
    const int16_t lateralTargetCdeg = wrapDegC(static_cast<int32_t>(targetHeadingCdeg_) + latOffsetCdeg);
    const int16_t latHoldErr = wrapDegC(curHeading - lateralTargetCdeg);
    const int16_t headingCorr = static_cast<int16_t>(-latHoldErr * config::FWD_HEADING_KP_PWM_PER_CDEG);
    updateWallYaw(range, headingErr, nowMs, false);
    int16_t pwmL = config::CRUISE_PWM - headingCorr;
    int16_t pwmR = config::CRUISE_PWM + headingCorr;
    if (pwmL > 255) pwmL = 255;
    if (pwmL < config::MIN_PWM) pwmL = config::MIN_PWM;
    if (pwmR > 255) pwmR = 255;
    if (pwmR < config::MIN_PWM) pwmR = config::MIN_PWM;
    if (blindPaused_) {
        if (blindNow) {
            motor.stop();                     // still blind: stay stopped
            return status_;
        }
        blindPaused_ = false;                 // a valid reading passed every rule above: resume from rest
        moveStartMs_ = nowMs;
    }
    motor.setPwm(pwmL, pwmR);

    // 4. End of the cruise: time model (no-encoder) or encoder ticks. Then align on the front wall.
    bool cruiseDone = false;
    if (encoderMode_) {
        int32_t curL, curR;
        motor.getTicks(curL, curR);
        netTicksTraveled_ = ((curL - startTicksL_) + (curR - startTicksR_)) / 2;
        cruiseDone = netTicksTraveled_ >= targetTicks_;
    } else {
        netTicksTraveled_ = (elapsedMs * config::TICKS_PER_CELL) / cellMs_;
        cruiseDone = elapsedMs >= static_cast<uint32_t>(cells) * cellMs_;
    }
    if (cruiseDone) {
        FWD_TRACE("TRACE cruiseDone t=%u hi=%d lo=%d\n",(unsigned)elapsedMs,hiMm,loMm);
        motor.stop();
        fwdPhase_ = 1;
        phaseStartMs_ = nowMs;
    }
    return status_;
}

// Post-turn re-centre: a closed-loop front-align to the nearest canonical wall position after
// a turn. Phases: 0=settle, 1=measure (median re-decide), 2=creep (bounded), 3=settle after a
// move then re-measure once (safety-review F3), 4=final settle -> COMPLETED.
// Bounds: every creep's on-time is computed from a worst-case speed model (the heading-hold
// correction is clamped and the MIN_PWM floor lifts the slow wheel, so the naive on-time
// overshot by up to +61% - measured 193 mm for a 120 mm command); the total travel, measured
// rest-to-rest from the front readings, is hard-capped at RECENTER_MAX_MOVE_MM; reverse moves
// are capped at RECENTER_REVERSE_MAX_MM (no rear sensor, safety-review F5); the measured median
// must itself be a usable reading (safety-review F4).
PrimitiveStatus PrimitiveController::updateRecentre(IMotor &motor, IRange &range, IImu &imu, uint32_t nowMs) {
    const uint32_t inPhase = nowMs - recentrePhaseStartMs_;
    auto finishRecentre = [&]() {
        recentreActive_ = false;
        status_ = PrimitiveStatus::COMPLETED;
        if (recentreMovedRevMm_ > 0) {
            netTicksTraveled_ = recentreMovedRevMm_;
        }
        return status_;
    };

    if (recentrePhase_ == 0) {  // settle
        motor.stop();
        if (inPhase >= config::FWD_ALIGN_SETTLE_MS) {
            recentrePhase_ = 1;
            recentrePhaseStartMs_ = nowMs;
            recentreSampleN_ = 0;
            recentreDiscard_ = config::FWD_ALIGN_DISCARD_SAMPLES;
            recentreLastGen_ = range.getFrontSampleGeneration();
            recentreLastSampleMs_ = nowMs;
        }
        return status_;
    }

    if (recentrePhase_ == 1) {  // measure + decide
        motor.stop();
        int16_t mm = 0; bool valid = false;
        range.getFrontSonar(mm, valid);
        if (valid && mm > 0) {
            noteFrontValid(mm, nowMs);
            const uint32_t gen = range.getFrontSampleGeneration();
            const bool fresh = (gen != 0) ? (gen != recentreLastGen_)
                                          : (nowMs - recentreLastSampleMs_ >= config::FRONT_SENSE_PERIOD_MS);
            if (fresh && recentreDiscard_ > 0) {
                --recentreDiscard_;
                recentreLastGen_ = gen;
                recentreLastSampleMs_ = nowMs;
            } else if (fresh && recentreSampleN_ < 8) {
                recentreSamples_[recentreSampleN_++] = mm;
                recentreLastGen_ = gen;
                recentreLastSampleMs_ = nowMs;
            }
        }
        // The second pass only needs enough samples to re-decide (it re-measures a known wall).
        const uint32_t measTimeoutMs = recentreSteps_ == 0 ? 2000u : config::RECENTER_REMEAS_TIMEOUT_MS;
        if (inPhase >= 1000 && recentreSampleN_ == 0) {
            // No valid reading after 1 second: skip recentre
            return finishRecentre();
        }
        if (inPhase >= measTimeoutMs && recentreSampleN_ < 3) {
            // Readings trickle too slowly to ever reach a decision: skip (stall guard).
            return finishRecentre();
        }
        if (recentreSampleN_ >= 5 || (inPhase >= measTimeoutMs && recentreSampleN_ >= 3)) {
            // Sort and take median
            int16_t tmp[8];
            for (uint8_t i = 0; i < recentreSampleN_; ++i) tmp[i] = recentreSamples_[i];
            for (uint8_t i = 1; i < recentreSampleN_; ++i) {
                int16_t v = tmp[i]; int j = i - 1;
                while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; --j; }
                tmp[j + 1] = v;
            }
            const int measured = tmp[recentreSampleN_ / 2];
            const bool wide = recentreWide_;
            if (wide && (tmp[recentreSampleN_ - 1] - tmp[0]) > config::RECENTER_WIDE_SPREAD_MAX_MM) {
                // A brain-requested re-centre trusts the front echo as a fore-aft ruler only when the samples agree
                // (a fan-edge graze or a moving obstacle flickers): no stable ruler, no motion.
                return finishRecentre();
            }
            if (wide && recentreSteps_ > 0) {
                // Verify the previous creep: the reading must have moved the RIGHT WAY by a real amount.
                // R4 (2026-11-20 replay RCA, A2): the old >= 40%-of-command gate ended the re-centre after
                // ONE creep whenever the creep undershot the worst-case on-time model (measured: robot moved
                // 63.5 mm of an 80 mm command but the echo under-reported +23 mm), leaving +154 mm offsets
                // ~130 mm off after two attempts. An undershoot in the right direction is now PROOF the
                // lattice hypothesis holds: the next step re-measures and commands the REMAINING offset
                // (steps <= RECENTER_WIDE_MAX_STEPS, charged budget <= RECENTER_WIDE_MAX_MOVE_MM still cap
                // the total). Only a wrong-sign or near-zero delta (nothing verifiably moved) ends here.
                const int delta = measured - recentreLastMeasMm_;                 // > 0: reading grew = moved away
                const int expectDelta = recentreDir_ > 0 ? -recentrePendingMm_ : recentrePendingMm_;
                if (delta * expectDelta <= 0 || abs(delta) < config::RECENTER_WIDE_VERIFY_MIN_MM) {
                    return finishRecentre();
                }
            }
            const int maxMoveMm = wide ? config::RECENTER_WIDE_MAX_MOVE_MM : config::RECENTER_MAX_MOVE_MM;
            const int maxRevMm = wide ? config::RECENTER_WIDE_REVERSE_MAX_MM : config::RECENTER_REVERSE_MAX_MM;
            // Re-decide on the median: the gate used one raw sample, which may have picked
            // the wrong canonical, sat in the ambiguous band, or been a garbage reading
            // (safety-review F4: enforce the usable-reading bounds here too).
            if (measured < config::RECENTER_MIN_FRONT_MM || measured > config::RECENTER_MAX_FRONT_MM) {
                return finishRecentre();
            }
            const int targetCanon = config::FWD_ALIGN_TARGET_MM;
            int nearestCanon = targetCanon;
            int bestDist = abs(measured - targetCanon);
            for (int k = 1; k <= 2; ++k) {
                int cand = targetCanon + k * config::CELL_LENGTH_MM;
                int d = abs(measured - cand);
                if (d < bestDist) { bestDist = d; nearestCanon = cand; }
            }
            int fromBoundary = abs((measured - targetCanon) % config::CELL_LENGTH_MM);
            if (fromBoundary > config::CELL_LENGTH_MM / 2) fromBoundary = config::CELL_LENGTH_MM - fromBoundary;
            const int toBoundary = abs(config::CELL_LENGTH_MM / 2 - fromBoundary);
            const int err = measured - nearestCanon;
            FWD_TRACE("TRACE recentreDecide t=%u n=%d meas=%d canon=%d err=%d steps=%d moved=%d rev=%d\n",
                      (unsigned)(nowMs - startTimeMs_), recentreSampleN_, measured, nearestCanon, err,
                      recentreSteps_, recentreMovedMm_, recentreMovedRevMm_);
            if (abs(err) <= config::RECENTER_TOL_MM ||
                (!wide && toBoundary < config::RECENTER_AMBIGUOUS_BAND_MM) ||   // wide: the fold is the whole point
                abs(err) > maxMoveMm ||
                (err < 0 && -err > maxRevMm) ||                                 // F5: blind reverse bound
                (wide && recentreSteps_ >= recentreMaxSteps_)) {
                return finishRecentre();
            }
            // Closed-loop budget (F3/F5): commanded distance is CHARGED to the budget the
            // moment a creep starts, and only overshoot vs the next at-rest measurement can
            // add to it (never refunded - a frozen/lying front reading must not re-open the
            // caps). The hard caps therefore hold for honest sensors AND pathological ones.
            if (recentreSteps_ > 0) {
                const int movedMeas = abs(measured - recentreLastMeasMm_);
                if (movedMeas > recentrePendingMm_) {
                    const int over = movedMeas - recentrePendingMm_;
                    recentreMovedMm_ = static_cast<int16_t>(recentreMovedMm_ + over);
                    if (measured > recentreLastMeasMm_) {
                        // reading grew = robot moved away from the wall = reverse overshoot
                        recentreMovedRevMm_ = static_cast<int16_t>(recentreMovedRevMm_ + over);
                    }
                }
            }
            recentreLastMeasMm_ = static_cast<int16_t>(measured);
            int budget = maxMoveMm - recentreMovedMm_;
            if (err < 0) {
                const int revBudget = maxRevMm - recentreMovedRevMm_;
                if (revBudget < budget) budget = revBudget;
            }
            int intended = abs(err);
            if (intended > budget) intended = budget;
            if (wide && intended > recentreStepCapMm_) intended = recentreStepCapMm_;
            if (intended < 20) {
                // Nothing useful left inside the caps: accept the residual (the FWD anchor
                // absorbs offsets of this size) rather than creep for pocket change.
                FWD_TRACE("TRACE recentreStop t=%u budget=%d err=%d\n", (unsigned)(nowMs - startTimeMs_), budget, err);
                return finishRecentre();
            }
            recentreTargetMm_ = static_cast<int16_t>(nearestCanon);
            recentreDir_ = err > 0 ? 1 : -1;   // reading too large = too far from the wall = forward
            recentreIntendedMm_ = static_cast<int16_t>(intended);
            recentrePendingMm_ = static_cast<int16_t>(intended);
            recentreMovedMm_ = static_cast<int16_t>(recentreMovedMm_ + intended);
            if (recentreDir_ < 0) recentreMovedRevMm_ = static_cast<int16_t>(recentreMovedRevMm_ + intended);
            ++recentreSteps_;
            // On-time from the WORST-CASE creep speed: the heading-hold correction is clamped
            // during the creep (below), so the floor-lifted mean PWM cannot outrun this model,
            // and the physical move stays inside its commanded distance (hard cap).
            const float speedScale = static_cast<float>(config::CELL_MS) / static_cast<float>(cellMs_);
            const float modeledSpeedMmS = config::FWD_CREEP_SPEED_MM_S * speedScale * config::RECENTER_SPEED_MODEL_FACTOR;
            int moving = intended > config::FWD_ALIGN_COAST_MM ? intended - config::FWD_ALIGN_COAST_MM : 0;
            recentreMoveMs_ = config::FWD_ALIGN_LAG_MS + static_cast<uint32_t>((moving * 1000.0f) / modeledSpeedMmS);
            if (recentreMoveMs_ > 1500) recentreMoveMs_ = 1500;
            FWD_TRACE("TRACE recentreCreep t=%u step=%d dir=%d intended=%d onMs=%u\n",
                      (unsigned)(nowMs - startTimeMs_), recentreSteps_, recentreDir_, intended, (unsigned)recentreMoveMs_);
            recentrePhase_ = 2;
            recentrePhaseStartMs_ = nowMs;
        }
        return status_;
    }

    if (recentrePhase_ == 2) {  // creep (bounded: on-time from the worst-case speed model)
        if (nowMs - recentrePhaseStartMs_ >= recentreMoveMs_) {
            motor.stop();
            recentrePhase_ = 3;
            recentrePhaseStartMs_ = nowMs;
            return status_;
        }
        int16_t corr = headingHoldCorr(imu);
        if (corr > config::RECENTER_CORR_MAX_PWM) corr = config::RECENTER_CORR_MAX_PWM;
        if (corr < -config::RECENTER_CORR_MAX_PWM) corr = -config::RECENTER_CORR_MAX_PWM;
        int16_t pwmL = static_cast<int16_t>(recentreDir_ * config::FWD_CREEP_PWM - corr);
        int16_t pwmR = static_cast<int16_t>(recentreDir_ * config::FWD_CREEP_PWM + corr);
        auto clampDir = [&](int16_t v) {
            if (recentreDir_ > 0) return v < config::MIN_PWM ? static_cast<int16_t>(config::MIN_PWM) : (v > 255 ? static_cast<int16_t>(255) : v);
            return v > -config::MIN_PWM ? static_cast<int16_t>(-config::MIN_PWM) : (v < -255 ? static_cast<int16_t>(-255) : v);
        };
        motor.setPwm(clampDir(pwmL), clampDir(pwmR));
        return status_;
    }

    if (recentrePhase_ == 3) {  // settle after the move, then re-measure once (closed loop)
        motor.stop();
        if (inPhase >= config::FWD_ALIGN_FINAL_SETTLE_MS) {
            int16_t m = 0; bool v = false;
            range.getFrontSonar(m, v);
            if (!recentreWide_ && v && m >= config::RECENTER_MIN_FRONT_MM) {
                return finishRecentre();
            }
            if (recentreSteps_ >= (recentreWide_ ? recentreMaxSteps_ : config::RECENTER_MAX_STEPS)) {
                recentrePhase_ = 4;
            } else {
                recentrePhase_ = 1;   // second pass: re-measure and correct once
            }
            recentrePhaseStartMs_ = nowMs;
            recentreSampleN_ = 0;
            recentreDiscard_ = config::FWD_ALIGN_DISCARD_SAMPLES;
            recentreLastGen_ = range.getFrontSampleGeneration();
            recentreLastSampleMs_ = nowMs;
        }
        return status_;
    }

    if (recentrePhase_ == 4) {  // final settle
        motor.stop();
        if (inPhase >= config::FWD_ALIGN_FINAL_SETTLE_MS) {
            return finishRecentre();
        }
        return status_;
    }

    // Should not reach here
    return finishRecentre();
}

PrimitiveStatus PrimitiveController::update(IMotor &motor,
                                            IRange &range,
                                            IImu &imu,
                                            uint32_t nowMs) {
    if (status_ != PrimitiveStatus::RUNNING) {
        return status_;
    }

    // Check timeout deadline
    if (nowMs >= deadlineMs_) {
        motor.stop();
        if (currentCmd_.primitive_type != static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL)) {
            finalTurnErrorCdeg_ = wrapDegC(targetHeadingCdeg_ - imu.getHeadingCdeg());
        }
        status_ = PrimitiveStatus::FAILED;
        failReason_ = proto::PrimitiveFailReason::TIMEOUT;
        return status_;
    }

    switch (currentCmd_.primitive_type) {
        case static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL):
            return updateFwd(motor, range, imu, nowMs);

        case static_cast<uint8_t>(proto::PrimitiveType::RECENTRE):
            return updateRecentre(motor, range, imu, nowMs);

        case static_cast<uint8_t>(proto::PrimitiveType::TURN_L90):
        case static_cast<uint8_t>(proto::PrimitiveType::TURN_R90):
        case static_cast<uint8_t>(proto::PrimitiveType::TURN_180): {
            const int16_t curHeading = imu.getHeadingCdeg();
            const int16_t headingErr = wrapDegC(targetHeadingCdeg_ - curHeading);
            const bool inBand = abs(headingErr) <= config::TURN_TOLERANCE_CDEG;

            // Settle with motors off, then judge the final error.
            if (recentreActive_) {
                // Post-turn re-centre in progress
                return updateRecentre(motor, range, imu, nowMs);
            }
            if (turnSettling_) {
                motor.stop();
                if (nowMs - turnSettleStartMs_ < config::TURN_SETTLE_MS) break;
                finalTurnErrorCdeg_ = headingErr;
                if (inBand) {
                    // Turn heading is good. Check if a post-turn re-centre is needed.
                    // This first raw reading only GATES the attempt (wall plausible, not
                    // ambiguous, error recoverable); updateRecentre re-measures at rest
                    // and re-decides on its own median before any wheel turns.
                    int16_t fMm = 0;
                    bool fValid = false;
                    range.getFrontSonar(fMm, fValid);
                    // Batch-6 RCA P6: the HAL front value is a median-of-3 of VALID samples, so right after the pivot it can
                    // still be a pre-contact value (47 mm) while the nose already touches the wall (the nose scrubs 20-35 mm
                    // toward it in the last 0.5 s of a turn). A VALID reading is only trusted once TURN_GATE_MIN_FRESH_SAMPLES
                    // distinct samples arrived after the motors stopped; an INVALID latest sample is evidence at once. Bounded
                    // by TURN_GATE_FRESH_MAX_MS, then the existing decision runs on what there is.
                    const uint32_t gateGen = range.getFrontSampleGeneration();
                    if (fValid && gateGen != 0 &&
                        static_cast<uint32_t>(gateGen - turnSettleStartGen_) < config::TURN_GATE_MIN_FRESH_SAMPLES &&
                        nowMs - turnSettleStartMs_ < config::TURN_GATE_FRESH_MAX_MS) {
                        break;      // motors stay off; look again next tick
                    }
                    if (fValid && fMm > 0) noteFrontValid(fMm, nowMs);
                    const uint32_t fGen = range.getFrontSampleGeneration();
                    const uint32_t fTsMs = range.getFrontSampleTimestampMs();
                    const bool fFreshByGen = (fGen != 0) ? (fGen != turnStartFrontGen_)
                                                         : (fTsMs >= startTimeMs_ && fTsMs > 0);
                    // Batch-7 RCA P-C: invalid samples never bump the generation (a blind -> blind turn would never be
                    // "fresh" and never back off). An INVALID latest sample that persisted two sonar periods after the
                    // motors stopped is post-pivot evidence on its own; a valid reading still needs a new generation.
                    if (!fValid && !fFreshByGen && (nowMs - turnSettleStartMs_) < config::TURN_GATE_INVALID_PERSIST_MS) {
                        break;      // an invalid sample may still be pre-pivot: wait (bounded, 2 sonar periods) before judging it
                    }
                    const bool fFresh = fFreshByGen ||
                        (!fValid && (nowMs - turnSettleStartMs_) >= config::TURN_GATE_INVALID_PERSIST_MS);
                    if (fValid && fMm > config::RECENTER_MIN_FRONT_MM &&
                        fMm <= config::RECENTER_MAX_FRONT_MM) {
                        const int targetCanon = config::FWD_ALIGN_TARGET_MM;  // = FRONT_STOP - sonar bias
                        // Canonical centred readings are targetCanon + k*CELL_LENGTH (wall k cells ahead).
                        int nearestCanon = targetCanon;
                        int bestDist = abs(fMm - targetCanon);
                        for (int k = 1; k <= 2; ++k) {
                            int cand = targetCanon + k * config::CELL_LENGTH_MM;
                            int d = abs(fMm - cand);
                            if (d < bestDist) { bestDist = d; nearestCanon = cand; }
                        }
                        const int err = fMm - nearestCanon;
                        // Distance from the lattice of canonical positions, folded to [0, half cell]:
                        // near halfCell the robot straddles a cell boundary and the correct
                        // canonical is not decidable from the front alone: skip (design condition).
                        int fromBoundary = abs((fMm - targetCanon) % config::CELL_LENGTH_MM);
                        if (fromBoundary > config::CELL_LENGTH_MM / 2) fromBoundary = config::CELL_LENGTH_MM - fromBoundary;
                        const int toBoundary = abs(config::CELL_LENGTH_MM / 2 - fromBoundary);
                        if (abs(err) <= config::RECENTER_TOL_MM ||
                            toBoundary < config::RECENTER_AMBIGUOUS_BAND_MM ||
                            abs(err) > config::RECENTER_MAX_MOVE_MM ||
                            (err < 0 && -err > config::RECENTER_REVERSE_MAX_MM)) {  // F5: blind reverse bound
                            status_ = PrimitiveStatus::COMPLETED;
                            break;
                        }
                        // F7 guard: only start a re-centre if TURN + re-centre fit safely inside
                        // the brain's 15 s primitive-result wait. A turn that burned its whole
                        // stall budget (up to ~10 s) skips the re-centre instead of outliving it.
                        if ((nowMs - startTimeMs_) + config::RECENTER_MAX_MS + config::TURN_TIMEOUT_MARGIN_MS >
                            config::RECENTER_TOTAL_BUDGET_MS) {
                            status_ = PrimitiveStatus::COMPLETED;
                            break;
                        }
                        // Start recentre: settle -> measure -> creep. Extend the deadline so the
                        // re-centre can never fail the TURN itself with a false TIMEOUT
                        // (a TURN_90 budget is only ~5.5 s; the recentre needs up to ~7.5 s).
                        deadlineMs_ = nowMs + config::RECENTER_MAX_MS + config::TURN_TIMEOUT_MARGIN_MS;
                        recentreActive_ = true;
                        recentrePhase_ = 0;  // settle
                        recentrePhaseStartMs_ = nowMs;
                        recentreTargetMm_ = static_cast<int16_t>(nearestCanon);
                        recentreDir_ = err > 0 ? 1 : -1;  // positive = closer to wall = forward
                        recentreSampleN_ = 0;
                        recentreDiscard_ = config::FWD_ALIGN_DISCARD_SAMPLES;
                        recentreLastGen_ = range.getFrontSampleGeneration();
                        recentreLastSampleMs_ = nowMs;
                        // Hold heading for the recentre
                        fwdCardinalIdx_ = cardinalIndexOf(curHeading);
                        targetHeadingCdeg_ = cardinalHeading(fwdCardinalIdx_);
                        break;
                    } else if (fFresh && (!fValid || fMm <= config::RECENTER_MIN_FRONT_MM)) {
                        // Post-turn front is INVALID (no echo / blind) or in physical deadband (<= 30 mm).
                        // Review requirement (f): post-turn back-off triggers whenever the front is
                        // invalid/deadband regardless of sideNear/closeHist (covers hallway cells with open flanks),
                        // pulling the nose back by bounded creep (<= 40 mm, cap 80 mm) within the time budget.
                        if ((nowMs - startTimeMs_) + config::RECENTER_MAX_MS + config::TURN_TIMEOUT_MARGIN_MS <=
                            config::RECENTER_TOTAL_BUDGET_MS) {
                            deadlineMs_ = nowMs + config::RECENTER_MAX_MS + config::TURN_TIMEOUT_MARGIN_MS;
                            recentreActive_ = true;
                            recentrePhase_ = 2; // directly execute reverse creep probe
                            recentreTargetMm_ = config::FWD_ALIGN_TARGET_MM;
                            recentreDir_ = -1; // reverse
                            int intended = config::FWD_ALIGN_BACKOFF_MM; // 40 mm
                            if (intended > config::FWD_ALIGN_MAX_BACK_MM) intended = config::FWD_ALIGN_MAX_BACK_MM;
                            recentreIntendedMm_ = static_cast<int16_t>(intended);
                            recentrePendingMm_ = static_cast<int16_t>(intended);
                            recentreMovedMm_ = static_cast<int16_t>(intended);
                            recentreMovedRevMm_ = static_cast<int16_t>(intended);
                            recentreSteps_ = 1;
                            const float speedScale = static_cast<float>(config::CELL_MS) / static_cast<float>(cellMs_);
                            const float modeledSpeedMmS = config::FWD_CREEP_SPEED_MM_S * speedScale * config::RECENTER_SPEED_MODEL_FACTOR;
                            int moving = intended > config::FWD_ALIGN_COAST_MM ? intended - config::FWD_ALIGN_COAST_MM : 0;
                            recentreMoveMs_ = config::FWD_ALIGN_LAG_MS + static_cast<uint32_t>((moving * 1000.0f) / modeledSpeedMmS);
                            if (recentreMoveMs_ > 1500) recentreMoveMs_ = 1500;
                            recentrePhaseStartMs_ = nowMs;
                            fwdCardinalIdx_ = cardinalIndexOf(curHeading);
                            targetHeadingCdeg_ = cardinalHeading(fwdCardinalIdx_);
                            break;
                        }
                    }
                    status_ = PrimitiveStatus::COMPLETED;
                    break;
                }
                // Drifted out of band while coasting: resume driving.
                turnSettling_ = false;
                turnStallStartMs_ = nowMs;
                turnMovingStartMs_ = nowMs;
                turnBoostPwm_ = 0;
                turnIntegral_ = 0.0f;
                turnLastMs_ = nowMs;
            } else if (inBand) {
                motor.stop();
                turnSettling_ = true;
                turnSettleStartMs_ = nowMs;
                turnSettleStartGen_ = range.getFrontSampleGeneration();
                break;
            }

            const int dir = headingErr > 0 ? 1 : -1;
            const float gyro = imu.getGyroZ();
            const float rateToward = gyro * dir;

            // Stall detector: yaw rate ~0 outside the band for TURN_STALL_MS.
            if (abs(gyro) >= config::TURN_STALL_RATE_CDEG_S) {
                turnStallStartMs_ = nowMs;
                if (nowMs - turnMovingStartMs_ >= config::TURN_STALL_MS) {
                    // Turning again: relax the boost so it cannot cause overshoot.
                    turnMovingStartMs_ = nowMs;
                    turnBoostPwm_ -= config::TURN_STALL_STEP_PWM;
                    if (turnBoostPwm_ < 0) turnBoostPwm_ = 0;
                }
            } else {
                turnMovingStartMs_ = nowMs;
                if (nowMs - turnStallStartMs_ >= config::TURN_STALL_MS) {
                    turnStallStartMs_ = nowMs;
                    turnBoostPwm_ += config::TURN_STALL_STEP_PWM;
                }
            }
            const int16_t maxBoost = config::TURN_PWM - config::TURN_PWM_BREAKAWAY;
            if (turnBoostPwm_ > maxBoost) turnBoostPwm_ = maxBoost;

            // Cascade: heading error -> gyro-rate target (>= creep rate) -> PWM
            // along the error direction = floor + P + I on the rate error.
            float targetRate = fabsf(static_cast<float>(headingErr)) * config::TURN_HEADING_KP_RATE_PER_CDEG;
            if (targetRate < config::TURN_MIN_RATE_CDEG_S) targetRate = config::TURN_MIN_RATE_CDEG_S;
            if (targetRate > config::TURN_MAX_RATE_CDEG_S) targetRate = config::TURN_MAX_RATE_CDEG_S;
            const float rateError = targetRate - rateToward;

            const float dtS = static_cast<float>(nowMs - turnLastMs_) * 0.001f;
            turnLastMs_ = nowMs;
            const float maxIntegral = static_cast<float>(config::TURN_PWM - config::TURN_PWM_FLOOR);
            turnIntegral_ += rateError * config::TURN_RATE_KI_PWM_PER_CDEG_S_S * dtS;
            if (turnIntegral_ > maxIntegral) turnIntegral_ = maxIntegral;
            if (turnIntegral_ < 0.0f) turnIntegral_ = 0.0f;

            const bool atRest = fabsf(gyro) < config::TURN_STALL_RATE_CDEG_S;
            const int16_t floorPwm = static_cast<int16_t>(
                (atRest ? config::TURN_PWM_BREAKAWAY : config::TURN_PWM_FLOOR) + turnBoostPwm_);

            float driveF = floorPwm + rateError * config::TURN_RATE_KP_PWM_PER_CDEG_S + turnIntegral_;
            if (driveF > config::TURN_PWM) driveF = config::TURN_PWM;
            int16_t drive; // signed along the error direction; negative = bounded brake
            if (driveF >= 0.0f) {
                drive = static_cast<int16_t>(driveF);
                if (drive < floorPwm) drive = floorPwm; // floor: never idle outside the band
            } else {
                // Over-speed toward the target: reverse torque, bounded.
                if (driveF < -config::TURN_BRAKE_PWM_MAX) driveF = -config::TURN_BRAKE_PWM_MAX;
                drive = static_cast<int16_t>(driveF);
            }

            const int16_t turnPwm = static_cast<int16_t>(drive * dir);
            // Positive yaw is left pivot: left side reverse, right forward.
            motor.setPwm(-turnPwm, turnPwm);
            break;
        }

        default:
            motor.stop();
            status_ = PrimitiveStatus::COMPLETED;
            break;
    }

    return status_;
}

} // namespace core
} // namespace echomaze
