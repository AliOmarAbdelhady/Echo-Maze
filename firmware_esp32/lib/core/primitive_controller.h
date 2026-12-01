#ifndef ECHOMAZE_CORE_PRIMITIVE_CONTROLLER_H
#define ECHOMAZE_CORE_PRIMITIVE_CONTROLLER_H

#include <stdint.h>
#include "proto/proto_types.h"
#include "proto/messages.h"
#include "hal/imotor.h"
#include "hal/irange.h"
#include "hal/iimu.h"
#include "hal/iclock.h"
#include "robot_config.h"

namespace echomaze {
namespace core {

enum class PrimitiveStatus {
    IDLE,
    RUNNING,
    COMPLETED,
    FAILED
};

class PrimitiveController {
public:
    PrimitiveController();

    /**
     * Start execution of a new primitive command.
     */
    bool start(const proto::CmdPrimitiveMsg &cmd,
               IMotor &motor,
               IRange &range,
               IImu &imu,
               uint32_t nowMs);

    /**
     * Cancel / abort current primitive execution (e.g. on ESTOP or disarm).
     */
    /** Pack voltage used to scale the per-cell time for the next start(). 0 = no compensation. */
    void setBatteryMv(uint16_t mv) { batteryMv_ = mv; }
    uint32_t getCellMs() const { return cellMs_; }
    /** True once the FWD_CELL cruise ended and the closed-loop front-wall align phase is running/finished. */
    bool isAligning() const { return fwdPhase_ != 0; }
    /** True if the align phase could not measure/converge (DONE reported on the time model). */
    bool rangeFallbackUsed() const { return rangeFallback_; }
    uint8_t getAlignIterations() const { return alignIter_; }
    /** True while a FWD_CELL stands still measuring/settling (align phases 1, 2, 4, 5): sides are not needed. */
    bool isMeasuringAtRest() const { return currentCmd_.primitive_type == static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL) && (fwdPhase_ == 1 || fwdPhase_ == 2 || fwdPhase_ == 4 || fwdPhase_ == 5); }

    /**
     * Absolute heading reference (gyro frame): cardinal headings are
     * ref + k * 90 deg. Call at ARM; turns and FWD_CELL then target absolute
     * cardinals so per-turn errors never accumulate.
     */
    void setHeadingReference(int16_t cdeg) { headingRefCdeg_ = cdeg; }
    int16_t getHeadingReference() const { return headingRefCdeg_; }
    /** Nearest ARM-relative cardinal index, normalized to 0..3, positive CCW. */
    uint8_t headingIndex(int16_t headingCdeg) const {
        int16_t idx = cardinalIndexOf(headingCdeg);
        constexpr int16_t cardinalCount = 36000 / config::CARDINAL_CDEG;
        idx %= cardinalCount;
        if (idx < 0) idx += cardinalCount;
        return static_cast<uint8_t>(idx);
    }
    /** Median-of-3 front reading used by FWD_CELL (0 if none). */
    int16_t getFilteredFrontMm() const { return frontFiltValid_ ? frontFiltMm_ : 0; }

    /**
     * Share the state machine's front-reading history (lastValidFrontMm_/-1 = never,
     * lastFrontValidMs_): every valid front sample the controller takes (cruise, align,
     * recentre, turn gate, start gate) is written there, so the close-then-blind rule
     * sees manual-driving readings too and the manual staleness clock stays fresh.
     * Without a call the controller keeps its own private copy (native tests).
     */
    void setSharedFrontHistory(int16_t *lastValidMm, uint32_t *lastValidMs) {
        sharedHistFrontMm_ = lastValidMm;
        sharedHistFrontMs_ = lastValidMs;
    }

    void abort(IMotor &motor, proto::PrimitiveFailReason reason);

    /**
     * Periodic control tick (e.g. at 50 Hz or every loop iteration).
     */
    PrimitiveStatus update(IMotor &motor,
                           IRange &range,
                           IImu &imu,
                           uint32_t nowMs);

    PrimitiveStatus getStatus() const { return status_; }
    uint16_t getRequestId() const { return currentCmd_.request_id; }
    // Diagnostic only (never on the wire): why the last FWD_CELL ended FAILED(OBSTACLE_BLOCKED).
    // 4 end wall can't read this short (appeared near), 6 hard floor inconsistent with the end wall, 7 front blind too long.
    uint8_t getBlockCause() const { return blockCause_; }
    uint8_t getPrimitiveType() const { return currentCmd_.primitive_type; }
    int32_t getTicksTraveled() const { return netTicksTraveled_; }
    proto::PrimitiveFailReason getFailReason() const { return failReason_; }
    /** Signed yaw error (target - heading, 0.01 deg) read after the settle on the
     *  last turn; also updated on timeout. Diagnostics only, not on the wire. */
    int16_t getFinalTurnErrorCdeg() const { return finalTurnErrorCdeg_; }
    int16_t getTurnPwmBoost() const { return turnBoostPwm_; }
    // Record a valid front reading (any phase) into the shared/private close-history.
    void noteFrontValid(int16_t mm, uint32_t nowMs);

private:
    static int16_t wrapDegC(int32_t cdeg);
    static int16_t median3(int16_t a, int16_t b, int16_t c);
    int16_t cardinalIndexOf(int16_t headingCdeg) const;
    int16_t cardinalHeading(int16_t idx) const { return wrapDegC(static_cast<int32_t>(headingRefCdeg_) + static_cast<int32_t>(idx) * config::CARDINAL_CDEG); }
    void pushFront(int16_t mm, bool valid, uint32_t nowMs);
    int16_t histFrontMm() const { return sharedHistFrontMm_ ? *sharedHistFrontMm_ : ownHistFrontMm_; }
    uint32_t histFrontMs() const { return sharedHistFrontMs_ ? *sharedHistFrontMs_ : ownHistFrontMs_; }
    void updateWallYaw(IRange &range, int16_t headingErr, uint32_t nowMs, bool creeping);
    PrimitiveStatus updateFwd(IMotor &motor, IRange &range, IImu &imu, uint32_t nowMs);
    PrimitiveStatus updateAlign(IMotor &motor, IRange &range, IImu &imu, uint32_t nowMs, uint8_t cells);
    PrimitiveStatus updateRecentre(IMotor &motor, IRange &range, IImu &imu, uint32_t nowMs);
    int16_t headingHoldCorr(IImu &imu);

    proto::CmdPrimitiveMsg currentCmd_;
    PrimitiveStatus status_;
    proto::PrimitiveFailReason failReason_;

    uint32_t startTimeMs_;
    uint32_t deadlineMs_;
    int16_t targetHeadingCdeg_;
    int16_t initialHeadingCdeg_;

    int32_t startTicksL_;
    int32_t startTicksR_;
    int32_t targetTicks_;
    int32_t netTicksTraveled_;

    bool encoderMode_;
    uint16_t batteryMv_;
    uint32_t cellMs_;
    bool rangeFallback_;
    // Absolute heading
    int16_t headingRefCdeg_;
    int16_t fwdCardinalIdx_;
    int16_t wallYawTotalCdeg_;
    // Median-of-3 front filter (cruise safety)
    int16_t frontHist_[3];
    uint8_t frontHistN_;
    int16_t frontFiltMm_;
    bool frontFiltValid_;
    uint32_t frontLastPushMs_;
    uint32_t frontLastValidMs_;
    float travelHiMm_;            // upper bound of distance travelled (no start-up lag)
    float travelLoMm_;            // lower bound (after FWD_STARTUP_LAG_MS)
    uint32_t lastTickMs_;
    uint8_t blockCause_;
    bool blindPaused_;             // robot stopped, waiting for a valid front reading
    uint32_t blindPauseStartMs_;
    bool blindFlushed_;            // median history already flushed on the first fresh sample after the pause
    uint32_t blindPauseAgeMs_;     // front-reading age when the robot was stopped (frozen staleness)
    uint32_t moveStartMs_;         // when the robot last started moving from rest (start, or resume after a pause)
    bool frontSeenValid_;          // a valid front reading was received during this move
    // Close-then-blind history (cause-9 hardening): last valid front reading ever noted,
    // value + clock time; redirected to the state machine's members when shared.
    int16_t ownHistFrontMm_;       // -1 = never a valid reading
    uint32_t ownHistFrontMs_;
    int16_t *sharedHistFrontMm_;
    uint32_t *sharedHistFrontMs_;
    // Align phase: 0 cruise, 1 settle at rest, 2 measure, 3 creep move, 4 settle after a move, 5 final settle then DONE
    uint8_t fwdPhase_;
    uint32_t phaseStartMs_;
    int16_t alignBuf_[config::FWD_ALIGN_SAMPLES];
    uint8_t alignN_;
    uint32_t shortSinceMs_;        // when the 'end wall cannot read this short' condition began (0 = not active)
    bool alignAnyValid_;           // any valid echo at all since the measurement began (even a discarded one)
    uint8_t alignDiscard_;         // fresh samples still to drop (sliding-median contamination after a stop)
    uint32_t alignLastGen_;
    uint32_t alignLastSampleMs_;
    uint8_t alignIter_;
    int8_t alignDir_;              // +1 forward, -1 reverse
    uint32_t alignMoveMs_;
    int16_t alignMoveDist_;        // intended creep distance of the current move (mm)
    int16_t alignPrevEst_;         // earlier measurement(s) corrected for the moves made since (mm, wall reading)
    uint8_t alignPrevN_;           // samples behind alignPrevEst_ (0 = none)
    // Side-wall parallelism estimator
    int16_t wallDiffHist_[3];
    uint8_t wallDiffHistN_;
    uint32_t wallLastPushMs_;
    uint32_t wallWindowStartMs_;
    int16_t wallRing_[8];
    uint8_t wallRingN_;

    // FWD offset-start: the measured front distance at the start of a FWD_CELL,
    // used instead of the assumed-centred expectedStartMm when the robot is offset
    // from the cell centre (e.g. after a pivot turn that translates the chassis).
    // 0 = no measurement (open space / invalid): fall back to the assumed position.
    int16_t fwdStartFrontMm_;
    // Anchor refinement (safety-review F2): the fresh front samples that arrive before the
    // robot can move are averaged into the anchor, so it carries the same noise statistic
    // as the median filter it is compared against (not one raw sample).
    int16_t anchorBuf_[3];
    uint8_t anchorN_;
    uint32_t anchorLastGen_;
    uint32_t anchorLastSampleMs_;
    bool anchorRefined_;
    // Last trusted align measurement of the final surface (safety-review F1): the end-of-move
    // anchored-travel check compares it against the start anchor/expectation.
    int16_t alignEstMm_;
    bool alignEstValid_;

    // Turn state
    bool turnSettling_;
    uint32_t turnSettleStartMs_;
    uint32_t turnStallStartMs_;
    uint32_t turnMovingStartMs_;
    int16_t turnBoostPwm_;
    float turnIntegral_;
    uint32_t turnLastMs_;
    int16_t finalTurnErrorCdeg_;
    uint32_t turnStartFrontGen_;
    uint32_t turnSettleStartGen_;   // front sample generation when the heading entered the band (post-turn gate freshness)
    uint32_t turnStartFrontTsMs_;

    // Post-turn recentre state: after a TURN completes, optionally creep to the
    // nearest canonical front-wall position to undo pivot-turn translation.
    // Closed-loop (safety-review F3): creep -> settle -> re-measure -> one bounded
    // correction; every on-time is computed from a worst-case speed model and the
    // measured travel is hard-capped (RECENTER_MAX_MOVE_MM, reverse RECENTER_REVERSE_MAX_MM).
    bool recentreActive_;             // a post-turn recentre is in progress
    bool recentreWide_;               // brain-requested (RECENTRE primitive): wide bounds, per-step verification
    bool alignRecoverDone_;           // the one dead-zone recovery back-off after the last creep move was used
    uint8_t recentrePhase_;           // 0 = settle, 1 = measure/decide, 2 = creep, 3 = settle after move, 4 = final settle
    uint32_t recentrePhaseStartMs_;
    int16_t recentreTargetMm_;        // canonical position to reach
    int8_t recentreDir_;              // +1 forward, -1 backward
    uint32_t recentreMoveMs_;         // creep on-time
    int16_t recentreIntendedMm_;      // commanded distance of the current creep
    uint8_t recentreSteps_;           // creep moves started so far
    int16_t recentreStepCapMm_;       // per-step creep cap for wide RECENTRE (param>0 overrides default)
    uint8_t recentreMaxSteps_;        // max creep steps for wide RECENTRE (1 when brain re-senses between steps)
    int16_t recentreMovedMm_;         // budget charged so far: commanded distance + measured overshoot
    int16_t recentreMovedRevMm_;      // reverse portion of recentreMovedMm_
    int16_t recentrePendingMm_;       // commanded distance of the last creep (overshoot reference)
    int16_t recentreLastMeasMm_;      // median that triggered the previous move (0 = none yet)
    int16_t recentreSamples_[8];
    uint8_t recentreSampleN_;
    uint32_t recentreLastGen_;
    uint32_t recentreLastSampleMs_;
    uint8_t recentreDiscard_;

    // R1 lateral PD state during FWD_CELL cruise (see robot_config.h SIDE_CENTER_*): the
    // derivative needs the previous lateral error and its timestamp; a doorway transition
    // (one-cycle step > SIDE_CENTER_DOORWAY_STEP_MM on either side sonar) suppresses the
    // D term for that tick; readings inside the acoustic deadband are invalid, not zero.
    int16_t latLastErrMm_;
    uint32_t latLastErrMs_;
    bool latLastErrValid_;
    int16_t latLastLeftMm_;
    int16_t latLastRightMm_;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_CORE_PRIMITIVE_CONTROLLER_H
