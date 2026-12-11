#include "state_machine.h"
#include "cell_geometry.h"
#include "pins.h"
#include <cstdio>

namespace echomaze {
namespace core {

StateMachine::StateMachine(IMotor &motor,
                           IRange &range,
                           IImu &imu,
                           IBattery &battery,
                           IClock &clock)
    : motor_(motor),
      range_(range),
      imu_(imu),
      battery_(battery),
      clock_(clock),
      state_(State::DISARMED),
      driveMode_(proto::DriveMode::MANUAL_PWM),
      faultFlags_(0),
      sessionId_(0),
      outSeq_(1),
      wheelLeaseDeadlineMs_(0),
      lastFrontValidMs_(0),
      lastFrontSampleGen_(0),
      forwardInhibited_(false),
      manualBlockReason_(0),
      lastBlockLogMs_(0),
      manualForward_(false),
      obsPending_(false),
      obsDueMs_(0),
      obsNextSampleMs_(0),
      eventHead_(0),
      eventTail_(0),
      eventCount_(0),
      eventDropCount_(0) {
    // Close-then-blind history is shared with the primitive controller (cause-9 hardening,
    // 2026-11-19): its valid front reads refresh the manual staleness clock, and the manual
    // path's readings arm the blind-finish rule across the manual->autonomy transition.
    primitiveController_.setSharedFrontHistory(&lastValidFrontMm_, &lastFrontValidMs_);
}

void StateMachine::begin(uint32_t nowMs) {
    motor_.stop();
    horn_.silence();
    state_ = State::DISARMED;
    driveMode_ = proto::DriveMode::MANUAL_PWM;
    faultFlags_ = 0;
    watchdog_.stop();
    batteryMonitor_.reset(battery_.getBatteryMv());
    wheelLeaseDeadlineMs_ = 0;
    lastFrontValidMs_ = 0;
    lastFrontSampleGen_ = 0;
    lastValidFrontMm_ = -1;
    manualPwmMag_ = 0;
    forwardInhibited_ = false;
    manualBlockReason_ = 0;
    lastBlockLogMs_ = 0;
    manualForward_ = false;
    obsPending_ = false;
    eventHead_ = 0;
    eventTail_ = 0;
    eventCount_ = 0;
    eventDropCount_ = 0;
}

void StateMachine::transitionTo(State newState, uint32_t nowMs) {
    if (state_ == newState) return;

    if (newState == State::DISARMED ||
        newState == State::FAULT_LINK ||
        newState == State::FAULT_BATTERY ||
        newState == State::FAULT_ESTOP) {
        if (newState == State::FAULT_ESTOP) {
            motor_.emergencyStop();
        } else {
            motor_.stop();
        }
        if (state_ == State::RUNNING_PRIMITIVE) {
            if (newState == State::FAULT_LINK) {
                abortPrimitiveForLinkLoss();
            } else {
                primitiveController_.abort(motor_, proto::PrimitiveFailReason::DISARMED_ABORT);
            }
        }
    }

    if (newState == State::ARMED) {
        watchdog_.start(nowMs);
    }

    state_ = newState;
}

bool StateMachine::arm(uint32_t nowMs) {
    // 1. Cannot arm if ESTOP is latched (must DISARM first)
    if (state_ == State::FAULT_ESTOP) {
        return false;
    }

    // 2. Cannot arm if IMU is unhealthy (5 consecutive failures = 50ms at 100Hz)
    if (!imu_.isHealthy()) {
        faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::IMU_FAILURE);
        return false;
    }

    // 3. Cannot arm if battery is in cutoff state
    uint16_t vbat = battery_.getBatteryMv();
    batteryMonitor_.update(vbat);
    if (batteryMonitor_.isCutoff()) {
        faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::LOW_BATTERY);
        state_ = State::FAULT_BATTERY;
        return false;
    }

    // 3. Front block at ARM is INFORMATIONAL, not a refusal (measured 2026-11-17,
    // browser matrix S-ESTOP, GUI runs): the E-STOP latch requires DISARM -> ARM to
    // recover, and a disarmed robot cannot move itself away from a wall. Every failing
    // run ended parked 29-46 mm from a wall (valid sonar < SAFE_ARM_MIN_FRONT_MM ->
    // ARM refused forever = unrecoverable), while runs that stopped nose-to-wall
    // (reading invalid) armed fine. Safety is enforced at MOTION time instead:
    // CMD_WHEELS forward is refused with motors cut below SAFE_ARM_MIN_FRONT_MM
    // (checkObstacleStop) and FWD has its own start gate - arming alone moves nothing.
    // The OBSTACLE flag is (re)set below, after the successful-ARM flag reset.
    int16_t frontMm = 0;
    bool valid = false;
    range_.getFrontSonar(frontMm, valid);

    // Successfully transition to ARMED
    faultFlags_ = 0;
    if (valid && frontMm > 0 && frontMm < SAFE_ARM_MIN_FRONT_MM) {
        faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::OBSTACLE);
    }
    // ARM is reachable only after the ESTOP state latch was cleared by DISARM
    // (arm() refuses while FAULT_ESTOP), so this is the designed end of the
    // E-STOP recovery: DISARM -> ARM restores actuator control. Without this
    // clear the actuator emergency latch (set by estop() and, on the ESP32,
    // also by the transport-level safety cut on ESTOP/DISARM frames) would
    // clamp every setPwm to 0 forever - the robot would ARM but never drive
    // again until a reboot (found 2026-11-18 by the native recovery test).
    motor_.clearEmergencyStop();
    const State previous = state_;
    transitionTo(State::ARMED, nowMs);
    // Requirement A, step 1 (review 2026-11-19): the close-then-blind history does
    // not survive an E-STOP -> DISARM -> Recover -> ARM cycle while the robot sits jammed
    // nose-first - the last valid close reading ages out during the recovery clicks, so
    // the first post-Recover blind forward was judged "open field". Inside a maze an
    // INVALID front at ARM means the nose is in the sonar dead zone against something or
    // the sensor is dead: seed the shared history as CLOSE, timestamped now ("close /
    // unknown"). The manual close-then-invalid hold (reason 3, blocks until a valid
    // reading >= MANUAL_INVALID_HOLD_MM) and the FWD blind-start gate both key off it,
    // so forward - manual and autonomous - stays blocked until a valid front reading
    // arrives (a turn or a freed nose produces one). Turns and reverse never read this
    // gate. A valid sample overwrites the seed on the next sonar cycle (~120 ms).
    if (!valid || frontMm <= 0) {
        lastValidFrontMm_ = config::MANUAL_INVALID_HOLD_MM - 1;   // 249 mm: close, unknown
        lastFrontValidMs_ = nowMs;
        lastFrontSampleGen_ = 0;   // forces the timestamp refresh on the next real sample
    }
    // Absolute heading reference: cardinals are ARM-heading + k * 90 deg. A fresh
    // ARM from DISARMED defines the frame; re-arming after a link/battery fault
    // keeps it, so the robot stays on the same absolute cardinals.
    if (previous == State::DISARMED) {
        primitiveController_.setHeadingReference(imu_.getHeadingCdeg());
    }
    watchdog_.start(nowMs);
    return true;
}

void StateMachine::disarm(uint8_t reason, uint32_t nowMs) {
    (void)reason;
    transitionTo(State::DISARMED, nowMs);
    watchdog_.stop();
}

void StateMachine::estop(uint8_t source, uint32_t nowMs) {
    (void)source;
    motor_.emergencyStop();
    if (state_ == State::RUNNING_PRIMITIVE) {
        primitiveController_.abort(motor_, proto::PrimitiveFailReason::DISARMED_ABORT);
    }
    state_ = State::FAULT_ESTOP;
    watchdog_.stop();
}

void StateMachine::abortPrimitiveForLinkLoss() {
    motor_.stop(); // direct cut, bypasses the soft-start slew
    primitiveController_.abort(motor_, proto::PrimitiveFailReason::LINK_LOST);
    proto::PrimitiveFailedMsg failMsg;
    failMsg.request_id = primitiveController_.getRequestId();
    failMsg.primitive_type = primitiveController_.getPrimitiveType();
    failMsg.reason = static_cast<uint8_t>(proto::PrimitiveFailReason::LINK_LOST);
    proto::Frame failFrame;
    failFrame.version = proto::PROTOCOL_VERSION;
    failFrame.seq = outSeq_++;
    failFrame.msg_id = static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED);
    failFrame.payload_len = failMsg.pack(failFrame.payload, sizeof(failFrame.payload));
    enqueueEvent(failFrame);
    obsPending_ = false;
}

void StateMachine::notifyLinkDown(uint32_t nowMs) {
    horn_.silence();   // nobody is holding the button any more
    faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::LINK_TIMEOUT);
    transitionTo(State::FAULT_LINK, nowMs);
}

bool StateMachine::enqueueEvent(const proto::Frame &f) {
    if (eventCount_ >= EVENT_QUEUE_SIZE) {
        // Priority eviction: If incoming event is a critical terminal event (PRIMITIVE_DONE
        // or PRIMITIVE_FAILED), evict the oldest non-critical CELL_OBS in the queue.
        const bool isCritical = (f.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_DONE) ||
                                 f.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED));
        if (isCritical) {
            bool evicted = false;
            for (size_t i = 0; i < eventCount_; ++i) {
                size_t idx = (eventTail_ + i) % EVENT_QUEUE_SIZE;
                if (eventQueue_[idx].msg_id == static_cast<uint8_t>(proto::MsgId::CELL_OBS)) {
                    // Evict this CELL_OBS by shifting remaining elements left
                    for (size_t j = i; j < eventCount_ - 1; ++j) {
                        eventQueue_[(eventTail_ + j) % EVENT_QUEUE_SIZE] =
                            eventQueue_[(eventTail_ + j + 1) % EVENT_QUEUE_SIZE];
                    }
                    eventHead_ = (eventHead_ + EVENT_QUEUE_SIZE - 1) % EVENT_QUEUE_SIZE;
                    eventCount_--;
                    eventDropCount_++;
                    evicted = true;
                    break;
                }
            }
            if (!evicted) {
                // All queued events are critical; deterministic drop / backpressure
                eventDropCount_++;
                return false;
            }
        } else {
            // Non-critical event cannot evict; drop
            eventDropCount_++;
            return false;
        }
    }
    eventQueue_[eventHead_] = f;
    eventHead_ = (eventHead_ + 1) % EVENT_QUEUE_SIZE;
    eventCount_++;
    return true;
}

bool StateMachine::popEvent(proto::Frame &f) {
    if (eventCount_ == 0) return false;
    f = eventQueue_[eventTail_];
    eventTail_ = (eventTail_ + 1) % EVENT_QUEUE_SIZE;
    eventCount_--;
    return true;
}

void StateMachine::emitLog(proto::LogLevel level, const char *text) {
    proto::LogMsg log;
    log.level = static_cast<uint8_t>(level);
    log.setText(text);
    proto::Frame f;
    f.version = proto::PROTOCOL_VERSION;
    f.seq = outSeq_++;
    f.msg_id = static_cast<uint8_t>(proto::MsgId::LOG);
    f.payload_len = log.pack(f.payload, sizeof(f.payload));
    enqueueEvent(f);
}

int16_t StateMachine::manualStopThresholdMm() const {
    int32_t v = 0;
    if (manualPwmMag_ > static_cast<int16_t>(config::MANUAL_PWM_BREAKAWAY)) {
        v = static_cast<int32_t>(manualPwmMag_ - static_cast<int16_t>(config::MANUAL_PWM_BREAKAWAY)) *
            config::MANUAL_FULL_SPEED_MM_S / (255 - static_cast<int32_t>(config::MANUAL_PWM_BREAKAWAY));
        if (v > static_cast<int32_t>(config::MANUAL_FULL_SPEED_MM_S)) {
            v = config::MANUAL_FULL_SPEED_MM_S;
        }
    }
    const int32_t t = static_cast<int32_t>(config::MANUAL_MIN_CLEARANCE_MM) +
                      v * (static_cast<int32_t>(config::MANUAL_SONAR_WORST_AGE_MS) +
                           static_cast<int32_t>(config::MANUAL_ACTUATION_HALT_MS)) / 1000;
    return (t > SAFE_ARM_MIN_FRONT_MM) ? static_cast<int16_t>(t) : SAFE_ARM_MIN_FRONT_MM;
}

bool StateMachine::checkObstacleStop() {
#ifdef ECHOMAZE_NO_FORWARD_GATE
    // Operator decision 2026-12-03 (flag set in env:esp32dev only): manual forward is never
    // refused or cut by the front sonar. Native/sim builds keep the gate.
    return false;
#endif
    int16_t frontMm = 0;
    bool valid = false;
    range_.getFrontSonar(frontMm, valid);
    const uint32_t gen = range_.getFrontSampleGeneration();
    const uint32_t sampleTs = range_.getFrontSampleTimestampMs();
    const uint32_t nowMs = clock_.millis();
    if (valid && frontMm > 0) {
        lastValidFrontMm_ = frontMm;
        if (gen != 0) {
            if (gen != lastFrontSampleGen_) {
                lastFrontSampleGen_ = gen;
                lastFrontValidMs_ = (sampleTs > 0) ? sampleTs : nowMs;
            }
        } else {
            lastFrontValidMs_ = nowMs;
        }
        if (frontMm <= manualStopThresholdMm()) {
            faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::OBSTACLE);
            motor_.stop();
            manualBlockReason_ = 1;
            return true;
        }
    } else if (lastValidFrontMm_ >= 0 && lastValidFrontMm_ < config::MANUAL_INVALID_HOLD_MM) {
        // Close-then-invalid (wedge fix, 2026-11-18): the sonar cannot echo an obstacle
        // nearer than its minimum range (HC-SR04 datasheet 2 cm, ring-down blind zone;
        // the sim emulator mirrors this at 20 mm), and a wedged nose can push the origin
        // past the wall face entirely. An INVALID sample right after a CLOSE valid one is
        // "obstacle nearer than the sensor can see" - hold blocked until a valid reading
        // at/above MANUAL_INVALID_HOLD_MM proves the front is clear again (backing away,
        // turning down a corridor, or freeing the sensor all produce one).
        faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::OBSTACLE);
        motor_.stop();
        manualBlockReason_ = 3;
        return true;
    }
    // Forward inhibit if front sensor has been blind/stale longer than MANUAL_SONAR_STALE_MS
    if (lastFrontValidMs_ == 0 || (nowMs - lastFrontValidMs_ > config::MANUAL_SONAR_STALE_MS)) {
        motor_.stop();
        forwardInhibited_ = true;
        manualBlockReason_ = 2;
        return true;
    }
    manualBlockReason_ = 0;
    return false;
}

void StateMachine::tick(uint32_t nowMs) {
    // Horn lease first: the early returns below must never keep it sounding.
    horn_.update(nowMs);
    // Front-sonar priority only while a forward move is under way (primitive or manual lease).
    range_.setFrontOnly(state_ == State::RUNNING_PRIMITIVE && primitiveController_.isMeasuringAtRest());
    range_.setFrontPriority(
        (state_ == State::RUNNING_PRIMITIVE &&
         primitiveController_.getPrimitiveType() == static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL)) ||
        (driveMode_ == proto::DriveMode::MANUAL_PWM && wheelLeaseDeadlineMs_ > 0));
    // Update IMU health (5 consecutive failures = 50ms at 100Hz)
    if (!imu_.isHealthy()) {
        faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::IMU_FAILURE);
        if (state_ == State::RUNNING_PRIMITIVE) {
            motor_.stop();
            primitiveController_.abort(motor_, proto::PrimitiveFailReason::IMU_YAW_ERROR);
        }
    } else {
        faultFlags_ &= ~static_cast<uint8_t>(proto::FaultFlag::IMU_FAILURE);
    }

    // Update battery monitor
    uint16_t vbat = battery_.getBatteryMv();
    batteryMonitor_.update(vbat);
    if (batteryMonitor_.isWarning()) {
        faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::LOW_BATTERY);
    } else {
        faultFlags_ &= ~static_cast<uint8_t>(proto::FaultFlag::LOW_BATTERY);
    }

    // Battery cutoff check
    if (batteryMonitor_.isCutoff()) {
        faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::LOW_BATTERY);
        if (state_ == State::ARMED || state_ == State::RUNNING_PRIMITIVE) {
            transitionTo(State::FAULT_BATTERY, nowMs);
            return;
        }
    }

    // The link watchdog covers primitives too: a silent host must never leave a
    // FWD_CELL/turn driving. Abort with LINK_LOST, motors to 0 now, require re-ARM.
    if (state_ == State::RUNNING_PRIMITIVE && watchdog_.isExpired(nowMs)) {
        faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::LINK_TIMEOUT);
        transitionTo(State::FAULT_LINK, nowMs);
        return;
    }

    // Active state checks
    if (state_ == State::ARMED) {
        // 200 ms trip threshold (3 missed 20 Hz heartbeats) leaves 150 ms of scheduling/output margin
        // inside the 350 ms externally required motor cutoff bound.
        // Suspended during autonomous primitive execution per controller architecture
        if (watchdog_.isExpired(nowMs)) {
            faultFlags_ |= static_cast<uint8_t>(proto::FaultFlag::LINK_TIMEOUT);
            transitionTo(State::FAULT_LINK, nowMs);
            return;
        }

        // Wheel lease check for manual drive
        if (driveMode_ == proto::DriveMode::MANUAL_PWM) {
            if (wheelLeaseDeadlineMs_ > 0 && nowMs >= wheelLeaseDeadlineMs_) {
                motor_.stop();
                wheelLeaseDeadlineMs_ = 0;
                manualForward_ = false;
            } else if (wheelLeaseDeadlineMs_ > 0 && manualForward_) {
                // Sustained front gate while a forward lease runs: a HELD key keeps
                // refreshing the lease with new CMD_WHEELS, so the handler-time check
                // alone is not enough. One shared implementation with the CMD_WHEELS
                // gate (the 2026-11-18 wedge slipped through a duplicated, weaker copy
                // of this logic here): it stops the motors; the block ends the lease.
                if (checkObstacleStop()) {
                    wheelLeaseDeadlineMs_ = 0;
                    manualForward_ = false;
                    if (manualBlockReason_ == 2) {
                        forwardInhibited_ = true;
                    }
                }
            }
        }
    }

    if (state_ == State::RUNNING_PRIMITIVE) {
        // Update active primitive if running
        PrimitiveStatus pStatus = primitiveController_.update(motor_, range_, imu_, nowMs);
        if (pStatus == PrimitiveStatus::COMPLETED) {
            state_ = State::ARMED;
            watchdog_.start(nowMs);

            proto::PrimitiveDoneMsg doneMsg;
            doneMsg.request_id = primitiveController_.getRequestId();
            doneMsg.primitive_type = primitiveController_.getPrimitiveType();
            doneMsg.ticks_traveled = primitiveController_.getTicksTraveled();

            proto::Frame doneFrame;
            doneFrame.version = proto::PROTOCOL_VERSION;
            doneFrame.seq = outSeq_++;
            doneFrame.msg_id = static_cast<uint8_t>(proto::MsgId::PRIMITIVE_DONE);
            doneFrame.payload_len = doneMsg.pack(doneFrame.payload, sizeof(doneFrame.payload));
            enqueueEvent(doneFrame);

            // Every PRIMITIVE_DONE (turns and STOP included) is followed by a
            // CELL_OBS sampled after the settle delay from fresh sonar reads.
            obsPending_ = true;
            obsDueMs_ = nowMs + CELL_OBS_DELAY_MS;
            obsNextSampleMs_ = obsDueMs_;
            obsAccum_.reset();
        } else if (pStatus == PrimitiveStatus::FAILED) {
            state_ = State::ARMED;
            watchdog_.start(nowMs);

            proto::PrimitiveFailedMsg failMsg;
            failMsg.request_id = primitiveController_.getRequestId();
            failMsg.primitive_type = primitiveController_.getPrimitiveType();
            failMsg.reason = static_cast<uint8_t>(primitiveController_.getFailReason());

            proto::Frame failFrame;
            failFrame.version = proto::PROTOCOL_VERSION;
            failFrame.seq = outSeq_++;
            failFrame.msg_id = static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED);
            failFrame.payload_len = failMsg.pack(failFrame.payload, sizeof(failFrame.payload));
            enqueueEvent(failFrame);
            obsPending_ = false;
        }
    }

    if (obsPending_) {
        if (state_ != State::ARMED) {
            // Disarmed, faulted, or a new primitive began: the observation is stale.
            obsPending_ = false;
        } else if (static_cast<int32_t>(nowMs - obsNextSampleMs_) >= 0) {
            // Median of several sonar cycles at settle: sample every OBS_SAMPLE_MS until
            // each side has OBS_MIN_VALID valid readings (or OBS_MAX_SAMPLES taken).
            obsAccum_.addSample(range_);
            obsNextSampleMs_ = nowMs + config::OBS_SAMPLE_MS;
            if (obsAccum_.sufficient(config::OBS_MIN_VALID) ||
                obsAccum_.sampleCount() >= config::OBS_MAX_SAMPLES) {
                obsPending_ = false;
                // The firmware keeps no maze pose: x/y are 0, while heading is the
                // ARM-relative nearest cardinal index (0..3, positive CCW). The brain
                // converts it to maze coordinates using start_heading. Walls are L/F/R
                // relative to the robot; bits 3..5 flag a side as UNKNOWN.
                const uint8_t heading = primitiveController_.headingIndex(imu_.getHeadingCdeg());
                const proto::CellObsMsg obs = obsAccum_.finish(wallClassifier_, 0, 0, heading,
                                                               config::OBS_UNKNOWN_BELOW);
                proto::Frame obsFrame;
                obsFrame.version = proto::PROTOCOL_VERSION;
                obsFrame.seq = outSeq_++;
                obsFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CELL_OBS);
                obsFrame.payload_len = obs.pack(obsFrame.payload, sizeof(obsFrame.payload));
                enqueueEvent(obsFrame);
            }
        }
    }
}

bool StateMachine::handleFrame(const proto::Frame &inFrame,
                              uint32_t nowMs,
                              proto::Frame &outFrame,
                              bool &hasOutFrame) {
    hasOutFrame = false;
    outFrame.version = proto::PROTOCOL_VERSION;
    outFrame.seq = outSeq_++;

    proto::MsgId msgId = static_cast<proto::MsgId>(inFrame.msg_id);

    // Feed active sessions on control frames; HEARTBEAT is validated and fed
    // in its dedicated case below.
    if (msgId != proto::MsgId::HEARTBEAT &&
        (state_ == State::ARMED || state_ == State::RUNNING_PRIMITIVE)) {
        watchdog_.feed(nowMs);
    }

    switch (msgId) {
        case proto::MsgId::HELLO: {
            proto::HelloMsg hello;
            hello.unpack(inFrame.payload, inFrame.payload_len);

            proto::HelloAckMsg ack;
            ack.fw_version_major = 2;
            ack.fw_version_minor = proto::PROTOCOL_MINOR_VERSION;
            ack.fw_version_patch = 0;
            ack.capabilities = 0x007E; // Baseline: no encoder hardware is wired.
            ack.capabilities |= static_cast<uint32_t>(proto::Capability::GEOMETRY);
            if (horn_.fitted()) {
                ack.capabilities |= static_cast<uint32_t>(proto::Capability::HORN);
            }
            if (HAS_ENCODERS) {
                ack.capabilities |= static_cast<uint32_t>(proto::Capability::ENCODERS);
            }

            outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HELLO_ACK);
            outFrame.payload_len = ack.pack(outFrame.payload, sizeof(outFrame.payload));
            hasOutFrame = true;
            return true;
        }

        case proto::MsgId::HEARTBEAT: {
            proto::HeartbeatMsg hb;
            if (hb.unpack(inFrame.payload, inFrame.payload_len) &&
                (state_ == State::ARMED || state_ == State::RUNNING_PRIMITIVE)) {
                // Keep this explicit in the heartbeat path so transport-level
                // liveness cannot depend on any other command type.
                watchdog_.feed(nowMs);
            }

            outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
            proto::HeartbeatMsg replyHb;
            replyHb.t_ms = nowMs;
            outFrame.payload_len = replyHb.pack(outFrame.payload, sizeof(outFrame.payload));
            hasOutFrame = true;
            return true;
        }

        case proto::MsgId::ARM: {
            proto::ArmMsg armMsg;
            armMsg.unpack(inFrame.payload, inFrame.payload_len);
            sessionId_ = armMsg.session_id;

            if (arm(nowMs)) {
                // Emit echo or heartbeat
                outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
                proto::HeartbeatMsg reply;
                reply.t_ms = nowMs;
                outFrame.payload_len = reply.pack(outFrame.payload, sizeof(outFrame.payload));
                hasOutFrame = true;
                return true;
            } else {
                // Reject ARM
                outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::ERROR);
                proto::ErrorMsg err;
                err.ref_msg_id = inFrame.msg_id;
                err.ref_seq = inFrame.seq;
                err.error_code = static_cast<uint8_t>(proto::ErrorCode::BAD_STATE);
                outFrame.payload_len = err.pack(outFrame.payload, sizeof(outFrame.payload));
                hasOutFrame = true;
                return false;
            }
        }

        case proto::MsgId::DISARM: {
            proto::DisarmMsg disMsg;
            disMsg.unpack(inFrame.payload, inFrame.payload_len);
            disarm(disMsg.reason, nowMs);

            outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
            proto::HeartbeatMsg reply;
            reply.t_ms = nowMs;
            outFrame.payload_len = reply.pack(outFrame.payload, sizeof(outFrame.payload));
            hasOutFrame = true;
            return true;
        }

        case proto::MsgId::ESTOP: {
            proto::EstopMsg estopMsg;
            estopMsg.unpack(inFrame.payload, inFrame.payload_len);
            estop(estopMsg.source, nowMs);

            outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::ERROR);
            proto::ErrorMsg err;
            err.ref_msg_id = inFrame.msg_id;
            err.ref_seq = inFrame.seq;
            err.error_code = static_cast<uint8_t>(proto::ErrorCode::BAD_STATE);
            outFrame.payload_len = err.pack(outFrame.payload, sizeof(outFrame.payload));
            hasOutFrame = true;
            return true;
        }

        case proto::MsgId::SET_MODE: {
            proto::SetModeMsg modeMsg;
            modeMsg.unpack(inFrame.payload, inFrame.payload_len);
            driveMode_ = static_cast<proto::DriveMode>(modeMsg.mode);

            outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
            proto::HeartbeatMsg reply;
            reply.t_ms = nowMs;
            outFrame.payload_len = reply.pack(outFrame.payload, sizeof(outFrame.payload));
            hasOutFrame = true;
            return true;
        }

        case proto::MsgId::CMD_WHEELS: {
            proto::CmdWheelsMsg wheels;
            wheels.unpack(inFrame.payload, inFrame.payload_len);

            // Direct wheel commands only in ARMED. While a primitive runs the controller owns the PWM: a
            // CMD_WHEELS (e.g. an echo of the /cmd_vel the firmware itself produced) must never overwrite it.
            // Exception (measured 2026-11-17, browser matrix S-MIX): a STOP primitive is a RESTING
            // primitive - motors already zero, only sonars sampling for CELL_OBS (~0.7 s). A manual
            // take-over in that window was rejected BAD_STATE for the whole window, so pressing an
            // arrow/D-pad key right after A->B (the mode switch sends STOP) produced zero motion.
            // A resting STOP may be preempted by CMD_WHEELS: abort it with the client-abort reason
            // (the same family as the documented STOP-preempts-primitive path). The state stays
            // RUNNING_PRIMITIVE so the next tick emits PRIMITIVE_FAILED(DISARMED_ABORT) and clears
            // to ARMED exactly like the documented path; the wheels lease/PWM below take effect at
            // once. Motion primitives (FWD/TURN) keep the guard: autonomy owns motion while it
            // moves.
            if (state_ == State::RUNNING_PRIMITIVE &&
                primitiveController_.getPrimitiveType() == static_cast<uint8_t>(proto::PrimitiveType::STOP)) {
                primitiveController_.abort(motor_, proto::PrimitiveFailReason::DISARMED_ABORT);
            } else if (state_ != State::ARMED) {
                outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::ERROR);
                proto::ErrorMsg err;
                err.ref_msg_id = inFrame.msg_id;
                err.ref_seq = inFrame.seq;
                err.error_code = static_cast<uint8_t>(proto::ErrorCode::BAD_STATE);
                outFrame.payload_len = err.pack(outFrame.payload, sizeof(outFrame.payload));
                hasOutFrame = true;
                return false;
            }

            // Check front obstacle / blindness only if moving forward
            const bool isForward = (wheels.left + wheels.right > 0);
            if (isForward) {
                // Speed-scaled stop threshold needs the commanded magnitude (wedge fix:
                // at full PWM the cached sonar sample can be a whole cycle old and the
                // robot coasts after the cut; see manualStopThresholdMm).
                const int16_t magL = (wheels.left < 0) ? static_cast<int16_t>(-wheels.left) : wheels.left;
                const int16_t magR = (wheels.right < 0) ? static_cast<int16_t>(-wheels.right) : wheels.right;
                manualPwmMag_ = (magL > magR) ? magL : magR;
                if (checkObstacleStop()) {
                    // Make the refusal visible (rate-limited LOG, no wire change): the ERROR alone says only BAD_STATE.
                    if (nowMs - lastBlockLogMs_ >= 1000 || lastBlockLogMs_ == 0) {
                        lastBlockLogMs_ = nowMs;
                        emitLog(proto::LogLevel::WARN_LVL, manualBlockReason_ == 1
                            ? "CMD_WHEELS forward refused: obstacle within the safe distance"
                            : (manualBlockReason_ == 3
                                   ? "CMD_WHEELS forward refused: front sonar lost close to an obstacle (blocked until a clear reading)"
                                   : "CMD_WHEELS forward refused: no fresh front sonar sample (resumes on the next fresh sample + a new command)"));
                    }
                    outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::ERROR);
                    proto::ErrorMsg err;
                    err.ref_msg_id = inFrame.msg_id;
                    err.ref_seq = inFrame.seq;
                    err.error_code = static_cast<uint8_t>(proto::ErrorCode::BAD_STATE);
                    outFrame.payload_len = err.pack(outFrame.payload, sizeof(outFrame.payload));
                    hasOutFrame = true;
                    return false;
                }
            }

            forwardInhibited_ = false;
            manualForward_ = isForward;
            motor_.setPwm(wheels.left, wheels.right);
            wheelLeaseDeadlineMs_ = nowMs + ((wheels.ttl_ms > 0) ? wheels.ttl_ms : 350);
            return true;
        }

        case proto::MsgId::CMD_PRIMITIVE: {
            proto::CmdPrimitiveMsg prim;
            prim.unpack(inFrame.payload, inFrame.payload_len);

            // STOP preempts a running primitive at once: motors zero now, the primitive ends FAILED with the
            // client-abort reason (same reason as DISARM/ESTOP aborts, PrimitiveFailReason::DISARMED_ABORT), the robot
            // stays ARMED. The PRIMITIVE_FAILED event is emitted by the next control tick.
            if (state_ == State::RUNNING_PRIMITIVE &&
                prim.primitive_type == static_cast<uint8_t>(proto::PrimitiveType::STOP)) {
                motor_.stop();
                primitiveController_.abort(motor_, proto::PrimitiveFailReason::DISARMED_ABORT);
                wheelLeaseDeadlineMs_ = 0;
                manualForward_ = false;
                return true;
            }

            // Cannot execute primitive while not ARMED
            if (state_ != State::ARMED) {
                outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::ERROR);
                proto::ErrorMsg err;
                err.ref_msg_id = inFrame.msg_id;
                err.ref_seq = inFrame.seq;
                err.error_code = static_cast<uint8_t>(proto::ErrorCode::BAD_STATE);
                outFrame.payload_len = err.pack(outFrame.payload, sizeof(outFrame.payload));
                hasOutFrame = true;
                return false;
            }

            // A primitive start cancels any active CMD_WHEELS lease: no lease may outlive it.
            wheelLeaseDeadlineMs_ = 0;
            manualForward_ = false;
            primitiveController_.setBatteryMv(battery_.getBatteryMv());
            if (primitiveController_.start(prim, motor_, range_, imu_, nowMs)) {
                state_ = State::RUNNING_PRIMITIVE;
                return true;
            } else {
                // Failed to start (e.g. obstacle blocked)
                outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED);
                proto::PrimitiveFailedMsg fail;
                fail.request_id = prim.request_id;
                fail.primitive_type = prim.primitive_type;
                fail.reason = static_cast<uint8_t>(primitiveController_.getFailReason());
                outFrame.payload_len = fail.pack(outFrame.payload, sizeof(outFrame.payload));
                hasOutFrame = true;
                return false;
            }
        }

        case proto::MsgId::SET_GEOMETRY: {
            // v2.3: the owner's cell geometry. Never mid-move (BUSY); outside the limits -> INVALID_PARAM, unchanged.
            proto::SetGeometryMsg g;
            proto::ErrorCode code = proto::ErrorCode::INVALID_PARAM;
            bool ok = g.unpack(inFrame.payload, inFrame.payload_len);
            if (ok && state_ == State::RUNNING_PRIMITIVE) {
                ok = false;
                code = proto::ErrorCode::BUSY;
            }
            if (ok) ok = geom::set(static_cast<int16_t>(g.inner_mm), static_cast<int16_t>(g.pitch_mm));
            if (!ok) {
                outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::ERROR);
                proto::ErrorMsg err;
                err.ref_msg_id = inFrame.msg_id;
                err.ref_seq = inFrame.seq;
                err.error_code = static_cast<uint8_t>(code);
                outFrame.payload_len = err.pack(outFrame.payload, sizeof(outFrame.payload));
                hasOutFrame = true;
                return false;
            }
            // Wall thresholds were tuned on the reference cell: shift them with the chassis-to-wall gap.
            wallClassifier_.setThresholds(
                static_cast<int16_t>(WallClassifier::FRONT_WALL_THRESHOLD_MM + geom::gapShiftMm()),
                static_cast<int16_t>(WallClassifier::SIDE_WALL_THRESHOLD_MM + geom::gapShiftMm()));
            return true;
        }

        case proto::MsgId::CMD_HORN: {
            // v2.4: hold-to-sound horn. Any state (no motion); a bad length -> INVALID_PARAM, no buzzer -> UNSUPPORTED.
            proto::CmdHornMsg h;
            proto::ErrorCode code = proto::ErrorCode::INVALID_PARAM;
            bool ok = h.unpack(inFrame.payload, inFrame.payload_len);
            if (ok && !horn_.fitted()) {
                ok = false;
                code = proto::ErrorCode::UNSUPPORTED;
            }
            if (!ok) {
                outFrame.msg_id = static_cast<uint8_t>(proto::MsgId::ERROR);
                proto::ErrorMsg err;
                err.ref_msg_id = inFrame.msg_id;
                err.ref_seq = inFrame.seq;
                err.error_code = static_cast<uint8_t>(code);
                outFrame.payload_len = err.pack(outFrame.payload, sizeof(outFrame.payload));
                hasOutFrame = true;
                return false;
            }
            horn_.command(h.on != 0, h.ttl_ms, nowMs);
            return true;
        }

        default:
            return true;
    }
}

proto::TelemetryMsg StateMachine::buildTelemetry(uint32_t nowMs) {
    proto::TelemetryMsg t;
    t.t_ms = nowMs;

    t.gyro_z = imu_.getGyroZ();
    t.yaw = imu_.getHeadingCdeg();
    imu_.getAccel(t.accel_x, t.accel_y);

    int16_t frontMm = 0, leftMm = 0, rightMm = 0;
    bool frontValid = false, leftValid = false, rightValid = false;
    range_.getFrontSonar(frontMm, frontValid);
    range_.getLeftSonar(leftMm, leftValid);
    range_.getRightSonar(rightMm, rightValid);
    t.front_range_mm = frontValid ? static_cast<uint16_t>(frontMm) : 0xFFFF;
    t.left_range_mm  = leftValid  ? static_cast<uint16_t>(leftMm)  : 0xFFFF;
    t.right_range_mm = rightValid ? static_cast<uint16_t>(rightMm) : 0xFFFF;

    int32_t ticksL = 0, ticksR = 0;
    motor_.getTicks(ticksL, ticksR);
    t.enc_ticks_fl = 0;
    t.enc_ticks_fr = 0;
    t.enc_ticks_rl = ticksL;
    t.enc_ticks_rr = ticksR;

    t.battery_mv = battery_.getBatteryMv();

    switch (state_) {
        case State::DISARMED:
            t.state = static_cast<uint8_t>(proto::RobotState::DISARMED);
            break;
        case State::ARMED:
        case State::RUNNING_PRIMITIVE:
            t.state = static_cast<uint8_t>(proto::RobotState::ARMED);
            break;
        case State::FAULT_LINK:
            t.state = static_cast<uint8_t>(proto::RobotState::FAULT_LINK);
            break;
        case State::FAULT_BATTERY:
            t.state = static_cast<uint8_t>(proto::RobotState::FAULT_SENSOR);
            break;
        case State::FAULT_ESTOP:
            t.state = static_cast<uint8_t>(proto::RobotState::FAULT_ESTOP);
            break;
    }

    t.fault_flags = faultFlags_;
    return t;
}

} // namespace core
} // namespace echomaze
