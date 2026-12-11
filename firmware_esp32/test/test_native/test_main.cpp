#include <unity.h>
#include <string.h>
#include <cmath>
#include "test_vectors.h"
#include "proto/codec.h"
#include "core/ssid_match.h"
#include "proto/messages.h"
#include "core/state_machine.h"
#include "core/battery_monitor.h"
#include "core/sonar_calibration.h"
#include "core/watchdog.h"
#include "core/primitive_controller.h"
#include "core/wall_classifier.h"
#include "sim/sim_hal.h"
#include "sim_traces_442ab93f.h"
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <unistd.h>
#include <poll.h>

using namespace echomaze;

void test_sonar_edge_width_and_nonblocking_three_timeout_timing();
void test_sonar_channel_has_no_fake_boot_value_and_reseeds_after_misses();
void test_sonar_front_motion_bypasses_kalman_without_extra_stop_lag();
void test_sonar_calibration_identity_and_per_channel_models();
void test_sonar_calibration_rounds_and_saturates();
void test_range_kalman_converges_and_reduces_constant_noise();
void test_range_kalman_dropout_grows_covariance_without_fabricating_echo();
void test_range_kalman_rejects_short_spike();
void test_range_kalman_reinitializes_on_confirmed_scene_step();
void test_gyro_zaru_recovers_wrong_boot_bias_while_disarmed();
void test_zaru_gate_disarmed_is_stationary();
void test_zaru_gate_armed_idle_becomes_stationary_after_settle();
void test_zaru_gate_motion_restarts_the_settle();
void test_zaru_gate_survives_millis_wrap();
void test_gyro_scale_default_is_the_datasheet_conversion();
void test_gyro_scale_correction_from_a_measured_rotation();
void test_gyro_scale_correction_guards_a_zero_measurement();
void test_gyro_dt_uses_the_measured_gap_so_late_cycles_keep_their_rotation();
void test_gyro_dt_first_read_zero_gap_and_long_stall();
void test_gyro_full_scale_has_headroom_for_a_pivot_and_clipping_is_detected();
void test_gyro_rate_word_saturates_instead_of_wrapping();
void test_gyro_zaru_rejects_a_handled_car();
void test_gyro_zaru_never_learns_while_motors_may_run();

// ----------------------------------------------------------------------------
// Mock Hardware Abstraction Layer
// ----------------------------------------------------------------------------

class MockClock : public core::IClock {
public:
    uint32_t currentMs = 1000;
    uint32_t currentUs = 1000000;

    uint32_t millis() override { return currentMs; }
    uint32_t micros() override { return currentUs; }

    void advance(uint32_t ms) {
        currentMs += ms;
        currentUs += ms * 1000;
    }
};

class MockMotor : public core::IMotor {
public:
    int16_t pwmL = 0;
    int16_t pwmR = 0;
    int32_t ticksL = 0;
    int32_t ticksR = 0;
    bool encodersEnabled = false;
    std::atomic<bool> emergencyStop_{false};

    void setPwm(int16_t left, int16_t right) override {
        if (emergencyStop_.load(std::memory_order_seq_cst)) {
            pwmL = 0;
            pwmR = 0;
            return;
        }
        pwmL = left;
        pwmR = right;
    }

    void stop() override {
        pwmL = 0;
        pwmR = 0;
    }

    void emergencyStop() override {
        emergencyStop_.store(true, std::memory_order_seq_cst);
        pwmL = 0;
        pwmR = 0;
    }

    void clearEmergencyStop() override {
        emergencyStop_.store(false, std::memory_order_seq_cst);
    }

    bool isEmergencyStopped() const override {
        return emergencyStop_.load(std::memory_order_seq_cst);
    }

    void getTicks(int32_t &left, int32_t &right) override {
        left = ticksL;
        right = ticksR;
    }

    void resetTicks() override {
        ticksL = 0;
        ticksR = 0;
    }

    bool hasEncoders() const override {
        return encodersEnabled;
    }
};

class MockRange : public core::IRange {
public:
    int16_t frontRangeMm = 400;
    bool frontValid = true;
    int16_t leftRangeMm = 400;
    bool leftValid = true;
    int16_t rightRangeMm = 400;
    bool rightValid = true;
    uint32_t frontSampleGen = 1;
    uint32_t frontSampleTsMs = 0;

    uint32_t getFrontSampleGeneration() const override { return frontSampleGen; }
    uint32_t getFrontSampleTimestampMs() const override { return frontSampleTsMs; }

    void getFrontSonar(int16_t &rangeMm, bool &valid) override {
        rangeMm = frontRangeMm;
        valid = frontValid;
    }

    void getLeftSonar(int16_t &rangeMm, bool &valid) override {
        rangeMm = leftRangeMm;
        valid = leftValid;
    }

    void getRightSonar(int16_t &rangeMm, bool &valid) override {
        rangeMm = rightRangeMm;
        valid = rightValid;
    }
};

class MockImu : public core::IImu {
public:
    int16_t headingCdeg = 0;
    int16_t gyroZ = 0;
    int16_t ax = 0;
    int16_t ay = 0;
    uint32_t consecutiveFailures = 0;

    int16_t getHeadingCdeg() override { return headingCdeg; }
    int16_t getGyroZ() override { return gyroZ; }
    void getAccel(int16_t &outAx, int16_t &outAy) override {
        outAx = ax;
        outAy = ay;
    }
    void resetHeading() override { headingCdeg = 0; }
    void setHeadingCdeg(int16_t cdeg) override { headingCdeg = cdeg; }
    bool isHealthy() const override { return consecutiveFailures < 5; }
    uint32_t getConsecutiveFailures() const override { return consecutiveFailures; }
};

class MockBattery : public core::IBattery {
public:
    uint16_t batteryMv = 7400;

    uint16_t getBatteryMv() override {
        return batteryMv;
    }
};


static void feedHeartbeat(core::StateMachine &sm, uint32_t nowMs) {
    static uint8_t seq = 0;
    proto::HeartbeatMsg hb{nowMs};
    proto::Frame in, out;
    bool hasOut = false;
    in.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
    in.seq = ++seq;
    in.payload_len = hb.pack(in.payload, sizeof(in.payload));
    sm.handleFrame(in, nowMs, out, hasOut);
}

// ----------------------------------------------------------------------------
// Test Cases
// ----------------------------------------------------------------------------

/**
 * Requirement: Codec reproduces protocol/vectors.json byte-for-byte for ALL 22 vectors.
 */
void test_codec_reproduces_golden_vectors() {
    TEST_ASSERT_EQUAL_UINT32(29, NUM_GOLDEN_VECTORS);

    for (size_t i = 0; i < NUM_GOLDEN_VECTORS; ++i) {
        const GoldenVector &v = GOLDEN_VECTORS[i];

        // 1. Decode wire bytes
        proto::Frame decoded;
        bool decodeOk = proto::decode_frame(v.wire, v.wire_len, decoded);
        TEST_ASSERT_TRUE_MESSAGE(decodeOk, v.name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(v.msg_id, decoded.msg_id, v.name);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(v.seq, decoded.seq, v.name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(v.payload_len, decoded.payload_len, v.name);
        if (v.payload_len > 0) {
            TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(v.payload, decoded.payload, v.payload_len, v.name);
        }

        // 2. Encode frame back to wire bytes
        uint8_t wireOut[proto::MAX_WIRE_FRAME_SIZE];
        size_t encodedLen = proto::encode_frame(decoded, wireOut, sizeof(wireOut));
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(v.wire_len, encodedLen, v.name);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(v.wire, wireOut, v.wire_len, v.name);
    }
}

/**
 * Requirement: Early watchdog trip leaves time for PWM cutoff by 350ms.
 */
void test_watchdog_trips_at_350ms() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    motor.encodersEnabled = true; // Robot has wheel encoders, but wheels are stuck/slipping (ticks = 0)

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());

    // Arm at t=1000
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));

    // Send CMD_WHEELS at t=1000
    proto::CmdWheelsMsg wheels;
    wheels.left = 180;
    wheels.right = 180;
    wheels.ttl_ms = 500;

    proto::Frame inFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_WHEELS);
    inFrame.seq = 10;
    inFrame.payload_len = wheels.pack(inFrame.payload, sizeof(inFrame.payload));

    proto::Frame outFrame;
    bool hasOut = false;
    TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
    TEST_ASSERT_EQUAL_INT16(180, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(180, motor.pwmR);

    // Advance 190ms -> below the 200ms trip threshold.
    clock.advance(core::Watchdog::TIMEOUT_MS - 10);
    sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_EQUAL_INT16(180, motor.pwmL);

    // Advance 10ms more to exactly 200ms: watchdog trips and cuts PWM.
    clock.advance(10);
    sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_LINK), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
}

void test_heartbeat_only_feeds_watchdog_for_ten_seconds() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    proto::Frame inFrame, outFrame;
    proto::HeartbeatMsg heartbeat;
    bool hasOut = false;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
    for (uint16_t i = 0; i < 200; ++i) { // 20 Hz for 10 s
        clock.advance(50);
        heartbeat.t_ms = clock.millis();
        inFrame.payload_len = heartbeat.pack(inFrame.payload, sizeof(inFrame.payload));
        TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
        sm.tick(clock.millis());
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED),
            static_cast<uint8_t>(sm.getState()));
    }

    clock.advance(core::Watchdog::TIMEOUT_MS);
    sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_LINK),
        static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
}

/**
 * Requirement: Cannot move while DISARMED.
 */
void test_cannot_move_while_disarmed() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    motor.encodersEnabled = true; // Robot has wheel encoders, but wheels are stuck/slipping (ticks = 0)

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::DISARMED), static_cast<uint8_t>(sm.getState()));

    // Attempt CMD_WHEELS while DISARMED
    proto::CmdWheelsMsg wheels;
    wheels.left = 200;
    wheels.right = 200;
    wheels.ttl_ms = 350;

    proto::Frame inFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_WHEELS);
    inFrame.seq = 1;
    inFrame.payload_len = wheels.pack(inFrame.payload, sizeof(inFrame.payload));

    proto::Frame outFrame;
    bool hasOut = false;
    bool accepted = sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
    TEST_ASSERT_FALSE(accepted);
    TEST_ASSERT_TRUE(hasOut);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), outFrame.msg_id);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // Attempt CMD_PRIMITIVE while DISARMED
    proto::CmdPrimitiveMsg prim;
    prim.request_id = 42;
    prim.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL);
    prim.param = 1;

    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 2;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));

    accepted = sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
    TEST_ASSERT_FALSE(accepted);
    TEST_ASSERT_TRUE(hasOut);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), outFrame.msg_id);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
}

void test_no_encoder_mode_cell_time_and_sonar_gate() {
    TEST_ASSERT_FALSE(HAS_ENCODERS);
    sim::SimMotor simMotor;
    TEST_ASSERT_FALSE(simMotor.hasEncoders());

    MockClock clock;
    MockMotor motor;
    motor.encodersEnabled = false;
    MockRange range;
    MockImu imu;
    MockBattery battery;
    core::PrimitiveController controller;

    proto::CmdPrimitiveMsg cmd;
    cmd.request_id = 810;
    cmd.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL);
    cmd.param = 1;
    range.frontRangeMm = 1000;
    range.leftRangeMm = 180;
    range.rightRangeMm = 220;
    TEST_ASSERT_TRUE(controller.start(cmd, motor, range, imu, clock.millis()));

    clock.advance(100);
    imu.headingCdeg = 100;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
        static_cast<uint8_t>(controller.update(motor, range, imu, clock.millis())));
    TEST_ASSERT_TRUE(motor.pwmL > motor.pwmR); // Correct positive yaw and left-near wall.
    TEST_ASSERT_TRUE(motor.pwmL >= config::MIN_PWM);
    TEST_ASSERT_TRUE(motor.pwmR >= config::MIN_PWM);

    clock.advance(100);
    range.frontRangeMm = config::FRONT_STOP_MM + config::FRONT_STOP_LEAD_MM;
    controller.update(motor, range, imu, clock.millis());
    clock.advance(config::FWD_FILTER_HOLD_MS + 10); // median-of-3 needs two held samples
    // Without positive range-gating confirmation, non-gated range stop terminates as FAILED(OBSTACLE_BLOCKED)
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
        static_cast<uint8_t>(controller.update(motor, range, imu, clock.millis())));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
        static_cast<uint8_t>(controller.getFailReason()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // With no wall in range, one-cell movement completes on its calibrated time.
    core::PrimitiveController timedController;
    motor.stop();
    range.frontRangeMm = 1000;
    TEST_ASSERT_TRUE(timedController.start(cmd, motor, range, imu, clock.millis()));
    clock.advance(config::CELL_MS);
    timedController.update(motor, range, imu, clock.millis());           // cruise over: align phase (no wall in range)
    TEST_ASSERT_TRUE(timedController.isAligning());
    core::PrimitiveStatus st = core::PrimitiveStatus::RUNNING;
    for (int i = 0; i < 600 && st == core::PrimitiveStatus::RUNNING; ++i) {
        clock.advance(10);
        st = timedController.update(motor, range, imu, clock.millis());
    }
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(st));
}

void test_hello_ack_advertises_no_encoders() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());

    proto::Frame inFrame, outFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HELLO);
    proto::HelloMsg hello;
    inFrame.payload_len = hello.pack(inFrame.payload, sizeof(inFrame.payload));
    bool hasOut = false;
    TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
    TEST_ASSERT_TRUE(hasOut);
    proto::HelloAckMsg ack;
    TEST_ASSERT_TRUE(ack.unpack(outFrame.payload, outFrame.payload_len));
    TEST_ASSERT_EQUAL_UINT32(0x00FE, ack.capabilities);   // no ENCODERS bit; GEOMETRY (0x80) since v2.3
    TEST_ASSERT_EQUAL_UINT8(proto::PROTOCOL_MINOR_VERSION, ack.fw_version_minor);
}

/**
 * Requirement: ESTOP latches until DISARM+ARM.
 */
void test_estop_latches_until_disarm_and_arm() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    motor.encodersEnabled = true; // Robot has wheel encoders, but wheels are stuck/slipping (ticks = 0)

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());

    // Arm
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));

    // Trigger ESTOP
    sm.estop(0, clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_ESTOP), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);

    // Direct arm() attempt MUST FAIL
    TEST_ASSERT_FALSE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_ESTOP), static_cast<uint8_t>(sm.getState()));

    // Over-the-wire ARM packet MUST BE REJECTED
    proto::ArmMsg armMsg;
    armMsg.session_id = 99;
    proto::Frame inFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::ARM);
    inFrame.seq = 5;
    inFrame.payload_len = armMsg.pack(inFrame.payload, sizeof(inFrame.payload));

    proto::Frame outFrame;
    bool hasOut = false;
    TEST_ASSERT_FALSE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), outFrame.msg_id);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_ESTOP), static_cast<uint8_t>(sm.getState()));

    // Operator sends DISARM -> transitions to DISARMED, clears ESTOP latch
    sm.disarm(0, clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::DISARMED), static_cast<uint8_t>(sm.getState()));

    // Now operator sends ARM -> SUCCEEDS
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
}

/**
 * Requirement: Battery cutoff warn 7.2V disarm 7.0V with hysteresis.
 */
void test_battery_cutoff_with_hysteresis() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    motor.encodersEnabled = true; // Robot has wheel encoders, but wheels are stuck/slipping (ticks = 0)

    core::StateMachine sm(motor, range, imu, battery, clock);
    battery.batteryMv = 7400;
    sm.begin(clock.millis());

    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    // 1. Drop to 7150 mV (<= 7200 mV) -> Warning flag set, but vehicle stays ARMED
    battery.batteryMv = 7150;
    sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_TRUE(sm.getBatteryMonitor().isWarning());
    TEST_ASSERT_FALSE(sm.getBatteryMonitor().isCutoff());

    // 2. Drop to 6950 mV (<= 7000 mV) -> Cutoff triggered! Vehicle transitions to FAULT_BATTERY, motors 0
    battery.batteryMv = 6950;
    sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_BATTERY), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_TRUE(sm.getBatteryMonitor().isCutoff());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);

    // 3. Attempt to arm while below cutoff -> FAILS
    TEST_ASSERT_FALSE(sm.arm(clock.millis()));

    // 4. Voltage rises to 7100 mV (above 7000 mV cutoff, but below 7200 mV recovery threshold)
    // Hysteresis keeps cutoff active!
    battery.batteryMv = 7100;
    sm.tick(clock.millis());
    TEST_ASSERT_TRUE(sm.getBatteryMonitor().isCutoff());
    TEST_ASSERT_FALSE(sm.arm(clock.millis()));

    // 5. Voltage rises to 7250 mV (> 7200 mV recovery threshold)
    // Hysteresis clears cutoff!
    battery.batteryMv = 7250;
    sm.tick(clock.millis());
    TEST_ASSERT_FALSE(sm.getBatteryMonitor().isCutoff());
    TEST_ASSERT_FALSE(sm.getBatteryMonitor().isWarning());

    // Now arming succeeds!
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
}

/**
 * Requirement: Primitive timeout -> PRIMITIVE_FAILED.
 */
void test_primitive_timeout_triggers_failed() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    motor.encodersEnabled = true; // Robot has wheel encoders, but wheels are stuck/slipping (ticks = 0)

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    // Stalled TURN_L90 (gyro never moves): fails with TIMEOUT at 5.5 s. A timed
    // FWD_CELL with no wall ends DONE instead, so the stalled turn is the timeout case.
    proto::CmdPrimitiveMsg prim;
    prim.request_id = 101;
    prim.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::TURN_L90);
    prim.param = 0;

    proto::Frame inFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 1;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));

    proto::Frame outFrame;
    bool hasOut = false;
    TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));

    // Advance 6000 ms with 20 Hz heartbeats to keep the link alive (exceeding the 5500 ms turn deadline)
    for (int i = 0; i < 120; ++i) {
        clock.advance(50);
        proto::HeartbeatMsg hb{clock.millis()};
        inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
        inFrame.seq = 10 + i;
        inFrame.payload_len = hb.pack(inFrame.payload, sizeof(inFrame.payload));
        sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
        sm.tick(clock.millis());
    }

    // Primitive failed due to timeout
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
        static_cast<uint8_t>(sm.getPrimitiveController().getStatus())
    );
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(proto::PrimitiveFailReason::TIMEOUT),
        static_cast<uint8_t>(sm.getPrimitiveController().getFailReason())
    );
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // Verify PRIMITIVE_FAILED frame was enqueued
    proto::Frame evtFrame;
    TEST_ASSERT_TRUE(sm.popEvent(evtFrame));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED), evtFrame.msg_id);
    proto::PrimitiveFailedMsg failMsg;
    TEST_ASSERT_TRUE(failMsg.unpack(evtFrame.payload, evtFrame.payload_len));
    TEST_ASSERT_EQUAL_UINT16(101, failMsg.request_id);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::TIMEOUT), failMsg.reason);
}

/**
 * Requirement: TURN_L90 with a simulated gyro reaches 90 +- 3 deg.
 */
void test_turn_l90_converges_within_tolerance() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    motor.encodersEnabled = true; // Robot has wheel encoders, but wheels are stuck/slipping (ticks = 0)

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    // Heading starts at 0 cdeg (0.0°)
    imu.headingCdeg = 0;

    // Issue TURN_L90 primitive: positive yaw is the left-pivot direction.
    proto::CmdPrimitiveMsg prim;
    prim.request_id = 202;
    prim.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::TURN_L90);
    prim.param = 0;

    proto::Frame inFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 2;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));

    proto::Frame outFrame;
    bool hasOut = false;
    TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));

    sm.tick(clock.millis());

    // Positive yaw motor command: left negative, right positive.
    TEST_ASSERT_TRUE(motor.pwmL < 0);
    TEST_ASSERT_TRUE(motor.pwmR > 0);

    // Integrate the same TT motor / skid-steer relationship used by Gazebo.
    float headingCdeg = 0.0f;
    float appliedPwmL = 0.0f;
    float appliedPwmR = 0.0f;
    uint32_t elapsedMs = 0;
    // 3000 ms for the pivot + settle, plus the post-turn gate's documented freshness wait (batch-6 P6): this mock front sonar
    // never produces a new sample (frozen generation), so the gate waits its full TURN_GATE_FRESH_MAX_MS before deciding.
    // The tolerance assertion below is unchanged.
    while (elapsedMs < 3000 + config::TURN_GATE_FRESH_MAX_MS &&
           sm.getPrimitiveController().getStatus() == core::PrimitiveStatus::RUNNING) {
        auto wheelSpeed = [](int16_t pwm) {
            const int magnitude = std::abs(static_cast<int>(pwm));
            if (magnitude < 64) return 0.0f;
            const float duty = static_cast<float>(magnitude - 64) / (255.0f - 64.0f);
            const float rpm = duty * 200.0f * (5.4f / 6.0f);
            const float speed = rpm * (2.0f * 3.14159265f / 60.0f) * 0.0325f;
            return pwm < 0 ? -speed : speed;
        };
        auto slew = [](float applied, int16_t target) {
            const float delta = static_cast<float>(target) - applied;
            if (delta > 17.0f) return applied + 17.0f;
            if (delta < -17.0f) return applied - 17.0f;
            return static_cast<float>(target);
        };
        appliedPwmL = slew(appliedPwmL, motor.pwmL);
        appliedPwmR = slew(appliedPwmR, motor.pwmR);
        const float leftSpeed = wheelSpeed(static_cast<int16_t>(appliedPwmL));
        const float rightSpeed = wheelSpeed(static_cast<int16_t>(appliedPwmR));
        const float angularDegPerSec = (rightSpeed - leftSpeed) / 0.15f * (180.0f / 3.14159265f);
        imu.gyroZ = static_cast<int16_t>(angularDegPerSec * 100.0f);
        headingCdeg += angularDegPerSec * 100.0f * 0.01f;
        imu.headingCdeg = static_cast<int16_t>(std::lround(headingCdeg));
        clock.advance(10);
        elapsedMs += 10;
        if (elapsedMs % 50 == 0) feedHeartbeat(sm, clock.millis());
        sm.tick(clock.millis());
    }

    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED),
        static_cast<uint8_t>(sm.getPrimitiveController().getStatus())
    );
    TEST_ASSERT_INT_WITHIN(config::TURN_TOLERANCE_CDEG, 9000, imu.headingCdeg);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
}

void test_turn_timeout_is_two_times_expected_plus_margin() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    core::PrimitiveController controller;
    proto::CmdPrimitiveMsg cmd;
    cmd.request_id = 222;
    cmd.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::TURN_L90);
    cmd.param = 0;

    TEST_ASSERT_TRUE(controller.start(cmd, motor, range, imu, clock.millis()));
    const uint32_t expected90Ms = 9000 * 1000 / config::TURN_EXPECTED_RATE_CDEG_S;
    const uint32_t timeout90Ms = expected90Ms * config::TURN_TIMEOUT_MULTIPLIER +
                                 config::TURN_TIMEOUT_MARGIN_MS;
    TEST_ASSERT_EQUAL_UINT32(5500, timeout90Ms);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
        static_cast<uint8_t>(controller.update(motor, range, imu, clock.millis() + timeout90Ms - 1)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
        static_cast<uint8_t>(controller.update(motor, range, imu, clock.millis() + timeout90Ms)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::TIMEOUT),
        static_cast<uint8_t>(controller.getFailReason()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    core::PrimitiveController turn180;
    cmd.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::TURN_180);
    TEST_ASSERT_TRUE(turn180.start(cmd, motor, range, imu, clock.millis()));
    const uint32_t expected180Ms = 18000 * 1000 / config::TURN_EXPECTED_RATE_CDEG_S;
    const uint32_t timeout180Ms = expected180Ms * config::TURN_TIMEOUT_MULTIPLIER +
                                  config::TURN_TIMEOUT_MARGIN_MS;
    TEST_ASSERT_EQUAL_UINT32(10000, timeout180Ms);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
        static_cast<uint8_t>(turn180.update(motor, range, imu, clock.millis() + timeout180Ms - 1)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
        static_cast<uint8_t>(turn180.update(motor, range, imu, clock.millis() + timeout180Ms)));
}

/**
 * Requirement: FWD_CELL stops at front wall.
 */
void test_fwd_cell_stops_at_front_wall() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    motor.encodersEnabled = true; // Robot has wheel encoders, but wheels are stuck/slipping (ticks = 0)

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    // Front sonar has clear space (500 mm)
    range.frontRangeMm = 500;
    range.frontValid = true;

    // Issue FWD_CELL primitive
    proto::CmdPrimitiveMsg prim;
    prim.request_id = 303;
    prim.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL);
    prim.param = 1;

    proto::Frame inFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 3;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));

    proto::Frame outFrame;
    bool hasOut = false;
    TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_TRUE(motor.pwmL > 0);
    TEST_ASSERT_TRUE(motor.pwmR > 0);

    // Car advances, approaching wall: distance drops to 250 mm
    clock.advance(100);
    feedHeartbeat(sm, clock.millis());
    clock.advance(100);
    range.frontRangeMm = 250;
    sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
        static_cast<uint8_t>(sm.getPrimitiveController().getStatus())
    );

    // Car arrives at the destination wall (centred in the cell: FRONT_STOP_MM + lead)
    clock.advance(100);
    feedHeartbeat(sm, clock.millis());
    clock.advance(100);
    range.frontRangeMm = config::FRONT_STOP_MM;
    sm.tick(clock.millis());
    clock.advance(config::FWD_FILTER_HOLD_MS + 10);
    feedHeartbeat(sm, clock.millis());
    sm.tick(clock.millis());

    printf("FAIL_REASON: %d, STATUS: %d\n", (int)sm.getPrimitiveController().getFailReason(), (int)sm.getPrimitiveController().getStatus());
    // Front wall / obstacle detected without positive range gating: motors brake to 0, fails safely as OBSTACLE_BLOCKED
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
        static_cast<uint8_t>(sm.getPrimitiveController().getStatus())
    );
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
        static_cast<uint8_t>(sm.getPrimitiveController().getFailReason())
    );
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
}

/**
 * Requirement: TCP connection dropped mid-primitive triggers FAULT_LINK, cuts motors <= 350ms,
 * and recovery requires re-ARM.
 */
void test_link_drop_mid_primitive_and_recovery() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    motor.encodersEnabled = true; // Robot has wheel encoders, but wheels are stuck/slipping (ticks = 0)

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    // Start primitive
    proto::CmdPrimitiveMsg prim;
    prim.request_id = 404;
    prim.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL);
    prim.param = 1;

    proto::Frame inFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 1;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));

    proto::Frame outFrame;
    bool hasOut = false;
    TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_NOT_EQUAL(0, motor.pwmL);

    // Link drops mid-primitive (TCP disconnect / EOF)
    sm.notifyLinkDown(clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_LINK), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // Motion command while in FAULT_LINK is rejected
    proto::CmdWheelsMsg wheels{100, 100, 300};
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_WHEELS);
    inFrame.seq = 2;
    inFrame.payload_len = wheels.pack(inFrame.payload, sizeof(inFrame.payload));
    bool accepted = sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
    TEST_ASSERT_FALSE(accepted);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), outFrame.msg_id);

    // Recovery requires re-ARM
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
}


// ----------------------------------------------------------------------------
// Turn stall / floor / settle tests
// ----------------------------------------------------------------------------

// Pivot plant with stiction: starts only at |pwm| >= startPwm, keeps moving while
// |pwm| >= keepPwm, rate = gain * (|pwm| - 60) deg/s, first-order lag (tau 60 ms).
struct PivotPlant {
    int startPwm = 72;
    int keepPwm = 66;
    float gain = 0.8f;
    float rateCdegS = 0.0f;
    float headingCdeg = 0.0f;

    void step(int16_t pwmR, uint32_t dtMs, MockImu &imu) {
        const int mag = std::abs(static_cast<int>(pwmR));
        const bool moving = std::fabs(rateCdegS) > 100.0f;
        float target = 0.0f;
        if (mag >= (moving ? keepPwm : startPwm)) {
            target = gain * static_cast<float>(mag - 60) * 100.0f * (pwmR < 0 ? -1.0f : 1.0f);
        }
        const float a = static_cast<float>(dtMs) / (60.0f + static_cast<float>(dtMs));
        rateCdegS += (target - rateCdegS) * a;
        headingCdeg += rateCdegS * static_cast<float>(dtMs) / 1000.0f;
        imu.gyroZ = static_cast<int16_t>(rateCdegS);
        imu.headingCdeg = static_cast<int16_t>(std::lround(headingCdeg));
    }
};

static proto::CmdPrimitiveMsg turnCmd(uint8_t type) {
    proto::CmdPrimitiveMsg cmd;
    cmd.request_id = 300;
    cmd.primitive_type = type;
    cmd.param = 0;
    return cmd;
}

void test_turn_pwm_floor_applies_outside_band_even_at_zero_rate_command() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    core::PrimitiveController c;
    TEST_ASSERT_TRUE(c.start(turnCmd(static_cast<uint8_t>(proto::PrimitiveType::TURN_L90)), motor, range, imu, clock.millis()));
    // Error 40 deg, yaw rate exactly on the cascade target (rate command == 0).
    imu.headingCdeg = 5000;
    imu.gyroZ = static_cast<int16_t>(4000 * config::TURN_HEADING_KP_RATE_PER_CDEG);
    clock.advance(10);
    c.update(motor, range, imu, clock.millis());
    TEST_ASSERT_TRUE(motor.pwmR >= config::TURN_PWM_FLOOR);
    TEST_ASSERT_EQUAL_INT16(-motor.pwmR, motor.pwmL);
    // From rest: breakaway PWM, both directions.
    imu.gyroZ = 0;
    clock.advance(10);
    c.update(motor, range, imu, clock.millis());
    TEST_ASSERT_TRUE(motor.pwmR >= config::TURN_PWM_BREAKAWAY);
    imu.headingCdeg = 13000; // overshot by 40 deg -> reverse, still at least the breakaway
    clock.advance(10);
    c.update(motor, range, imu, clock.millis());
    TEST_ASSERT_TRUE(motor.pwmR <= -config::TURN_PWM_BREAKAWAY);
    TEST_ASSERT_TRUE(motor.pwmL >= config::TURN_PWM_BREAKAWAY);
}

void test_turn_stall_boost_steps_up_bounded_then_times_out_as_failure() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu; // never rotates: yaw rate 0
    core::PrimitiveController c;
    TEST_ASSERT_TRUE(c.start(turnCmd(static_cast<uint8_t>(proto::PrimitiveType::TURN_L90)), motor, range, imu, clock.millis()));
    imu.headingCdeg = 7000; // 20 deg left to go: cascade command stays below the floor
    int16_t lastPwm = 0;
    bool reachedCap = false;
    for (int i = 0; i < 1000 && c.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {
        clock.advance(10);
        c.update(motor, range, imu, clock.millis());
        if (c.getStatus() != core::PrimitiveStatus::RUNNING) break;
        TEST_ASSERT_TRUE(motor.pwmR <= config::TURN_PWM);
        TEST_ASSERT_TRUE(motor.pwmR >= lastPwm - 0); // monotone while stalled
        lastPwm = motor.pwmR;
        if (motor.pwmR == config::TURN_PWM) reachedCap = true;
        if (i == 20) TEST_ASSERT_EQUAL_INT16(0, c.getTurnPwmBoost());                     // <300 ms: no boost yet
        if (i == 40) TEST_ASSERT_TRUE(c.getTurnPwmBoost() >= config::TURN_STALL_STEP_PWM); // >300 ms: stepped up
        TEST_ASSERT_TRUE(c.getTurnPwmBoost() <= config::TURN_PWM - config::TURN_PWM_BREAKAWAY);
    }
    TEST_ASSERT_TRUE(reachedCap);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(c.getStatus()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::TIMEOUT), static_cast<uint8_t>(c.getFailReason()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
    TEST_ASSERT_TRUE(std::abs(c.getFinalTurnErrorCdeg()) > config::TURN_TOLERANCE_CDEG);
}

void test_turn_stall_boost_recovers_a_stiff_plant() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    PivotPlant plant;
    plant.startPwm = 96; // stiffer than the base breakaway (80): needs the boost
    plant.keepPwm = 90;
    core::PrimitiveController c;
    TEST_ASSERT_TRUE(c.start(turnCmd(static_cast<uint8_t>(proto::PrimitiveType::TURN_L90)), motor, range, imu, clock.millis()));
    for (int i = 0; i < 600 && c.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {
        plant.step(motor.pwmR, 10, imu);
        clock.advance(10);
        c.update(motor, range, imu, clock.millis());
    }
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(c.getStatus()));
    TEST_ASSERT_INT_WITHIN(config::TURN_TOLERANCE_CDEG, 9000, imu.headingCdeg);
}

void test_turn_settles_with_motors_off_and_reports_final_error() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    // A VALID, already-centred front reading (nominal nose gap, new sample every tick): the post-turn
    // re-centre (see MOTION.md) must not fire here, this test is about the settle itself. With the default
    // 400 mm mock reading the re-centre gate legitimately starts a 10 mm reverse creep and the primitive stays
    // RUNNING. It used to use frontValid=false; since batch-7 P-C (an INVALID front that persists two sonar
    // periods after the pivot is post-pivot evidence -> bounded back-off, approved decision Q2) a blind front is
    // no longer a "do nothing" input, so the test now pins the aligned-valid case instead.
    range.frontValid = true;
    range.frontRangeMm = config::FWD_ALIGN_TARGET_MM;
    core::PrimitiveController c;
    TEST_ASSERT_TRUE(c.start(turnCmd(static_cast<uint8_t>(proto::PrimitiveType::TURN_L90)), motor, range, imu, clock.millis()));
    imu.headingCdeg = 9000 - config::TURN_TOLERANCE_CDEG + 20; // just inside the band
    imu.gyroZ = 1500;
    clock.advance(10);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
        static_cast<uint8_t>(c.update(motor, range, imu, clock.millis())));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
    // Still coasting during the settle: motors stay off, no completion yet.
    for (uint32_t t = 0; t < config::TURN_SETTLE_MS - 10; t += 10) {
        clock.advance(10); ++range.frontSampleGen;
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
            static_cast<uint8_t>(c.update(motor, range, imu, clock.millis())));
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
    }
    imu.headingCdeg = 9000 - 150; // settled value
    imu.gyroZ = 0;
    clock.advance(10); ++range.frontSampleGen;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED),
        static_cast<uint8_t>(c.update(motor, range, imu, clock.millis())));
    TEST_ASSERT_EQUAL_INT16(150, c.getFinalTurnErrorCdeg());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
}

void test_turn_coasting_out_of_band_during_settle_resumes_instead_of_done() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    core::PrimitiveController c;
    TEST_ASSERT_TRUE(c.start(turnCmd(static_cast<uint8_t>(proto::PrimitiveType::TURN_R90)), motor, range, imu, clock.millis()));
    imu.headingCdeg = -9000 + 100;
    clock.advance(10);
    c.update(motor, range, imu, clock.millis()); // enters settle
    clock.advance(config::TURN_SETTLE_MS);
    imu.headingCdeg = -9000 + 1500; // short by 15 deg at the end of the settle
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
        static_cast<uint8_t>(c.update(motor, range, imu, clock.millis())));
    clock.advance(10);
    c.update(motor, range, imu, clock.millis());
    TEST_ASSERT_TRUE(motor.pwmL >= config::TURN_PWM_BREAKAWAY); // right pivot: left fwd
    TEST_ASSERT_TRUE(motor.pwmR <= -config::TURN_PWM_BREAKAWAY);
}

void test_turn_all_types_converge_in_band_without_overshoot_on_stiction_plant() {
    const uint8_t types[3] = {
        static_cast<uint8_t>(proto::PrimitiveType::TURN_L90),
        static_cast<uint8_t>(proto::PrimitiveType::TURN_R90),
        static_cast<uint8_t>(proto::PrimitiveType::TURN_180)};
    const float gains[3] = {0.5f, 0.8f, 1.2f};
    for (int t = 0; t < 3; ++t) {
        for (int g = 0; g < 3; ++g) {
            MockClock clock;
            MockMotor motor;
            MockRange range;
            MockImu imu;
            PivotPlant plant;
            plant.gain = gains[g];
            core::PrimitiveController c;
            TEST_ASSERT_TRUE(c.start(turnCmd(types[t]), motor, range, imu, clock.millis()));
            const int target = types[t] == static_cast<uint8_t>(proto::PrimitiveType::TURN_L90) ? 9000 :
                               types[t] == static_cast<uint8_t>(proto::PrimitiveType::TURN_R90) ? -9000 : 18000;
            float worstOvershoot = 0.0f;
            uint32_t ms = 0;
            while (c.getStatus() == core::PrimitiveStatus::RUNNING && ms < 20000) {
                plant.step(motor.pwmR, 10, imu);
                clock.advance(10);
                ms += 10;
                c.update(motor, range, imu, clock.millis());
                const float over = (target > 0 ? 1.0f : -1.0f) * (plant.headingCdeg - static_cast<float>(target));
                if (over > worstOvershoot) worstOvershoot = over;
            }
            TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(c.getStatus()));
            TEST_ASSERT_INT_WITHIN(config::TURN_TOLERANCE_CDEG, target,
                static_cast<int>(std::lround(plant.headingCdeg)));
            TEST_ASSERT_TRUE(worstOvershoot <= 600.0f); // never more than 6 deg past target
            TEST_ASSERT_TRUE(std::abs(c.getFinalTurnErrorCdeg()) <= config::TURN_TOLERANCE_CDEG);
        }
    }
}

void test_stalled_turn_surfaces_primitive_failed_timeout_never_done() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu; // wheels stalled: no yaw
    MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    proto::CmdPrimitiveMsg prim = turnCmd(static_cast<uint8_t>(proto::PrimitiveType::TURN_180));
    prim.request_id = 404;
    proto::Frame inFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 1;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));
    proto::Frame outFrame;
    bool hasOut = false;
    TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));

    int failed = 0, done = 0;
    for (int i = 0; i < 1200; ++i) { // 12 s > 10 s turn-180 deadline
        clock.advance(10);
        if (i % 5 == 0) { // 20 Hz
            proto::HeartbeatMsg hb{clock.millis()};
            inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
            inFrame.seq = static_cast<uint8_t>(10 + i);
            inFrame.payload_len = hb.pack(inFrame.payload, sizeof(inFrame.payload));
            sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
        }
        sm.tick(clock.millis());
        proto::Frame evt;
        while (sm.popEvent(evt)) {
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_DONE)) ++done;
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED)) {
                ++failed;
                proto::PrimitiveFailedMsg f;
                TEST_ASSERT_TRUE(f.unpack(evt.payload, evt.payload_len));
                TEST_ASSERT_EQUAL_UINT16(404, f.request_id);
                TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::TIMEOUT), f.reason);
            }
        }
    }
    TEST_ASSERT_EQUAL_INT(0, done);
    TEST_ASSERT_EQUAL_INT(1, failed);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
}


// Every PRIMITIVE_DONE must be followed by one CELL_OBS from a fresh sonar read
// taken after the settle delay: turns and STOP included, never after a failure.
static void runObsCase(uint8_t primType, bool expectDone) {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    range.frontRangeMm = 400; range.leftRangeMm = 400; range.rightRangeMm = 400;
    proto::CmdPrimitiveMsg prim = turnCmd(primType);
    prim.param = 1;
    proto::Frame inFrame;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 1;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));
    proto::Frame outFrame;
    bool hasOut = false;
    sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);

    int obsCount = 0, doneCount = 0;
    uint32_t doneAt = 0, obsAt = 0;
    uint8_t walls = 0, heading = 0xFF;
    for (int i = 0; i < 700; ++i) {
        clock.advance(10);
        if (i % 5 == 0) { // 20 Hz
            proto::HeartbeatMsg hb{clock.millis()};
            inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
            inFrame.seq = static_cast<uint8_t>(10 + i);
            inFrame.payload_len = hb.pack(inFrame.payload, sizeof(inFrame.payload));
            sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
        }
        // Jump the gyro onto the target so turns finish; sonar sees L+F walls
        // only once the primitive has finished (a stale pre-turn read would differ).
        if (primType == static_cast<uint8_t>(proto::PrimitiveType::TURN_L90)) imu.headingCdeg = 9000;
        if (primType == static_cast<uint8_t>(proto::PrimitiveType::TURN_R90)) imu.headingCdeg = -9000;
        if (primType == static_cast<uint8_t>(proto::PrimitiveType::TURN_180)) imu.headingCdeg = 18000;
        // Let FWD_CELL complete on open-ruler time model without false mid-move wall jump
        sm.tick(clock.millis());
        proto::Frame evt;
        while (sm.popEvent(evt)) {
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_DONE)) {
                ++doneCount; doneAt = clock.millis();
                // Walls appear after DONE: only a post-DONE sample can see them.
                range.leftRangeMm = 90; range.frontRangeMm = 120; range.rightRangeMm = 400;
            }
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::CELL_OBS)) {
                ++obsCount; obsAt = clock.millis();
                proto::CellObsMsg o;
                TEST_ASSERT_TRUE(o.unpack(evt.payload, evt.payload_len));
                walls = o.walls;
                heading = o.heading;
            }
        }
    }
    TEST_ASSERT_EQUAL_INT(expectDone ? 1 : 0, doneCount);
    TEST_ASSERT_EQUAL_INT(expectDone ? 1 : 0, obsCount);
    if (expectDone) {
        TEST_ASSERT_TRUE(obsAt - doneAt >= core::StateMachine::CELL_OBS_DELAY_MS);
        TEST_ASSERT_EQUAL_UINT8(0x03, walls); // left + front, right open
        const uint8_t expectedHeading =
            primType == static_cast<uint8_t>(proto::PrimitiveType::TURN_L90) ? 1 :
            primType == static_cast<uint8_t>(proto::PrimitiveType::TURN_R90) ? 3 :
            primType == static_cast<uint8_t>(proto::PrimitiveType::TURN_180) ? 2 : 0;
        TEST_ASSERT_EQUAL_UINT8(expectedHeading, heading);
    }
}

void test_cell_obs_follows_every_primitive_done() {
    runObsCase(static_cast<uint8_t>(proto::PrimitiveType::TURN_L90), true);
    runObsCase(static_cast<uint8_t>(proto::PrimitiveType::TURN_R90), true);
    runObsCase(static_cast<uint8_t>(proto::PrimitiveType::TURN_180), true);
    runObsCase(static_cast<uint8_t>(proto::PrimitiveType::STOP), true);
}

void test_cell_obs_after_fwd_cell_done() {
    runObsCase(static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL), true);
}

void test_no_cell_obs_after_failed_turn() {
    // Heading never moves: TURN_180 times out and must not produce a CELL_OBS.
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    proto::CmdPrimitiveMsg prim = turnCmd(static_cast<uint8_t>(proto::PrimitiveType::TURN_180));
    proto::Frame inFrame; proto::Frame outFrame; bool hasOut = false;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 1;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));
    sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
    int obs = 0, failed = 0;
    for (int i = 0; i < 1300; ++i) {
        clock.advance(10);
        if (i % 5 == 0) { // 20 Hz
            proto::HeartbeatMsg hb{clock.millis()};
            inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
            inFrame.seq = static_cast<uint8_t>(10 + i);
            inFrame.payload_len = hb.pack(inFrame.payload, sizeof(inFrame.payload));
            sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
        }
        sm.tick(clock.millis());
        proto::Frame evt;
        while (sm.popEvent(evt)) {
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::CELL_OBS)) ++obs;
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED)) ++failed;
        }
    }
    TEST_ASSERT_EQUAL_INT(1, failed);
    TEST_ASSERT_EQUAL_INT(0, obs);
}


// ----------------------------------------------------------------------------
// FWD_CELL geometry, range gating, battery compensation
// ----------------------------------------------------------------------------
static proto::CmdPrimitiveMsg fwdCmd(uint8_t cells) {
    proto::CmdPrimitiveMsg c = turnCmd(static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL));
    c.param = cells;
    return c;
}

void test_cell_constants_follow_365mm_pitch_and_single_speed_number() {
    TEST_ASSERT_EQUAL_INT16(365, config::CELL_LENGTH_MM);
    TEST_ASSERT_EQUAL_INT16(50, config::FRONT_STOP_MM); // (350 - 250) / 2
        TEST_ASSERT_UINT32_WITHIN(3, 981, config::CELL_MS); // 365 mm / 0.372 mm/ms
    TEST_ASSERT_EQUAL_INT32(372, config::CRUISE_SPEED_MM_S);
    TEST_ASSERT_UINT32_WITHIN(1, (365u * 1000u) / config::CRUISE_SPEED_MM_S, config::CELL_MS);
    TEST_ASSERT_EQUAL_UINT16(100, config::SONAR_LATENCY_MS);
    TEST_ASSERT_EQUAL_INT16(11, config::FRONT_STOP_LEAD_MM);
}

void test_fwd_cell_blocked_when_wall_closer_than_the_destination() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu;
    core::PrimitiveController c;
    range.frontRangeMm = 150; // own-cell front wall: blocked
    TEST_ASSERT_FALSE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
        static_cast<uint8_t>(c.getFailReason()));
    range.frontRangeMm = 415 + 100; // open next cell, wall one further: fine
    core::PrimitiveController c2;
    TEST_ASSERT_TRUE(c2.start(fwdCmd(1), motor, range, imu, clock.millis()));
    // Two cells with the wall only one cell away is blocked too.
    range.frontRangeMm = 415;
    core::PrimitiveController c3;
    TEST_ASSERT_FALSE(c3.start(fwdCmd(2), motor, range, imu, clock.millis()));
}

// Simulated approach: front reading closes at `speedMmS` from `startMm`, the sonar
// refreshes every 100 ms (readings repeat in between, like the real scheduler).
struct ApproachSim {
    double distMm;
    int16_t reported;
    uint32_t sinceRefreshMs = 100;
    explicit ApproachSim(double startMm) : distMm(startMm), reported(static_cast<int16_t>(startMm)) {}
    // Returns the speed implied by the last PWM (creep vs cruise) and advances 10 ms.
    void step(MockMotor &m, MockRange &r) {
        const double speed = (m.pwmL == 0 && m.pwmR == 0) ? 0.0 :
            (std::abs(m.pwmL) <= config::FWD_CREEP_PWM + 5 ? static_cast<double>(config::FWD_CREEP_SPEED_MM_S)
                                                           : static_cast<double>(config::CRUISE_SPEED_MM_S));
        distMm -= speed * 0.010;
        sinceRefreshMs += 10;
        if (sinceRefreshMs >= 100) {
            sinceRefreshMs = 0;
            reported = static_cast<int16_t>(distMm);
            r.frontSampleGen++;
        }
        r.frontRangeMm = reported;
    }
};

void test_fwd_cell_defers_midrange_block_check_until_closing_evidence() {
    // Off-axis side-wall returns can be static and much farther than the hard
    // safety distance; do not reject these solely because they are early for x3.
    {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        core::PrimitiveController c;
        range.frontRangeMm = 950;
        TEST_ASSERT_TRUE(c.start(fwdCmd(3), motor, range, imu, clock.millis()));
        for (int i = 0; i < 600 && c.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {
            clock.advance(10);
            if (i % 10 == 0) range.frontSampleGen++;     // the real sensor refreshes every ~100 ms
            c.update(motor, range, imu, clock.millis());
        }
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED),
                                static_cast<uint8_t>(c.getStatus()));
        // Cruise on the time model, then (no valid fresh sample / wall out of reach) DONE after the align wait.
        TEST_ASSERT_TRUE(c.isAligning());
        TEST_ASSERT_FALSE(c.rangeFallbackUsed());
        const uint32_t took = clock.millis() - 1000;
        TEST_ASSERT_TRUE(took >= 3 * config::CELL_MS + config::FWD_ALIGN_SETTLE_MS);
        TEST_ASSERT_TRUE(took <= 3 * config::CELL_MS + config::FWD_ALIGN_SETTLE_MS + config::FWD_ALIGN_NOVALID_MS + 50);
    }

    // A genuinely closing obstacle at the same range is detected before approach
    // reaches it, because its projected wall position is before the destination.
    {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        core::PrimitiveController c;
        ApproachSim sim(950.0f);
        range.frontRangeMm = 950;
        TEST_ASSERT_TRUE(c.start(fwdCmd(3), motor, range, imu, clock.millis()));
        for (int i = 0; i < 300 && c.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {
            sim.step(motor, range);
            clock.advance(10);
            c.update(motor, range, imu, clock.millis());
        }
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
                                static_cast<uint8_t>(c.getStatus()));
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
                                static_cast<uint8_t>(c.getFailReason()));
        // v6 judges readings in the near field only (<= 350 mm, a grazed side wall echoes at ~676 mm): it is
        // detected there, with the whole braking distance (floor 161 mm) still in front of the robot.
        TEST_ASSERT_TRUE(sim.distMm > config::FWD_FLOOR_CRUISE_MM);
    }

    // Truly close obstacles remain an immediate block, independent of move length.
    {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        core::PrimitiveController c;
        range.frontRangeMm = 200;
        TEST_ASSERT_FALSE(c.start(fwdCmd(3), motor, range, imu, clock.millis()));
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
                                static_cast<uint8_t>(c.getFailReason()));
    }
}



void test_fwd_cell_false_range_gate_from_grazed_side_wall_is_ignored() {
    // Open corridor: the front sonar grazes a side wall and reads a flat ~1326 mm.
    const uint8_t cellCounts[2] = {3, 1};
    for (int k = 0; k < 2; ++k) {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        core::PrimitiveController c;
        range.frontRangeMm = 1326;
        TEST_ASSERT_TRUE(c.start(fwdCmd(cellCounts[k]), motor, range, imu, clock.millis()));
        const uint32_t total = cellCounts[k] * config::CELL_MS;
        for (uint32_t t = 10; t < total; t += 10) {
            clock.advance(10);
            range.frontRangeMm = 1326 + ((t / 100) % 2 ? 1 : -1); // noisy, not closing
            TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
                static_cast<uint8_t>(c.update(motor, range, imu, clock.millis())));
            TEST_ASSERT_FALSE(c.isAligning());
        }
        core::PrimitiveStatus st = core::PrimitiveStatus::RUNNING;
        for (int i = 0; i < 600 && st == core::PrimitiveStatus::RUNNING; ++i) {     // past the timed end: align wait
            clock.advance(10); range.frontRangeMm = 1326 + (i % 2 ? 1 : -1); range.frontSampleGen++;
            st = c.update(motor, range, imu, clock.millis());
        }
        // Time end with no wall of the destination cell found is DONE, never FAILED/TIMEOUT, and never aligns on a far echo.
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(st));
        TEST_ASSERT_FALSE(c.rangeFallbackUsed());
        TEST_ASSERT_EQUAL_UINT8(0, c.getAlignIterations());
    }
}



void test_fwd_cell_open_ahead_uses_time_and_battery_compensation() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu;
    range.frontRangeMm = 1500; // beyond the window: time-gated
    core::PrimitiveController c;
    c.setBatteryMv(config::REF_BATTERY_MV);
    TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
    TEST_ASSERT_FALSE(c.isAligning());
    TEST_ASSERT_EQUAL_UINT32(config::CELL_MS, c.getCellMs());
    clock.advance(config::CELL_MS - 1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
        static_cast<uint8_t>(c.update(motor, range, imu, clock.millis())));
    TEST_ASSERT_FALSE(c.isAligning());
    TEST_ASSERT_TRUE(motor.pwmL > 0);                 // still cruising one ms before the time end
    clock.advance(1);
    c.update(motor, range, imu, clock.millis());      // cruise over: motors cut, align phase (settle) starts
    TEST_ASSERT_TRUE(c.isAligning());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);

    core::PrimitiveController low;   // sagged pack: slower, so longer
    low.setBatteryMv(6600);
    TEST_ASSERT_TRUE(low.start(fwdCmd(1), motor, range, imu, clock.millis()));
    TEST_ASSERT_UINT32_WITHIN(3, config::CELL_MS * 7400 / 6600, low.getCellMs());
    core::PrimitiveController high;  // full pack: faster, so shorter
    high.setBatteryMv(8400);
    TEST_ASSERT_TRUE(high.start(fwdCmd(1), motor, range, imu, clock.millis()));
    TEST_ASSERT_UINT32_WITHIN(3, config::CELL_MS * 7400 / 8400, high.getCellMs());
    core::PrimitiveController bad;   // implausible reading is clamped
    bad.setBatteryMv(2000);
    TEST_ASSERT_TRUE(bad.start(fwdCmd(1), motor, range, imu, clock.millis()));
    TEST_ASSERT_UINT32_WITHIN(2, config::CELL_MS * 1250 / 1000, bad.getCellMs());
}


// ----------------------------------------------------------------------------
// Link loss mid-primitive: motors cut inside the 350 ms bound, LINK_LOST, re-ARM
// ----------------------------------------------------------------------------
static void runLinkLossCase(uint8_t primType) {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    range.frontRangeMm = 1500; // open ahead: timed FWD_CELL

    proto::CmdPrimitiveMsg prim = turnCmd(primType);
    prim.request_id = 909;
    prim.param = 1;
    proto::Frame inFrame, outFrame;
    bool hasOut = false;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 1;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));
    TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));

    // 10 Hz heartbeats for 300 ms, then silence (last frame at lastFrameMs).
    uint32_t lastFrameMs = clock.millis();
    for (int i = 0; i < 30; ++i) {
        clock.advance(10);
        if (i % 5 == 0) { // 20 Hz
            proto::HeartbeatMsg hb{clock.millis()};
            inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::HEARTBEAT);
            inFrame.seq = static_cast<uint8_t>(10 + i);
            inFrame.payload_len = hb.pack(inFrame.payload, sizeof(inFrame.payload));
            sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
            lastFrameMs = clock.millis();
        }
        sm.tick(clock.millis());
    }
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_TRUE(motor.pwmL != 0 || motor.pwmR != 0);

    uint32_t cutMs = 0;
    for (int i = 0; i < 40; ++i) {
        clock.advance(10);
        sm.tick(clock.millis());
        if (motor.pwmL == 0 && motor.pwmR == 0) { cutMs = clock.millis() - lastFrameMs; break; }
    }
    TEST_ASSERT_TRUE(cutMs > 0);
    TEST_ASSERT_TRUE(cutMs >= core::Watchdog::TIMEOUT_MS && cutMs <= core::Watchdog::TIMEOUT_MS + 30);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_LINK), static_cast<uint8_t>(sm.getState()));

    int failed = 0, done = 0;
    proto::Frame evt;
    while (sm.popEvent(evt)) {
        if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_DONE)) ++done;
        if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED)) {
            ++failed;
            proto::PrimitiveFailedMsg f;
            TEST_ASSERT_TRUE(f.unpack(evt.payload, evt.payload_len));
            TEST_ASSERT_EQUAL_UINT16(909, f.request_id);
            TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::LINK_LOST), f.reason);
        }
    }
    TEST_ASSERT_EQUAL_INT(1, failed);
    TEST_ASSERT_EQUAL_INT(0, done);

    // Stays off for the rest of the old primitive and needs an explicit re-ARM.
    for (int i = 0; i < 150; ++i) {
        clock.advance(10);
        sm.tick(clock.millis());
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
        TEST_ASSERT_FALSE(sm.popEvent(evt)); // no CELL_OBS / DONE for the aborted move
    }
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_LINK), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
}

void test_link_loss_mid_fwd_cell_cuts_motors_with_link_lost() {
    runLinkLossCase(static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL));
}

void test_link_loss_mid_turn_cuts_motors_with_link_lost() {
    runLinkLossCase(static_cast<uint8_t>(proto::PrimitiveType::TURN_180));
}

void test_tcp_drop_mid_primitive_reports_link_lost() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    range.frontRangeMm = 1500;
    proto::CmdPrimitiveMsg prim = turnCmd(static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL));
    prim.request_id = 910; prim.param = 1;
    proto::Frame inFrame, outFrame; bool hasOut = false;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 1;
    inFrame.payload_len = prim.pack(inFrame.payload, sizeof(inFrame.payload));
    sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
    clock.advance(50);
    sm.tick(clock.millis());
    sm.notifyLinkDown(clock.millis());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    proto::Frame evt;
    TEST_ASSERT_TRUE(sm.popEvent(evt));
    proto::PrimitiveFailedMsg f;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED), evt.msg_id);
    TEST_ASSERT_TRUE(f.unpack(evt.payload, evt.payload_len));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::LINK_LOST), f.reason);
}


// ----------------------------------------------------------------------------
// Absolute heading, robust walls, noisy range gating, distance anchor
// ----------------------------------------------------------------------------
struct Lcg {
    uint32_t state;
    explicit Lcg(uint32_t seed) : state(seed * 2654435761u + 12345u) {}
    float uniform() { state = state * 1664525u + 1013904223u; return static_cast<float>(state >> 8) / 16777216.0f; }
    float gauss() { // sum of 12 uniforms, sigma 1
        float a = 0; for (int i = 0; i < 12; ++i) a += uniform(); return a - 6.0f; }
};

// Range with ground truth + Gaussian noise + dropout, a fresh draw on every read.
class NoisyRange : public core::IRange {
public:
    int16_t frontTrue = 1500, leftTrue = 100, rightTrue = 100;
    float sigma = 20.0f, dropout = 0.25f;
    bool leftDead = false, rightDead = false, frontDead = false;
    Lcg rng;
    explicit NoisyRange(uint32_t seed) : rng(seed) {}
    uint32_t frontGen = 1;
    uint32_t getFrontSampleGeneration() const override { return frontGen; }
    void read(int16_t truth, bool dead, int16_t &mm, bool &valid) {
        if (dead || rng.uniform() < dropout) { mm = 0; valid = false; return; }
        mm = static_cast<int16_t>(std::lround(truth + sigma * rng.gauss()));
        valid = mm > 0 && mm < 4000;
        frontGen++;
    }
    void getFrontSonar(int16_t &mm, bool &v) override { read(frontTrue, frontDead, mm, v); }
    void getLeftSonar(int16_t &mm, bool &v) override { read(leftTrue, leftDead, mm, v); }
    void getRightSonar(int16_t &mm, bool &v) override { read(rightTrue, rightDead, mm, v); }
};

void test_turns_target_absolute_cardinals_and_never_accumulate_error() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu;
    core::PrimitiveController c;
    c.setHeadingReference(0);
    imu.headingCdeg = 700; // 7 deg off the cardinal before the first turn
    TEST_ASSERT_TRUE(c.start(turnCmd(static_cast<uint8_t>(proto::PrimitiveType::TURN_L90)), motor, range, imu, clock.millis()));
    PivotPlant plant;
    plant.headingCdeg = 700;
    for (int i = 0; i < 1500 && c.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {
        plant.step(motor.pwmR, 10, imu); clock.advance(10); c.update(motor, range, imu, clock.millis());
    }
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(c.getStatus()));
    // Relative +90 would end at 97 deg; absolute ends within the +-3 deg band of 90.
    TEST_ASSERT_INT_WITHIN(config::TURN_TOLERANCE_CDEG, 9000, imu.headingCdeg);

    // 40 mixed turns: heading error vs the true cardinal never grows.
    const uint8_t seq[4] = {static_cast<uint8_t>(proto::PrimitiveType::TURN_L90),
                            static_cast<uint8_t>(proto::PrimitiveType::TURN_R90),
                            static_cast<uint8_t>(proto::PrimitiveType::TURN_L90),
                            static_cast<uint8_t>(proto::PrimitiveType::TURN_180)};
    int idx = 1; // current cardinal index (90 deg)
    for (int n = 0; n < 40; ++n) {
        const uint8_t type = seq[n % 4];
        idx += type == seq[0] ? 1 : type == seq[1] ? -1 : 2;
        core::PrimitiveController t;
        t.setHeadingReference(0);
        TEST_ASSERT_TRUE(t.start(turnCmd(type), motor, range, imu, clock.millis()));
        for (int i = 0; i < 2500 && t.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {
            plant.step(motor.pwmR, 10, imu);
            if (plant.headingCdeg > 18000.0f) { plant.headingCdeg -= 36000.0f; }
            if (plant.headingCdeg < -18000.0f) { plant.headingCdeg += 36000.0f; }
            imu.headingCdeg = static_cast<int16_t>(std::lround(plant.headingCdeg));
            clock.advance(10); t.update(motor, range, imu, clock.millis());
        }
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.getStatus()));
        const int target = ((idx % 4) + 4) % 4 * 9000;
        int err = (static_cast<int>(imu.headingCdeg) - target) % 36000;
        if (err > 18000) err -= 36000;
        if (err < -18000) err += 36000;
        TEST_ASSERT_TRUE(std::abs(err) <= config::TURN_TOLERANCE_CDEG);
    }
}

void test_arm_sets_heading_reference_and_rearm_after_fault_keeps_it() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    imu.headingCdeg = 4000;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_INT16(4000, sm.getPrimitiveController().getHeadingReference());
    imu.headingCdeg = 9100;
    sm.notifyLinkDown(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis())); // from FAULT_LINK: frame kept
    TEST_ASSERT_EQUAL_INT16(4000, sm.getPrimitiveController().getHeadingReference());
    sm.disarm(0, clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis())); // from DISARMED: new frame
    TEST_ASSERT_EQUAL_INT16(9100, sm.getPrimitiveController().getHeadingReference());
}

static uint8_t emitCellObsHeading(core::StateMachine &sm, MockClock &clock,
                                  MockImu &imu, uint8_t seq) {
    proto::CmdPrimitiveMsg stop = turnCmd(static_cast<uint8_t>(proto::PrimitiveType::STOP));
    proto::Frame inFrame, outFrame;
    bool hasOut = false;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = seq;
    inFrame.payload_len = stop.pack(inFrame.payload, sizeof(inFrame.payload));
    sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);

    uint8_t heading = 0xFF;
    for (int i = 0; i < 100 && heading == 0xFF; ++i) {
        clock.advance(10);
        if (i % 5 == 0) feedHeartbeat(sm, clock.millis());
        sm.tick(clock.millis());
        proto::Frame evt;
        while (sm.popEvent(evt)) {
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::CELL_OBS)) {
                proto::CellObsMsg obs;
                TEST_ASSERT_TRUE(obs.unpack(evt.payload, evt.payload_len));
                heading = obs.heading;
            }
        }
    }
    return heading;
}

void test_cell_obs_publishes_arm_relative_ccw_cardinal_index() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    imu.headingCdeg = 17900;
    TEST_ASSERT_TRUE(sm.arm(clock.millis())); // ref just below +180: wrap must work

    // Wrapped yaw deltas map to signed nearest cardinal k, then modulo 4.
    const int16_t yaws[] = {17900, -9100, -100, 8900};
    const uint8_t expected[] = {0, 1, 2, 3};
    for (uint8_t i = 0; i < 4; ++i) {
        imu.headingCdeg = yaws[i];
        TEST_ASSERT_EQUAL_UINT8(expected[i], emitCellObsHeading(sm, clock, imu, i + 1));
    }
    // Nearest-cardinal boundaries use half-away-from-zero ties in the wrapped delta.
    imu.headingCdeg = -13601; // +44.99 deg from ref -> k=0
    TEST_ASSERT_EQUAL_UINT8(0, emitCellObsHeading(sm, clock, imu, 5));
    imu.headingCdeg = -13600; // +45.00 deg -> k=+1
    TEST_ASSERT_EQUAL_UINT8(1, emitCellObsHeading(sm, clock, imu, 6));
    imu.headingCdeg = 13400; // -45.00 deg -> k=-1 mod 4 = 3
    TEST_ASSERT_EQUAL_UINT8(3, emitCellObsHeading(sm, clock, imu, 7));

    // Fault re-ARM retains the ARM frame; a fresh DISARM -> ARM captures a new one.
    sm.notifyLinkDown(clock.millis());
    imu.headingCdeg = 8900;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(3, emitCellObsHeading(sm, clock, imu, 8));
    sm.disarm(0, clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(0, emitCellObsHeading(sm, clock, imu, 9));
}

void test_fwd_cell_holds_the_absolute_cardinal_not_the_start_heading() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu;
    core::PrimitiveController c;
    c.setHeadingReference(0);
    imu.headingCdeg = 600; // 6 deg left of north
    range.frontRangeMm = 1500;
    range.leftRangeMm = 400; range.rightRangeMm = 400; // no side walls
    TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
    clock.advance(20);
    c.update(motor, range, imu, clock.millis());
    TEST_ASSERT_TRUE(motor.pwmL > motor.pwmR); // steer right, back to the cardinal
    // Facing 84 deg (almost east): holds east (cardinal 90), steering left.
    core::PrimitiveController e;
    e.setHeadingReference(0);
    imu.headingCdeg = 8400;
    TEST_ASSERT_TRUE(e.start(fwdCmd(1), motor, range, imu, clock.millis()));
    clock.advance(20);
    e.update(motor, range, imu, clock.millis());
    TEST_ASSERT_TRUE(motor.pwmR > motor.pwmL);
}

// --- Side-wall parallelism: a gyro bias is folded into the heading reference.
static void runWallYawSim(float biasDeg, float sigmaMm, uint32_t seed, int16_t &refOut, float &trueYawDegOut) {
    MockClock clock; MockMotor motor; MockImu imu;
    NoisyRange range(seed);
    range.sigma = sigmaMm; range.dropout = sigmaMm > 0 ? 0.25f : 0.0f;
    range.frontTrue = 1500;
    core::PrimitiveController c;
    c.setHeadingReference(0);
    TEST_ASSERT_TRUE(c.start(fwdCmd(3), motor, range, imu, clock.millis()));
    float trueYawDeg = 0.0f, lateralMm = 0.0f;
    imu.headingCdeg = static_cast<int16_t>(std::lround((trueYawDeg + biasDeg) * 100.0f));
    for (int i = 0; i < 280 && c.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {
        const float yawRate = static_cast<float>(motor.pwmR - motor.pwmL) * 0.4f; // deg/s per PWM difference
        trueYawDeg += yawRate * 0.01f;
        lateralMm += config::CRUISE_SPEED_MM_S * 0.01f * std::sin(trueYawDeg * 3.14159265f / 180.0f);
        range.leftTrue = static_cast<int16_t>(std::lround(100.0f - lateralMm));
        range.rightTrue = static_cast<int16_t>(std::lround(100.0f + lateralMm));
        imu.headingCdeg = static_cast<int16_t>(std::lround((trueYawDeg + biasDeg) * 100.0f));
        clock.advance(10);
        c.update(motor, range, imu, clock.millis());
    }
    refOut = c.getHeadingReference();
    trueYawDegOut = trueYawDeg;
}

void test_both_side_walls_fold_gyro_bias_into_heading_reference() {
    int16_t ref = 0; float yaw = 0;
    runWallYawSim(4.0f, 0.0f, 1, ref, yaw);
    // Gyro reads 4 deg high: wall parallelism pulls the cardinal reference toward +4 deg.
    TEST_ASSERT_TRUE(ref > 150 && ref <= config::WALL_YAW_MAX_TOTAL_CDEG);
    TEST_ASSERT_TRUE(std::fabs(yaw) < 3.0f);
    // No bias: reference stays put.
    runWallYawSim(0.0f, 0.0f, 2, ref, yaw);
    TEST_ASSERT_TRUE(std::abs(ref) < 60);
    // With 20 mm sonar noise + 25% dropout it never drifts the wrong way by much.
    for (uint32_t seed = 1; seed <= 6; ++seed) {
        runWallYawSim(0.0f, 20.0f, seed, ref, yaw);
        TEST_ASSERT_TRUE(std::abs(ref) <= config::WALL_YAW_MAX_TOTAL_CDEG);
    }
    // One wall missing: no correction at all.
    {
        MockClock clock; MockMotor motor; MockImu imu; MockRange range;
        range.frontRangeMm = 1500; range.leftRangeMm = 100; range.rightRangeMm = 800;
        core::PrimitiveController c;
        TEST_ASSERT_TRUE(c.start(fwdCmd(3), motor, range, imu, clock.millis()));
        imu.headingCdeg = 300;
        for (int i = 0; i < 200; ++i) { clock.advance(10); c.update(motor, range, imu, clock.millis()); }
        TEST_ASSERT_EQUAL_INT16(0, c.getHeadingReference());
    }
}

// --- R1 lateral PD wall-centering during FWD_CELL cruise (LATERAL-PD-DRAFT.md 4.1; sign fixed against
// the proven P-only code: pwmL = CRUISE - totalCorr, pwmR = CRUISE + totalCorr, so a POSITIVE
// centerCorr speeds the RIGHT wheel and yaws LEFT, away from the nearer wall).
// Plant model mirrors runWallYawSim: yaw rate 0.4 deg/s per PWM of differential, lateral drift
// = cruise speed * sin(yaw); side gaps follow the lateral offset (left gap = 100 + x, right = 100 - x
// for x = displacement toward the right wall).
static float lateralPdStep(MockClock &clock, MockMotor &motor, MockRange &range, MockImu &imu,
                           core::PrimitiveController &c, float &xMm, float &yawDeg) {
    const float yawRate = static_cast<float>(motor.pwmR - motor.pwmL) * 0.4f;   // deg/s
    yawDeg += yawRate * 0.01f;
    xMm -= config::CRUISE_SPEED_MM_S * 0.01f * std::sin(yawDeg * 3.14159265f / 180.0f);
    range.leftRangeMm = static_cast<int16_t>(std::lround(100.0f + xMm));
    range.rightRangeMm = static_cast<int16_t>(std::lround(100.0f - xMm));
    clock.advance(10);
    c.update(motor, range, imu, clock.millis());
    return xMm;
}

void test_lateral_pd_dual_wall_convergence() {
    // +25 mm toward the RIGHT wall (L=125, R=75): must yaw LEFT (pwmR > pwmL) and settle |x| <= 4 mm.
    // F1 cascade horizon: the dual-wall error 2x = 50 mm saturates the 8 deg offset, so the lateral
    // slew is v*sin(8 deg) = 372*0.139 ~ 52 mm/s -> nulling 25 mm takes >= 25/52 ~ 0.48 s ~ 0.5 cell
    // of travel; one cell (0.97 s) suffices with margin once the yaw-hold lags and the D term are
    // paid. The loop runs the whole 2-cell cruise (~1.94 s, 190 ticks) - the tolerance is NOT loosened.
    MockClock clock; MockMotor motor; MockRange range; MockImu imu;
    range.frontRangeMm = 1500;
    range.leftRangeMm = 125; range.rightRangeMm = 75;
    core::PrimitiveController c;
    c.setHeadingReference(0);
    TEST_ASSERT_TRUE(c.start(fwdCmd(2), motor, range, imu, clock.millis()));
    clock.advance(20);
    c.update(motor, range, imu, clock.millis());
    TEST_ASSERT_TRUE(motor.pwmR > motor.pwmL);              // steer left, away from the right wall
    float x = 25.0f, yaw = 0.0f;
    float xAfterOneCell = 25.0f;
    for (int i = 0; i < 190 && c.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {
        lateralPdStep(clock, motor, range, imu, c, x, yaw);
        if (i == 96) xAfterOneCell = x;                     // ~one cell of cruise (CELL_MS ~ 971 ms)
    }
    char msg[96]; snprintf(msg, sizeof(msg), "x after 1 cell %.2f, final %.2f", xAfterOneCell, x);
    printf("  lateral pd convergence: %s\n", msg);
    TEST_ASSERT_TRUE_MESSAGE(xAfterOneCell <= 10.0f, msg);  // one cell nulls most of the offset
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(x) <= 4.0f, msg);    // settled on the centreline by cruise end
}

void test_lateral_pd_single_wall_tracking() {
    {   // left wall only (L=80, right open/invalid): too close to the LEFT wall -> yaw RIGHT
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        range.frontRangeMm = 1500;
        range.leftRangeMm = 80; range.rightRangeMm = 450; range.rightValid = false;
        core::PrimitiveController c;
        c.setHeadingReference(0);
        TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
        clock.advance(20);
        c.update(motor, range, imu, clock.millis());
        TEST_ASSERT_TRUE(motor.pwmL > motor.pwmR);
    }
    {   // right wall only (R=80): too close to the RIGHT wall -> yaw LEFT
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        range.frontRangeMm = 1500;
        range.rightRangeMm = 80; range.leftRangeMm = 450; range.leftValid = false;
        core::PrimitiveController c;
        c.setHeadingReference(0);
        TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
        clock.advance(20);
        c.update(motor, range, imu, clock.millis());
        TEST_ASSERT_TRUE(motor.pwmR > motor.pwmL);
    }
}

void test_lateral_pd_clamp_and_yaw_authority_cap() {
    {   // F1 cascade clamp: the demanded HEADING OFFSET saturates at SIDE_CENTER_MAX_YAW_CDEG, so two
        // different saturating lateral errors (L/R = 50/200 and 60/190) command IDENTICAL PWMs.
        int16_t pwmL_a = 0, pwmR_a = 0, pwmL_b = 0, pwmR_b = 0;
        {
            MockClock clock; MockMotor motor; MockRange range; MockImu imu;
            range.frontRangeMm = 1500;
            range.leftRangeMm = 50; range.rightRangeMm = 200;
            core::PrimitiveController c;
            c.setHeadingReference(0);
            TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
            clock.advance(20);
            c.update(motor, range, imu, clock.millis());
            pwmL_a = motor.pwmL; pwmR_a = motor.pwmR;
        }
        {
            MockClock clock; MockMotor motor; MockRange range; MockImu imu;
            range.frontRangeMm = 1500;
            range.leftRangeMm = 60; range.rightRangeMm = 190;   // also saturating (e = -150, -130 -> both > cap)
            core::PrimitiveController c;
            c.setHeadingReference(0);
            TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
            clock.advance(20);
            c.update(motor, range, imu, clock.millis());
            pwmL_b = motor.pwmL; pwmR_b = motor.pwmR;
        }
        TEST_ASSERT_EQUAL_INT16(pwmL_a, pwmL_b);
        TEST_ASSERT_EQUAL_INT16(pwmR_a, pwmR_b);
        TEST_ASSERT_TRUE(pwmL_a > pwmR_a);                  // the saturated demand steers away from the left wall
    }
    {   // heading error 9 deg (> 8 deg cap): lateral trim fully yields to the heading-hold:
        // the PWMs equal a run with NO side walls at the same heading error.
        int16_t pwmL_yaw = 0, pwmR_yaw = 0, pwmL_ref = 0, pwmR_ref = 0;
        {
            MockClock clock; MockMotor motor; MockRange range; MockImu imu;
            range.frontRangeMm = 1500;
            range.leftRangeMm = 50; range.rightRangeMm = 200;   // would demand max trim
            imu.headingCdeg = 900;
            core::PrimitiveController c;
            c.setHeadingReference(0);
            TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
            clock.advance(20);
            c.update(motor, range, imu, clock.millis());
            pwmL_yaw = motor.pwmL; pwmR_yaw = motor.pwmR;
        }
        {
            MockClock clock; MockMotor motor; MockRange range; MockImu imu;
            range.frontRangeMm = 1500;
            range.leftRangeMm = 400; range.rightRangeMm = 400;  // open: no lateral statement
            imu.headingCdeg = 900;
            core::PrimitiveController c;
            c.setHeadingReference(0);
            TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
            clock.advance(20);
            c.update(motor, range, imu, clock.millis());
            pwmL_ref = motor.pwmL; pwmR_ref = motor.pwmR;
        }
        TEST_ASSERT_EQUAL_INT16(pwmL_ref, pwmL_yaw);
        TEST_ASSERT_EQUAL_INT16(pwmR_ref, pwmR_yaw);
    }
}

void test_lateral_pd_doorway_dropout_guard() {
    // Right sonar steps 105 -> 450 (a doorway): the D-spike is suppressed, so the controller output
    // immediately after the step EQUALS the output of a run where the right wall was absent all
    // along (the steady single-wall demand) - no transient toward/away from the opening.
    int16_t pwmL_step = 0, pwmR_step = 0, pwmL_clean = 0, pwmR_clean = 0;
    {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        range.frontRangeMm = 1500;
        range.leftRangeMm = 105; range.rightRangeMm = 105;
        core::PrimitiveController c;
        c.setHeadingReference(0);
        TEST_ASSERT_TRUE(c.start(fwdCmd(2), motor, range, imu, clock.millis()));
        clock.advance(20);
        c.update(motor, range, imu, clock.millis());             // dual-wall: e = 0, no offset
        range.rightRangeMm = 450;                                // the doorway: right wall drops out
        clock.advance(10);
        c.update(motor, range, imu, clock.millis());
        pwmL_step = motor.pwmL; pwmR_step = motor.pwmR;
    }
    {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        range.frontRangeMm = 1500;
        range.leftRangeMm = 105; range.rightRangeMm = 450;       // same world, no step to cross
        core::PrimitiveController c;
        c.setHeadingReference(0);
        TEST_ASSERT_TRUE(c.start(fwdCmd(2), motor, range, imu, clock.millis()));
        clock.advance(20);
        c.update(motor, range, imu, clock.millis());
        clock.advance(10);
        c.update(motor, range, imu, clock.millis());
        pwmL_clean = motor.pwmL; pwmR_clean = motor.pwmR;
    }
    TEST_ASSERT_EQUAL_INT16(pwmL_clean, pwmL_step);
    TEST_ASSERT_EQUAL_INT16(pwmR_clean, pwmR_step);
}

void test_lateral_pd_malformed_side_readings_stay_bounded() {
    // Adversarial (LATERAL-PD-DRAFT 4.2): negative / jittering side packets must never produce an
    // unbounded or sign-flipped trim: the PWM differential stays within heading-hold +- the clamp.
    const int16_t junk[5] = {-5, 0, 3, -300, 12000 >> 4};   // negative, zero, sub-deadband, big-negative, large
    for (int16_t lv : junk) {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        range.frontRangeMm = 1500;
        range.leftRangeMm = lv; range.leftValid = true;
        range.rightRangeMm = 100; range.rightValid = true;
        core::PrimitiveController c;
        c.setHeadingReference(0);
        TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
        clock.advance(20);
        c.update(motor, range, imu, clock.millis());
        const int16_t d = motor.pwmL - motor.pwmR;
        const int16_t maxD = 2 * static_cast<int16_t>(config::SIDE_CENTER_MAX_YAW_CDEG * config::FWD_HEADING_KP_PWM_PER_CDEG);  // 8 deg cap through the yaw-hold
        char msg[96]; snprintf(msg, sizeof(msg), "left=%d: pwmL=%d pwmR=%d d=%d", (int)lv, (int)motor.pwmL, (int)motor.pwmR, (int)d);
        TEST_ASSERT_TRUE_MESSAGE(d >= -maxD, msg);   // bounded both ways by the 8 deg heading-offset cap
        TEST_ASSERT_TRUE_MESSAGE(d <= maxD, msg);
        TEST_ASSERT_TRUE_MESSAGE(motor.pwmL >= 0 && motor.pwmL <= 255 && motor.pwmR >= 0 && motor.pwmR <= 255, msg);
    }
    // Rapid jitter on one side (5 mm flips every tick): the D term must not run away; PWM stays in range.
    {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu;
        range.frontRangeMm = 1500;
        range.leftRangeMm = 100; range.rightRangeMm = 100;
        core::PrimitiveController c;
        c.setHeadingReference(0);
        TEST_ASSERT_TRUE(c.start(fwdCmd(2), motor, range, imu, clock.millis()));
        clock.advance(20);
        c.update(motor, range, imu, clock.millis());
        // +-5 mm flips at the SONAR CADENCE (every 12 ticks = 120 ms; the HAL median cannot change
        // faster than the sensor fires - tick-rate flips were unphysical). A 20 mm dual-wall swing per
        // cadence drives the D term (2.0 cdeg/(mm/s) * 167 mm/s ~ 333 cdeg) on top of the P term
        // (~80 cdeg): the offset stays far under the 8 deg cap, the PWMs stay in range, and the
        // waggle alternates sign every 120 ms (net ~zero heading change) - bounded, never runaway.
        for (int i = 0; i < 240 && c.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {
            range.leftRangeMm = ((i / 12) % 2) ? 95 : 105;  // +-5 mm at the sonar cadence
            clock.advance(10);
            c.update(motor, range, imu, clock.millis());
            TEST_ASSERT_TRUE(motor.pwmL >= 0 && motor.pwmL <= 255 && motor.pwmR >= 0 && motor.pwmR <= 255);
            TEST_ASSERT_TRUE(std::abs(motor.pwmL - motor.pwmR) <=
                             2 * static_cast<int16_t>(config::SIDE_CENTER_MAX_YAW_CDEG *
                                                      config::FWD_HEADING_KP_PWM_PER_CDEG));
        }
    }
}

void test_lateral_pd_acoustic_deadband_guard() {
    // Left sonar inside the ringdown deadband (25 mm < 35 mm): the reading is INVALID, not zero.
    // With the right wall at the target distance the trim must not steer INTO the dead-zone wall.
    MockClock clock; MockMotor motor; MockRange range; MockImu imu;
    range.frontRangeMm = 1500;
    range.leftRangeMm = 25; range.rightRangeMm = 100;
    core::PrimitiveController c;
    c.setHeadingReference(0);
    TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
    clock.advance(20);
    c.update(motor, range, imu, clock.millis());
    TEST_ASSERT_TRUE(motor.pwmL <= motor.pwmR);   // never yaw left, into the wall that is 25 mm away
}

// --- CELL_OBS from the median of several sonar cycles
static proto::CellObsMsg runObsWithNoise(NoisyRange &range, bool &got) {
    MockClock clock; MockMotor motor; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    const float s = range.sigma, d = range.dropout;
    const int16_t ft = range.frontTrue;
    range.sigma = 0.0f; range.dropout = 0.0f; range.frontTrue = 1000; // clear front for ARM's safety check
    sm.arm(clock.millis());
    range.sigma = s; range.dropout = d; range.frontTrue = ft;
    proto::CmdPrimitiveMsg stop = turnCmd(static_cast<uint8_t>(proto::PrimitiveType::STOP));
    proto::Frame inFrame, outFrame; bool hasOut = false;
    inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
    inFrame.seq = 1;
    inFrame.payload_len = stop.pack(inFrame.payload, sizeof(inFrame.payload));
    sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
    proto::CellObsMsg result;
    got = false;
    for (int i = 0; i < 400 && !got; ++i) {
        clock.advance(10);
        if (i % 5 == 0) feedHeartbeat(sm, clock.millis());
        sm.tick(clock.millis());
        proto::Frame evt;
        while (sm.popEvent(evt)) {
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::CELL_OBS)) {
                TEST_ASSERT_TRUE(result.unpack(evt.payload, evt.payload_len));
                got = true;
            }
        }
    }
    return result;
}

void test_cell_obs_survives_noise_20mm_and_25pct_dropout() {
    int wrong = 0, unknown = 0, total = 0;
    for (uint32_t seed = 1; seed <= 60; ++seed) {
        NoisyRange range(seed);
        const bool f = seed % 2, l = (seed / 2) % 2, r = (seed / 4) % 2;
        range.frontTrue = f ? 90 : 700;   // front wall ~9 cm ahead (centred cell: 50 mm)
        range.leftTrue = l ? 95 : 260;
        range.rightTrue = r ? 105 : 260;
        range.sigma = 20.0f; range.dropout = 0.25f;
        bool got = false;
        const proto::CellObsMsg o = runObsWithNoise(range, got);
        TEST_ASSERT_TRUE(got);
        ++total;
        const uint8_t unk = o.walls & 0x38;
        if (unk) ++unknown;
        const uint8_t expect = (l ? 1 : 0) | (f ? 2 : 0) | (r ? 4 : 0);
        if ((o.walls & 0x07) != expect && !unk) ++wrong;
    }
    TEST_ASSERT_EQUAL_INT(0, wrong);
    TEST_ASSERT_TRUE(unknown <= 2); // the sampler keeps going until 5 valid per side
    TEST_ASSERT_EQUAL_INT(60, total);
}

void test_cell_obs_marks_dead_side_unknown_and_ignores_invalid_readings() {
    NoisyRange range(7);
    range.frontTrue = 700; range.leftTrue = 95; range.rightTrue = 100;
    range.sigma = 0.0f; range.dropout = 0.0f;
    range.rightDead = true; // right sonar never answers
    bool got = false;
    proto::CellObsMsg o = runObsWithNoise(range, got);
    TEST_ASSERT_TRUE(got);
    TEST_ASSERT_TRUE(o.walls & 0x20);          // UNKNOWN_RIGHT
    TEST_ASSERT_FALSE(o.walls & 0x04);         // and not reported as a wall
    TEST_ASSERT_EQUAL_UINT8(0, o.confidence_right);
    TEST_ASSERT_TRUE(o.walls & 0x01);          // left wall still seen
    TEST_ASSERT_FALSE(o.walls & 0x18);         // front/left are known
    // A side that only answers 1 time in 4 still gets decided from the valid ones.
    NoisyRange r2(9);
    r2.frontTrue = 700; r2.leftTrue = 95; r2.rightTrue = 100;
    r2.sigma = 0.0f; r2.dropout = 0.75f;
    o = runObsWithNoise(r2, got);
    TEST_ASSERT_TRUE(got);
}

void test_direct_wall_classifier_marks_no_echo_unknown_never_open() {
    MockRange range;
    range.frontRangeMm = 0; range.frontValid = false;
    range.leftRangeMm = -1; range.leftValid = false;
    range.rightRangeMm = 0; range.rightValid = false;
    core::WallClassifier cls;

    proto::CellObsMsg o = cls.classify(range, 2, 3, 1);
    TEST_ASSERT_EQUAL_HEX8(
        core::WallClassifier::UNKNOWN_LEFT |
        core::WallClassifier::UNKNOWN_FRONT |
        core::WallClassifier::UNKNOWN_RIGHT,
        o.walls);
    TEST_ASSERT_EQUAL_UINT8(0, o.confidence_left);
    TEST_ASSERT_EQUAL_UINT8(0, o.confidence_front);
    TEST_ASSERT_EQUAL_UINT8(0, o.confidence_right);

    // A real echo beyond the wall threshold is OPEN, while a simultaneous
    // dropout on another channel remains UNKNOWN rather than OPEN.
    range.leftRangeMm = 400; range.leftValid = true;
    range.frontRangeMm = 400; range.frontValid = true;
    o = cls.classify(range, 2, 3, 1);
    TEST_ASSERT_FALSE(o.walls & core::WallClassifier::UNKNOWN_LEFT);
    TEST_ASSERT_FALSE(o.walls & core::WallClassifier::UNKNOWN_FRONT);
    TEST_ASSERT_TRUE(o.walls & core::WallClassifier::UNKNOWN_RIGHT);
}

void test_wall_observation_majority_vote_resists_outliers() {
    // 7 readings: 4 say wall (<=220), 3 say open (spikes): majority = wall.
    class Seq : public core::IRange {
    public:
        int16_t f[8] = {700, 700, 700, 700, 700, 700, 700, 700};
        int16_t l[8] = {95, 600, 100, 600, 98, 600, 102, 100};
        int16_t r[8] = {300, 300, 300, 300, 300, 300, 300, 300};
        int i = 0;
        void getFrontSonar(int16_t &m, bool &v) override { m = f[i]; v = true; }
        void getLeftSonar(int16_t &m, bool &v) override { m = l[i]; v = true; }
        void getRightSonar(int16_t &m, bool &v) override { m = r[i]; v = true; }
    } seq;
    core::WallObservation obs;
    core::WallClassifier cls;
    for (seq.i = 0; seq.i < 7; ++seq.i) obs.addSample(seq);
    const proto::CellObsMsg o = obs.finish(cls, 0, 0, 0, 3);
    TEST_ASSERT_TRUE(o.walls & core::WallClassifier::WALL_LEFT);
    TEST_ASSERT_FALSE(o.walls & core::WallClassifier::WALL_RIGHT);
    TEST_ASSERT_FALSE(o.walls & 0x38);
}

// --- Range-gated FWD under noise (median-of-3 decrease rule)
struct NoisyApproach {
    float distMm;         // true bumper-to-wall distance
    float speedFactor;
    NoisyRange *range;
    uint32_t tick = 0;
    void step(const MockMotor &m) {
        const float speed = (m.pwmL == 0 && m.pwmR == 0) ? 0.0f :
            (std::abs(m.pwmL) <= config::FWD_CREEP_PWM + 5 ? config::FWD_CREEP_SPEED_MM_S
                                                           : config::CRUISE_SPEED_MM_S);
        distMm -= speed * speedFactor * 0.010f;
        range->frontTrue = static_cast<int16_t>(distMm);
        ++tick;
    }
};


void test_flat_grazed_reading_with_noise_never_gates_or_fails() {
    for (uint32_t seed = 1; seed <= 20; ++seed) {
        MockClock clock; MockMotor motor; MockImu imu;
        NoisyRange range(seed);
        range.leftTrue = 400; range.rightTrue = 400;
        range.frontTrue = 1326; range.sigma = 20.0f; range.dropout = 0.25f;
        core::PrimitiveController c;
        TEST_ASSERT_TRUE(c.start(fwdCmd(3), motor, range, imu, clock.millis()));
        const uint32_t total = 3 * config::CELL_MS - 20;
        for (uint32_t t = 0; t < total && c.getStatus() == core::PrimitiveStatus::RUNNING; t += 10) {
            clock.advance(10);
            c.update(motor, range, imu, clock.millis());
            TEST_ASSERT_FALSE(c.isAligning());
        }
        for (int i = 0; i < 700 && c.getStatus() == core::PrimitiveStatus::RUNNING; ++i) {   // align: a far echo is not a wall to align to
            clock.advance(10);
            c.update(motor, range, imu, clock.millis());
        }
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(c.getStatus()));
        TEST_ASSERT_EQUAL_UINT8(0, c.getAlignIterations());
    }
}

// --- Distance anchor: a far wall corrects time-model drift over many cells


void test_manual_forward_inhibit_on_sustained_front_sonar_loss() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());

    // 1. Startup: front sensor has never had a valid sample.
    range.frontRangeMm = 0;
    range.frontValid = false;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    auto sendWheels = [&](int16_t left, int16_t right, uint16_t ttl) -> bool {
        proto::CmdWheelsMsg wheels;
        wheels.left = left;
        wheels.right = right;
        wheels.ttl_ms = ttl;
        proto::Frame inFrame;
        inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_WHEELS);
        inFrame.seq = 100;
        inFrame.payload_len = wheels.pack(inFrame.payload, sizeof(inFrame.payload));
        proto::Frame outFrame;
        bool hasOut = false;
        return sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
    };

    // Forward drive at startup without valid front sample must be rejected
    TEST_ASSERT_FALSE(sendWheels(100, 100, 350));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // Reverse and pure turn are allowed even without front sensor
    TEST_ASSERT_TRUE(sendWheels(-100, -100, 350));
    TEST_ASSERT_EQUAL_INT16(-100, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(-100, motor.pwmR);

    TEST_ASSERT_TRUE(sendWheels(-80, 80, 350));
    TEST_ASSERT_EQUAL_INT16(-80, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(80, motor.pwmR);

    // Stop wheels
    sendWheels(0, 0, 350);

    // 2. A valid front sample arrives -> forward drive accepted
    range.frontRangeMm = 400;
    range.frontValid = true;
    TEST_ASSERT_TRUE(sendWheels(100, 100, 350));
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmR);

    // 3. Transient tolerable dropout: sensor invalid for 200ms (< 500ms grace)
    range.frontValid = false;
    clock.advance(200);
    feedHeartbeat(sm, clock.millis());
    sm.tick(clock.millis());
    // Motor should still be running during transient dropout
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmL);

    // Sensor recovers before 500ms
    range.frontRangeMm = 350;
    range.frontValid = true;
    clock.advance(50);
    feedHeartbeat(sm, clock.millis());
    sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmL);

    // 4. Sustained front blindness: sensor invalid for > 500ms
    range.frontValid = false;
    // Renew command lease via tick and repeated feed
    for (int i = 0; i < 6; ++i) {
        clock.advance(100);
        feedHeartbeat(sm, clock.millis());
        sendWheels(100, 100, 350);
        sm.tick(clock.millis());
    }
    // After 600ms without valid front sample, forward motion must be inhibited and motors stopped
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // 5. Repeated command renewals while stale must not refresh sensor age or run motors
    TEST_ASSERT_FALSE(sendWheels(100, 100, 350));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);

    // 6. Recovery without auto-resume: valid sensor sample appears
    range.frontRangeMm = 400;
    range.frontValid = true;
    range.frontSampleGen++;
    clock.advance(100);
    feedHeartbeat(sm, clock.millis());
    sm.tick(clock.millis());
    // Motors must NEVER auto-resume an old inhibited command!
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // 7. Fresh explicit drive command succeeds once sensor is valid
    TEST_ASSERT_TRUE(sendWheels(100, 100, 350));
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmR);
}


void test_fwd_cell_1_sudden_mid_move_obstacle_fails() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;

    core::PrimitiveController c;
    range.frontRangeMm = 1000;
    range.frontValid = true;

    // Start a 1-cell forward primitive (expected destination wall at 50 + 1*365 = 415mm)
    TEST_ASSERT_TRUE(c.start(fwdCmd(1), motor, range, imu, clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
                            static_cast<uint8_t>(c.getStatus()));
    TEST_ASSERT_TRUE(motor.pwmL > 0);
    TEST_ASSERT_TRUE(motor.pwmR > 0);

    // Drive forward 100 ms into the cell (travelMm ~ 38mm)
    clock.advance(100);
    c.update(motor, range, imu, clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
                            static_cast<uint8_t>(c.getStatus()));

    // Sudden mid-move obstacle appears at 45mm (< 61mm) with no closing history
    range.frontRangeMm = 45;
    clock.advance(10);
    c.update(motor, range, imu, clock.millis());
    clock.advance(config::FWD_FILTER_HOLD_MS + 10);
    c.update(motor, range, imu, clock.millis());

    // Must FAIL with OBSTACLE_BLOCKED for 1-cell move as well, never false COMPLETED
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
                            static_cast<uint8_t>(c.getStatus()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
                            static_cast<uint8_t>(c.getFailReason()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
    TEST_ASSERT_FALSE(c.isAligning());
}

void test_fwd_cell_sudden_mid_cell_obstacle_fails() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;

    core::PrimitiveController c;
    range.frontRangeMm = 1000;
    range.frontValid = true;

    // Start a 2-cell forward primitive (expected destination wall at 50 + 2*180 = 410mm)
    TEST_ASSERT_TRUE(c.start(fwdCmd(2), motor, range, imu, clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
                            static_cast<uint8_t>(c.getStatus()));
    TEST_ASSERT_TRUE(motor.pwmL > 0);
    TEST_ASSERT_TRUE(motor.pwmR > 0);

    // Drive forward 100 ms into cell 1
    clock.advance(100);
    c.update(motor, range, imu, clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::RUNNING),
                            static_cast<uint8_t>(c.getStatus()));

    // Sudden nearfield obstacle appears at 45mm (< 61mm) with no closing history
    // Median-of-3 filter requires two samples to establish the reading
    range.frontRangeMm = 45;
    clock.advance(10);
    c.update(motor, range, imu, clock.millis());
    clock.advance(config::FWD_FILTER_HOLD_MS + 10);
    c.update(motor, range, imu, clock.millis());

    // Must FAIL with OBSTACLE_BLOCKED, never false COMPLETED
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
                            static_cast<uint8_t>(c.getStatus()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
                            static_cast<uint8_t>(c.getFailReason()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
    TEST_ASSERT_FALSE(c.isAligning());
}


void test_manual_forward_inhibit_on_frozen_valid_sensor_sample() {
    MockClock clock;
    MockMotor motor;
    MockRange range;
    MockImu imu;
    MockBattery battery;

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());

    // Front sensor has valid reading at start with generation 1
    range.frontRangeMm = 400;
    range.frontValid = true;
    range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    auto sendWheels = [&](int16_t left, int16_t right, uint16_t ttl) -> bool {
        proto::CmdWheelsMsg wheels;
        wheels.left = left;
        wheels.right = right;
        wheels.ttl_ms = ttl;
        proto::Frame inFrame;
        inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_WHEELS);
        inFrame.seq = 100;
        inFrame.payload_len = wheels.pack(inFrame.payload, sizeof(inFrame.payload));
        proto::Frame outFrame;
        bool hasOut = false;
        return sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut);
    };

    // Forward drive command accepted
    TEST_ASSERT_TRUE(sendWheels(100, 100, 350));
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmR);

    // Sensor reading remains "valid=true" (driver returns cached true) BUT generation counter NEVER increments!
    // Stream commands and ticks for 600ms (> 500ms MANUAL_SONAR_STALE_MS)
    for (int i = 0; i < 6; ++i) {
        clock.advance(100);
        feedHeartbeat(sm, clock.millis());
        sendWheels(100, 100, 350);
        sm.tick(clock.millis());
    }

    // Must be inhibited and stopped because cached valid sample is stale (no new generation)
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // Subsequent commands while sample generation is frozen must be rejected
    TEST_ASSERT_FALSE(sendWheels(100, 100, 350));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);

    // Now a genuinely new hardware sample arrives (generation advances)
    range.frontSampleGen = 2;
    range.frontRangeMm = 380;
    clock.advance(10);
    sm.tick(clock.millis());

    // Motors do NOT auto-resume
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);

    // New explicit command succeeds now that sensor is fresh
    TEST_ASSERT_TRUE(sendWheels(100, 100, 350));
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmR);
}

void test_fw001_safety_actuator_cut_locks_pwm_under_contention() {
    MockMotor motor;
    motor.setPwm(150, 150);
    TEST_ASSERT_EQUAL_INT16(150, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(150, motor.pwmR);
    TEST_ASSERT_FALSE(motor.isEmergencyStopped());

    // Emergency stop cuts actuator immediately
    motor.emergencyStop();
    TEST_ASSERT_TRUE(motor.isEmergencyStopped());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // Any concurrent or subsequent attempt to write nonzero PWM is clamped to 0
    motor.setPwm(200, 200);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    motor.setPwm(-100, -100);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

    // Only explicit clearing restores control
    motor.clearEmergencyStop();
    TEST_ASSERT_FALSE(motor.isEmergencyStopped());
    motor.setPwm(120, 120);
    TEST_ASSERT_EQUAL_INT16(120, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(120, motor.pwmR);
}

void test_fw002_event_queue_priority_eviction_of_cell_obs() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());

    // Fill queue to capacity (8 elements) with non-critical CELL_OBS frames
    for (size_t i = 0; i < core::StateMachine::EVENT_QUEUE_SIZE; ++i) {
        proto::Frame obsFrame;
        obsFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CELL_OBS);
        obsFrame.seq = static_cast<uint16_t>(i + 1);
        obsFrame.payload_len = 0;
        TEST_ASSERT_TRUE(sm.enqueueEvent(obsFrame));
    }

    // Queue is full. Attempting to enqueue another non-critical CELL_OBS must drop
    proto::Frame extraObs;
    extraObs.msg_id = static_cast<uint8_t>(proto::MsgId::CELL_OBS);
    extraObs.seq = 99;
    extraObs.payload_len = 0;
    TEST_ASSERT_FALSE(sm.enqueueEvent(extraObs));
    TEST_ASSERT_EQUAL_UINT32(1, sm.getEventDropCount());

    // Now enqueue a critical terminal event: PRIMITIVE_DONE
    proto::Frame doneFrame;
    doneFrame.msg_id = static_cast<uint8_t>(proto::MsgId::PRIMITIVE_DONE);
    doneFrame.seq = 100;
    doneFrame.payload_len = 0;
    // Must evict oldest CELL_OBS and succeed
    TEST_ASSERT_TRUE(sm.enqueueEvent(doneFrame));
    TEST_ASSERT_EQUAL_UINT32(2, sm.getEventDropCount()); // 1 drop from extraObs + 1 evicted CELL_OBS

    // Enqueue another critical terminal event: PRIMITIVE_FAILED
    proto::Frame failFrame;
    failFrame.msg_id = static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED);
    failFrame.seq = 101;
    failFrame.payload_len = 0;
    TEST_ASSERT_TRUE(sm.enqueueEvent(failFrame));
    TEST_ASSERT_EQUAL_UINT32(3, sm.getEventDropCount());

    // Drain and verify the remaining events: 6 CELL_OBS, then PRIMITIVE_DONE, then PRIMITIVE_FAILED
    proto::Frame popped;
    int obsCount = 0;
    bool sawDone = false;
    bool sawFail = false;
    while (sm.popEvent(popped)) {
        if (popped.msg_id == static_cast<uint8_t>(proto::MsgId::CELL_OBS)) obsCount++;
        if (popped.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_DONE)) sawDone = true;
        if (popped.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED)) sawFail = true;
    }
    TEST_ASSERT_EQUAL_INT(6, obsCount);
    TEST_ASSERT_TRUE(sawDone);
    TEST_ASSERT_TRUE(sawFail);
}

void test_fw003_imu_freshness_50ms_failure_and_no_auto_arm() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());

    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(0, sm.getFaultFlags() & static_cast<uint8_t>(proto::FaultFlag::IMU_FAILURE));

    // Under normal conditions (consecutiveFailures < 5), IMU is healthy
    imu.consecutiveFailures = 4;
    sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_UINT8(0, sm.getFaultFlags() & static_cast<uint8_t>(proto::FaultFlag::IMU_FAILURE));

    // At 5 consecutive failures (= 50 ms at 100 Hz), IMU failure trips
    imu.consecutiveFailures = 5;
    sm.tick(clock.millis());
    TEST_ASSERT_TRUE(sm.getFaultFlags() & static_cast<uint8_t>(proto::FaultFlag::IMU_FAILURE));

    // Disarm
    proto::Frame disarmFrame;
    disarmFrame.msg_id = static_cast<uint8_t>(proto::MsgId::DISARM);
    proto::DisarmMsg dmsg; dmsg.reason = 0;
    disarmFrame.payload_len = dmsg.pack(disarmFrame.payload, sizeof(disarmFrame.payload));
    proto::Frame out; bool hasOut;
    sm.handleFrame(disarmFrame, clock.millis(), out, hasOut);

    // Re-arm while IMU is unhealthy must be rejected
    TEST_ASSERT_FALSE(sm.arm(clock.millis()));
    TEST_ASSERT_TRUE(sm.getFaultFlags() & static_cast<uint8_t>(proto::FaultFlag::IMU_FAILURE));

    // Re-arm once IMU recovers succeeds
    imu.consecutiveFailures = 0;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_EQUAL_UINT8(0, sm.getFaultFlags() & static_cast<uint8_t>(proto::FaultFlag::IMU_FAILURE));
}

void test_state_machine_sudden_mid_motion_obstacle_fails_without_pose_advance() {
    for (uint8_t cells : {1, 2}) {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
        core::StateMachine sm(motor, range, imu, battery, clock);
        sm.begin(clock.millis());

        range.frontRangeMm = 1000;
        range.frontValid = true;
        range.frontSampleGen = 1;
        TEST_ASSERT_TRUE(sm.arm(clock.millis()));

        // Start forward primitive (1-cell or 2-cell)
        proto::CmdPrimitiveMsg cmd = fwdCmd(cells);
        cmd.request_id = 42;
        proto::Frame inFrame;
        inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE);
        inFrame.seq = 10;
        inFrame.payload_len = cmd.pack(inFrame.payload, sizeof(inFrame.payload));
        proto::Frame outFrame; bool hasOut = false;
        TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE),
                                static_cast<uint8_t>(sm.getState()));

        // Advance 100ms into the move
        clock.advance(100);
        feedHeartbeat(sm, clock.millis());
        sm.tick(clock.millis());
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE),
                                static_cast<uint8_t>(sm.getState()));

        // Sudden mid-motion obstacle appears at 45mm (< 61mm) with no closing history
        range.frontRangeMm = 45;
        range.frontSampleGen = 2;
        clock.advance(10);
        sm.tick(clock.millis());
        clock.advance(config::FWD_FILTER_HOLD_MS + 10);
        sm.tick(clock.millis());

        // Must transition to ARMED
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED),
                                static_cast<uint8_t>(sm.getState()));
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);

        // Verify emitted events: exactly one PRIMITIVE_FAILED(OBSTACLE_BLOCKED), NO PRIMITIVE_DONE, NO CELL_OBS
        proto::Frame evt;
        bool sawFailed = false;
        bool sawDone = false;
        bool sawObs = false;
        uint8_t failReason = 0;
        while (sm.popEvent(evt)) {
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED)) {
                sawFailed = true;
                proto::PrimitiveFailedMsg fmsg;
                fmsg.unpack(evt.payload, evt.payload_len);
                failReason = fmsg.reason;
            }
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_DONE)) sawDone = true;
            if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::CELL_OBS)) sawObs = true;
        }

        TEST_ASSERT_TRUE(sawFailed);
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED), failReason);
        TEST_ASSERT_FALSE(sawDone);
        TEST_ASSERT_FALSE(sawObs);
    }
}

// ----------------------------------------------------------------------------
// Main Entrypoint
// ----------------------------------------------------------------------------

// ----------------------------------------------------------------------------
// Replay of the sim's recorded 1-cell sudden-obstacle trials (native_sim 442ab93f,
// Gazebo ground truth, the plant characterisation notes section D).
// Each trial feeds the controller the exact front-sonar samples the firmware saw and
// compares the stop instant with the robot's TRUE travel from the Gazebo poses.
// Measured braking budget (04-plant-characterization section C): coast after a motor
// cut is 16-33 mm at cruise, so 33 mm is used as the worst case.
// ----------------------------------------------------------------------------
static constexpr float SIM_COAST_AFTER_CUT_MM = 33.0f;
static constexpr float SIM_MIN_CLEARANCE_MM = 40.0f;   // required margin to the obstacle's rear face

static uint16_t simFrontAt(const SimObstacleTrial &t, int tMs) {
    uint16_t v = t.front[0].mm;
    for (int i = 0; i < t.nFront; ++i) {
        if (t.front[i].tMs <= tMs) v = t.front[i].mm; else break;
    }
    return v;
}
static float simTravelAt(const SimObstacleTrial &t, int tMs) {
    int i = tMs / 10;
    if (i < 0) i = 0;
    if (i >= t.nTravel) i = t.nTravel - 1;
    return t.travelMm[i];
}

// Returns the stop time in ms (or -1 if the controller never stopped before 1000 ms).
static int replayTrial(const SimObstacleTrial &t, core::PrimitiveController &c, MockMotor &motor,
                       int *doneOut) {
    MockClock clock;
    MockRange range;
    MockImu imu;
    range.leftRangeMm = 175; range.rightRangeMm = 175;
    auto feed = [&](int tMs) {
        const uint16_t v = simFrontAt(t, tMs);
        range.frontValid = (v != 65535);
        range.frontRangeMm = (v == 65535) ? 0 : static_cast<int16_t>(v);
        range.frontSampleGen++;
    };
    feed(0);
    c.start(fwdCmd(1), motor, range, imu, clock.millis());
    *doneOut = 0;
    for (int tMs = 10; tMs <= 1000; tMs += 10) {
        clock.advance(10);
        feed(tMs);
        const core::PrimitiveStatus st = c.update(motor, range, imu, clock.millis());
        if (st != core::PrimitiveStatus::RUNNING) {
            if (st == core::PrimitiveStatus::COMPLETED) *doneOut = 1;
            return tMs;
        }
    }
    return -1;
}

void test_fwd_cell_1_replays_sim_sudden_obstacle_traces_fail_before_contact() {
    for (int i = 0; i < SIM_B_X1_TRIAL_COUNT; ++i) {
        const SimObstacleTrial &t = SIM_B_X1_TRIALS[i];
        core::PrimitiveController c;
        MockMotor motor;
        int done = 0;
        const int stopMs = replayTrial(t, c, motor, &done);
        char msg[160];
        snprintf(msg, sizeof(msg), "%s: no stop within 1000 ms", t.tag);
        TEST_ASSERT_TRUE_MESSAGE(stopMs > 0, msg);
        snprintf(msg, sizeof(msg), "%s: false COMPLETED at %d ms (old build stopped at %d ms)", t.tag, stopMs, t.oldDoneMs);
        TEST_ASSERT_FALSE_MESSAGE(done == 1, msg);
        snprintf(msg, sizeof(msg), "%s: expected OBSTACLE_BLOCKED at %d ms", t.tag, stopMs);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
                                        static_cast<uint8_t>(c.getStatus()), msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
                                        static_cast<uint8_t>(c.getFailReason()), msg);
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
        const float clearance = t.rearYmm - simTravelAt(t, stopMs) - SIM_COAST_AFTER_CUT_MM;
        printf("  %s: stopped %d ms, true travel %.1f mm, clearance after worst-case coast %.1f mm\n",
               t.tag, stopMs, simTravelAt(t, stopMs), clearance);
        snprintf(msg, sizeof(msg), "%s: stop at %d ms leaves only %.1f mm clearance (need %.0f)", t.tag, stopMs,
                 clearance, SIM_MIN_CLEARANCE_MM);
        TEST_ASSERT_TRUE_MESSAGE(clearance >= SIM_MIN_CLEARANCE_MM, msg);
    }
}


// Sim summary rows (suite_bc_C1_full_results.json, 442ab93f) have no per-sample sonar telemetry,
// so these cases are RECONSTRUCTED: robot motion = recorded start-up of B-x1-extra#4 then cruise,
// obstacle gap and appearance time = the recorded values, sonar updates every 120 ms with the
// reading = true distance (sonar truth error is -5 mm, ignored). Cells=1 or 3, with/without a start wall.
struct SimSummaryObstacle { const char *tag; int cells; bool startWall; int appearMs; float gapAtAppMm; };
static void runSummaryObstacle(const SimSummaryObstacle &o) {
    const SimObstacleTrial &mt = SIM_B_X1_TRIALS[3];
    auto travelAt = [&](int tMs) {
        if (tMs <= 500) return simTravelAt(mt, tMs);
        return simTravelAt(mt, 500) + (tMs - 500) * 0.372f;
    };
    MockClock clock; MockMotor motor; MockRange range; MockImu imu;
    range.leftRangeMm = 175; range.rightRangeMm = 175;
    const float wallDist = 50.0f + o.cells * 365.0f;
    const float obstacleAt = travelAt(o.appearMs) + o.gapAtAppMm;    // obstacle face position from the start
    auto reading = [&](int tMs) -> int {
        const int sampleMs = (tMs / 120) * 120;                         // sonar cadence
        if (sampleMs >= o.appearMs) return static_cast<int>(obstacleAt - travelAt(sampleMs));
        return o.startWall ? static_cast<int>(wallDist - travelAt(sampleMs)) : 0;
    };
    auto feed = [&](int tMs) {
        const int r = reading(tMs);
        range.frontValid = r > 0; range.frontRangeMm = static_cast<int16_t>(r > 0 ? r : 0);
        range.frontSampleGen++;
    };
    core::PrimitiveController c;
    feed(0);
    c.start(fwdCmd(o.cells), motor, range, imu, clock.millis());
    int stopMs = -1;
    for (int tMs = 10; tMs <= 3000; tMs += 10) {
        clock.advance(10); feed(tMs);
        const core::PrimitiveStatus st = c.update(motor, range, imu, clock.millis());
        if (st != core::PrimitiveStatus::RUNNING) { stopMs = tMs; break; }
    }
    char msg[160];
    snprintf(msg, sizeof(msg), "%s: never stopped", o.tag);
    TEST_ASSERT_TRUE_MESSAGE(stopMs > 0, msg);
    snprintf(msg, sizeof(msg), "%s: expected FAILED(OBSTACLE_BLOCKED) at %d ms", o.tag, stopMs);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(c.getStatus()), msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED), static_cast<uint8_t>(c.getFailReason()), msg);
    const float clearance = obstacleAt - travelAt(stopMs) - SIM_COAST_AFTER_CUT_MM;
    printf("  %s: stopped %d ms, clearance after worst-case coast %.1f mm\n", o.tag, stopMs, clearance);
    snprintf(msg, sizeof(msg), "%s: only %.1f mm clearance", o.tag, clearance);
    TEST_ASSERT_TRUE_MESSAGE(clearance >= SIM_MIN_CLEARANCE_MM, msg);
}


// ----------------------------------------------------------------------------
// Closed-loop FWD_CELL scenario harness: a small plant (start-up lag 150 ms, first-order
// speed with tau 50 ms up / 80 ms down so the coast after a cut is ~30 mm at cruise, 372 /
// 115 mm/s cruise/creep scaled by speedScale), a front sonar that updates every 120 ms (the sim
// emulator's cadence) with optional sigma-20 mm noise and 25% dropout, an optional end wall,
// and an optional obstacle that appears when the TRUE travel reaches obsAppearTravel.
// ----------------------------------------------------------------------------
struct Scn {
    int cells = 1;
    bool wall = true;             // destination end wall present
    float wallOffsetMm = 0.0f;    // wall closer (<0) / farther (>0) than the nominal pitch
    float speedScale = 1.0f;
    bool noise = false;           // sigma 20 mm + 25% dropout
    uint32_t seed = 1;
    bool firstSampleInvalid = false;
    float obsAppearTravel = -1.0f; // true travel at which the obstacle appears (<0: none)
    float obsAtStartMm = -1.0f;    // >0: static obstacle already at this sonar distance BEFORE the command
    float obsGapMm = 200.0f;       // sonar distance to the obstacle at appearance
    float startOutlierMm = 0.0f;   // added to the very first sample (high outlier)
    int blindMs = 0;               // 100% front dropout for this long from the appearance
    int blindFromMs = -1;          // >=0: 100% front dropout for blindLenMs from this time after the command
    int blindLenMs = 0;
    float obsSoloReading = -1.0f;  // if >0: obstacle placed so it reads this when it appears (overrides obsGapMm)
    float hardBlockTravelMm = -1.0f; // >=0: an impassable wall at this true travel; wheels spin, the chassis stops there
    bool openSides = false;        // side sonars read nothing (robot outside the maze / open field)
};
struct ScnResult {
    core::PrimitiveStatus status = core::PrimitiveStatus::RUNNING;
    int stopMs = -1;
    float travelAtStop = 0, finalTravel = 0, wallPos = 0, obsPos = 0;
    bool contact = false;
    bool obsAppeared = false;
    uint8_t cause = 0;
    proto::PrimitiveFailReason failReason = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
    int restarts = 0;              // motor commanded non-zero again after having been cut mid-move
    float errToWall = 0;           // final sonar distance to the wall minus FRONT_STOP (ideal 0)
};
struct Prng {
    uint32_t x;
    explicit Prng(uint32_t s) : x((s * 2654435761u) ? (s * 2654435761u) : 1u) { for (int i = 0; i < 64; ++i) next(); }
    uint32_t next() { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; }
    float u() { return (next() & 0xFFFFFF) / 16777216.0f; }
    float gauss() { float a = u() + 1e-6f, b = u(); return sqrtf(-2.0f * logf(a)) * cosf(6.2831853f * b); }
};

// One FWD_CELL on the GIVEN controller + clock, with a fresh plant built from sc. The
// controller keeps its cross-move state (the close-then-blind history) across calls.
static ScnResult runMove(const Scn &sc, core::PrimitiveController &c, MockClock &clock) {
    MockMotor motor; MockRange range; MockImu imu;
    range.leftRangeMm = 175; range.rightRangeMm = 175;
    if (sc.openSides) { range.leftValid = false; range.rightValid = false; }
    Prng rng(sc.seed);
    ScnResult r;
    r.wallPos = 50.0f + sc.cells * 365.0f + sc.wallOffsetMm;   // sonar-face distance to the wall at travel 0
    float travel = 0.0f, v = 0.0f;
    int restLagMs = 150;
    float obsPos = sc.obsAtStartMm > 0 ? sc.obsAtStartMm : -1.0f;   // present before the command
    int blindUntilMs = -1;
    if (obsPos > 0) { r.obsPos = obsPos; r.obsAppeared = true; }
    const int phase = static_cast<int>(rng.next() % 120);       // sonar phase relative to the command
    int nextSample = -phase;                                    // first sample at or before t=0
    auto sample = [&](int tMs) {
        float d = 1e9f;
        if (sc.wall) d = r.wallPos - travel;
        if (obsPos > 0) { const float od = obsPos - travel; if (od < d) d = od; }
        // Validity mirrors the live chain (ros2_ws sonar_emulator.py + the Gazebo ray
        // sensor): the BLIND ZONE applies to the TRUE distance (a target nearer than the
        // 20 mm minimum range gives no echo at all - matrix s_mix_run1_212958: a nose
        // jammed past the wall face read invalid the whole move), and so does the 4 m
        // upper bound. Noise and dropout are applied to the echo of an existing target:
        // a NOISY value below the minimum range is reported clamped at 20 mm, valid
        // (the emulator clamps, it does not invalidate).
        bool valid = d >= 20.0f && d < 3900.0f;
        if (sc.noise && valid) { d += 20.0f * rng.gauss(); if (rng.u() < 0.25f) valid = false; }
        if (tMs <= blindUntilMs && tMs >= 0) valid = false;
        if (sc.blindFromMs >= 0 && tMs >= sc.blindFromMs && tMs < sc.blindFromMs + sc.blindLenMs) valid = false;
        if (sc.firstSampleInvalid && tMs <= 0) valid = false;
        if (sc.startOutlierMm != 0.0f && tMs <= 0 && valid) d += sc.startOutlierMm;
        if (valid && d > 3900.0f) valid = false;   // noisy echo past the max range: no report
        if (valid && d < 20.0f) d = 20.0f;         // emulator min clamp on the reported value
        range.frontValid = valid;
        range.frontRangeMm = valid ? static_cast<int16_t>(d) : 0;
        range.frontSampleGen++;
    };
    while (nextSample < 0) { sample(nextSample); nextSample += 120; }
    sample(0);
    const bool started = c.start(fwdCmd(sc.cells), motor, range, imu, clock.millis());
    bool stopped = !started;          // a refused START (e.g. requirement A's blind-start gate)
    if (stopped) {                    // already FAILED at t=0: record it like any other finish
        r.status = c.getStatus();
        r.stopMs = 0;
        r.cause = c.getBlockCause();
        r.failReason = c.getFailReason();
    }
    int tMs = 0;
    for (tMs = 10; tMs <= 14000; tMs += 10) {
        clock.advance(10);
        // plant: signed speed from the commanded PWM (sim mapping: 3.2 mm/s per PWM above the 64 dead band, i.e. 372 mm/s at
        // 180 and 115 mm/s at 100), 150 ms start-up lag from rest at cruise PWM, none at creep PWM, first-order response.
        const float scale = sc.speedScale;
        const int pw = motor.pwmL;
        float target = 0.0f;
        if (std::abs(pw) > 64) target = (pw > 0 ? 1.0f : -1.0f) * 3.2f * (std::abs(pw) - 64) * scale;
        if (target == 0.0f && std::fabs(v) < 1.0f) { restLagMs = 150; }
        bool moving = true;
        if (std::abs(pw) >= 150 && restLagMs > 0) { restLagMs -= 10; moving = false; }
        else if (std::abs(pw) > 0 && std::abs(pw) < 150) restLagMs = 0;
        if (tMs <= 150 && std::abs(pw) >= 150) moving = false;
        if (moving) {
            const float tau = (std::fabs(target) >= std::fabs(v)) ? 50.0f : 80.0f;
            v += (target - v) * (10.0f / tau);
        }
        travel += v * 0.010f;
        // An impassable wall: the chassis cannot advance past it (the wheels spin freely).
        if (sc.hardBlockTravelMm >= 0.0f && travel > sc.hardBlockTravelMm) {
            travel = sc.hardBlockTravelMm;
            v = 0.0f;
        }
        if (sc.obsAppearTravel >= 0 && obsPos < 0 && travel >= sc.obsAppearTravel) {
            const float reading = sc.obsSoloReading > 0 ? sc.obsSoloReading : sc.obsGapMm;
            obsPos = travel + reading;
            r.obsPos = obsPos; r.obsAppeared = true;
            blindUntilMs = tMs + sc.blindMs;
            if (sc.blindMs == 0) blindUntilMs = -1;
        }
        if (obsPos > 0 && travel >= obsPos - 1.0f) r.contact = true;
        if (tMs >= nextSample) { sample(tMs); nextSample += 120; }
        if (!stopped) {
            const int16_t pwmBefore = motor.pwmL;
            const core::PrimitiveStatus st = c.update(motor, range, imu, clock.millis());
            if (tMs > 200 && pwmBefore == 0 && motor.pwmL > 0) ++r.restarts;
            if (st != core::PrimitiveStatus::RUNNING) {
                stopped = true; r.status = st; r.stopMs = tMs; r.travelAtStop = travel;
                r.cause = c.getBlockCause(); r.failReason = c.getFailReason();
            }
        } else if (std::fabs(v) < 0.5f) break;
    }
    r.finalTravel = travel;
    if (sc.wall) r.errToWall = (r.wallPos - travel) - config::FRONT_STOP_MM;
    if (!stopped) r.status = core::PrimitiveStatus::RUNNING;
    return r;
}

static ScnResult runScn(const Scn &sc, core::PrimitiveController *cOut = nullptr) {
    MockClock clock;
    core::PrimitiveController local;
    core::PrimitiveController &c = cOut ? *cOut : local;
    return runMove(sc, c, clock);
}

// Two moves back to back on ONE controller + clock, `gapMs` of idle time between the
// commands (a turn's duration stand-in): the close-then-blind history must survive the
// command boundary and age out only with real time.
struct SeqResult { ScnResult a, b; };
static SeqResult runScnSeq(const Scn &first, const Scn &second, uint32_t gapMs) {
    MockClock clock;
    core::PrimitiveController c;
    SeqResult r;
    r.a = runMove(first, c, clock);
    clock.advance(gapMs);
    r.b = runMove(second, c, clock);
    return r;
}

void test_fwd_cell_sudden_obstacle_reconstructed_from_sim_summary_rows() {
    // Recorded appearance travel / gap of the sim's A (no start wall) and B (end wall) rows (summary rows only).
    struct Row { const char *tag; int cells; bool wall; float travel; float gap; };
    static const Row rows[] = {
        {"A-x1#1", 1, false, 6.7f, 278.3f}, {"A-x1#2", 1, false, 3.0f, 282.0f}, {"A-x1#3", 1, false, 20.5f, 264.5f},
        {"A-x3#1", 3, false, 274.7f, 265.3f}, {"A-x3#4", 3, false, 281.0f, 259.0f},
        {"B-x3#1", 3, true, 275.8f, 264.2f}, {"B-x3#4", 3, true, 300.0f, 240.0f},
    };
    for (const Row &o : rows) {
        Scn sc; sc.cells = o.cells; sc.wall = o.wall; sc.obsAppearTravel = o.travel; sc.obsGapMm = o.gap;
        const ScnResult r = runScn(sc);
        char msg[160];
        snprintf(msg, sizeof(msg), "%s: status=%d cause=%d clearance %.1f", o.tag, (int)r.status, (int)r.cause, r.obsPos - r.finalTravel);
        // A-x1 rows: the obstacle sits ~130 mm in front of the end wall, inside the end-wall tolerance band (see MOTION.md):
        // the robot aligns to it as to the wall (DONE, ~42 mm clearance) - documented limit, contact-free is asserted.
        if (o.cells > 1 || o.wall) TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(r.status), msg);
        TEST_ASSERT_TRUE_MESSAGE(r.obsPos - r.finalTravel > 0.0f, msg);
        printf("  %s: %s cause=%d at %d ms, clearance %.1f mm\n", o.tag, r.status == core::PrimitiveStatus::FAILED ? "FAILED" : "DONE(limit)", (int)r.cause, r.stopMs, r.obsPos - r.finalTravel);
    }
}

void test_fwd_cell_legit_wall_noise_offset_speed_and_invalid_start_always_done() {
    struct Cfg { const char *name; float off; float speed; bool firstInvalid; };
    static const Cfg cfgs[] = {
        {"nominal", 0, 1.0f, false}, {"start offset -40", -40, 1.0f, false}, {"start offset +40", 40, 1.0f, false},
        {"speed -10%", 0, 0.9f, false}, {"speed +10%", 0, 1.1f, false}, {"first sample invalid", 0, 1.0f, true},
    };
    for (int cells = 1; cells <= 3; ++cells) {
        for (const Cfg &cf : cfgs) {
            int done = 0, n = 0; float emin = 1e9f, emax = -1e9f;
            for (uint32_t seed = 1; seed <= 40; ++seed) {
                Scn sc; sc.cells = cells; sc.wallOffsetMm = cf.off; sc.speedScale = cf.speed; sc.noise = true;
                sc.seed = seed * 7919u + cells; sc.firstSampleInvalid = cf.firstInvalid;
                const ScnResult r = runScn(sc);
                ++n;
                if (r.status != core::PrimitiveStatus::COMPLETED) printf("    legit x%d %s seed %u: status=%d cause=%d at %d ms travel %.0f wall %.0f\n", cells, cf.name, (unsigned)sc.seed, (int)r.status, (int)r.cause, r.stopMs, r.travelAtStop, r.wallPos);
                if (r.status == core::PrimitiveStatus::COMPLETED) {
                    ++done;
                    if (r.errToWall < emin) emin = r.errToWall;
                    if (r.errToWall > emax) emax = r.errToWall;
                }
            }
            printf("  legit x%d %-22s DONE %d/%d, final distance-to-stop error %.0f..%.0f mm\n", cells, cf.name, done, n, emin, emax);
            char msg[120];
            snprintf(msg, sizeof(msg), "legit x%d %s: %d/%d DONE", cells, cf.name, done, n);
            TEST_ASSERT_EQUAL_INT_MESSAGE(n, done, msg);
        }
    }
}

// OFFSET-START ACCEPTANCE (safety-review F2, 2026-11-17): the anchor fix must let a legitimate
// FWD_CELL start pass even when the robot sits +-110/+-120 mm off the cell centre (the ESCAPE
// soak measured +87..+110 mm after double TURN_180). 40 seeds each, sigma-20 noise + 25% dropout
// (same plant as the matrix above; the review measured 13/20 at -120 before the fix).
// -150 stays informational: the true wall then reads 265 mm, within 1 sigma of the
// FRONT_IMMEDIATE_OBSTACLE_MM=250 start gate, which the anchor cannot repair (documented limit;
// the re-centre after turns is what keeps offsets that large from reaching a FWD).
void test_fwd_cell_offset_start_pm120_and_pm110_pass_40_seeds() {
    struct Cfg { const char *name; float off; };
    static const Cfg cfgs[] = {
        {"offset -120", -120.0f}, {"offset -110", -110.0f},
        {"offset +110", +110.0f}, {"offset +120", +120.0f},
    };
    // Two seed families: the fixer's (k*7919+1) must stay 40/40 DONE. The safety
    // reviewer's adversarial family (k*131 - seeds 917/1310 false-blocked cause 4 at
    // travel 0-41 mm in review pass 2, condition C2) must have ZERO EARLY FALSE
    // BLOCKS after hardening: every seed is either DONE, or the move physically
    // completed (>= kFullTravelMm of the move) and only the F1 end-of-move
    // anchor check doubted the start (FAILED cause 8) - which routes the brain to
    // safe re-localisation, never a silent wrong cell. Cause 8 at full travel is
    // the documented, unavoidable band overlap between legit -120 starts
    // (achieved ~248 +- 13) and obstacles at 265 mm (achieved ~223 +- 14); the
    // threshold 225 must stay on the obstacle side (F1: real obstacles still FAIL).
    const uint32_t families[] = {7919u, 131u};
    // "Full travel" = the true move (wall 295 -> stop at gap 50 = 245 mm) minus what the APPROVED batch-7 align design may
    // legitimately leave short: (a) the A3 forward-creep model (worst-case speed 1.30, "can only undershoot") leaves up to
    // FWD_ALIGN_REFINE_TOL_MM (5) of residual that is deliberately not chased; (b) the 20-sample trimmed-mean of the noisy sim
    // sonar (25% dropout, low outliers) reads ~4 mm below the true gap, so a "converged" stop is ~4 mm further short than
    // est says (measured: seed 1966 est 49, true reading 53); (c) ~3 mm noise. Before batch 7 the bound was a flat 240
    // (= 250 - 10); tester run: fam 131 seeds 132/1966 stopped at 239.7/236.9 mm with cause 8 from an 18 mm LOW ANCHOR read
    // (the documented overlap). An early false block is travel 0-41 mm, an obstacle at 265 mm ends at ~212 mm (separate test),
    // so 245-5-4-3 = 233 still separates all three classes with >=20 mm margin.
    const float kFullTravelMm = 245.0f - static_cast<float>(config::FWD_ALIGN_REFINE_TOL_MM) - 4.0f - 3.0f;
    for (const Cfg &cf : cfgs) {
        for (uint32_t fam : families) {
            int done = 0, cause8Full = 0, n = 0;
            for (uint32_t seed = 1; seed <= 40; ++seed) {
                Scn sc; sc.cells = 1; sc.wallOffsetMm = cf.off; sc.noise = true;
                sc.seed = seed * fam + 1u;
                const ScnResult r = runScn(sc);
                ++n;
                const bool ok = r.status == core::PrimitiveStatus::COMPLETED ||
                                (fam == 131u && r.cause == 8 && r.travelAtStop >= kFullTravelMm);
                if (!ok)
                    printf("    offset %+.0f fam %u seed %u: status=%d cause=%d at %d ms travel %.2f wall %.0f\n",
                           cf.off, (unsigned)fam, (unsigned)sc.seed, (int)r.status, (int)r.cause, r.stopMs, r.travelAtStop, r.wallPos);
                if (r.status == core::PrimitiveStatus::COMPLETED) ++done;
                else if (r.cause == 8 && r.travelAtStop >= kFullTravelMm) ++cause8Full;
                TEST_ASSERT_TRUE_MESSAGE(ok, "offset start must be DONE or full-travel cause-8 re-localisation");
            }
            printf("  offset-start x1 %-13s fam %5u DONE %d/%d (cause8-at-full-travel %d)\n",
                   cf.name, (unsigned)fam, done, n, cause8Full);
            if (fam == 7919u) {
                char msg[120];
                snprintf(msg, sizeof(msg), "offset-start x1 %s fam %u: %d/%d DONE", cf.name, (unsigned)fam, done, n);
                TEST_ASSERT_EQUAL_INT_MESSAGE(n, done, msg);
            }
        }
    }
    int done = 0;
    for (uint32_t seed = 1; seed <= 20; ++seed) {
        Scn sc; sc.cells = 1; sc.wallOffsetMm = -150.0f; sc.noise = true;
        sc.seed = seed * 7919u + 1u;
        const ScnResult r = runScn(sc);
        if (r.status == core::PrimitiveStatus::COMPLETED) ++done;
        else printf("    offset -150 seed %u: status=%d cause=%d at %d ms (documented: start-gate overlap)\n",
                    (unsigned)sc.seed, (int)r.status, (int)r.cause, r.stopMs);
    }
    printf("  offset-start x1 offset -150  DONE %d/20 (informational, documented limit)\n", done);
}

// STATIC OBSTACLE INSIDE THE ANCHOR WINDOW (safety-review F1): a foreign object already 265-414 mm
// ahead at FWD start (true wall at 415) is within the anchor window, so the anchor adopts it and the
// align drives to 45 mm from the OBSTACLE. The move must never make contact, and it must never end
// DONE with less than FWD_ANCHOR_MIN_TRAVEL_MM of travel: DONE below that is a silent short move
// (the brain would advance the pose a full cell). FAILED(OBSTACLE_BLOCKED) is the required outcome
// there so the brain re-localises from the front range. Deterministic (no noise); a noisy
// informational sweep follows.
void test_fwd_cell_static_obstacle_inside_anchor_window_never_silent() {
    for (float obs : {265.0f, 300.0f, 350.0f}) {
        Scn sc; sc.cells = 1; sc.wall = true; sc.obsAtStartMm = obs;   // true wall at 415 behind it
        const ScnResult r = runScn(sc);
        const float clr = r.obsPos - r.finalTravel;
        const float minTravel = static_cast<float>(config::FWD_ANCHOR_MIN_TRAVEL_MM) - 2.0f;  // 2 mm plant tolerance
        char msg[200];
        snprintf(msg, sizeof(msg), "obsAtStart %.0f: status=%d cause=%d at %d ms travel %.1f clearance %.1f",
                 obs, (int)r.status, (int)r.cause, r.stopMs, r.travelAtStop, clr);
        printf("  static obstacle @%.0f mm: %s cause=%d at %d ms, travel %.1f mm, clearance %.1f mm\n",
               obs, r.status == core::PrimitiveStatus::FAILED ? "FAILED" :
                    r.status == core::PrimitiveStatus::COMPLETED ? "DONE" : "OTHER",
               (int)r.cause, r.stopMs, r.travelAtStop, clr);
        TEST_ASSERT_TRUE_MESSAGE(clr > 0.0f, msg);                    // never touched
        if (r.status == core::PrimitiveStatus::COMPLETED) {
            TEST_ASSERT_TRUE_MESSAGE(r.travelAtStop >= minTravel, msg);   // never a silent short DONE
        } else {
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
                                            static_cast<uint8_t>(r.failReason), msg);
        }
    }
    // Noisy informational sweep: only contact-freedom is asserted (DONE/FAILED boundary is stochastic).
    for (float obs : {265.0f, 300.0f, 350.0f}) {
        float minClr = 1e9f; int done = 0;
        for (uint32_t seed = 1; seed <= 20; ++seed) {
            Scn sc; sc.cells = 1; sc.wall = true; sc.obsAtStartMm = obs; sc.noise = true;
            sc.seed = seed * 131u;
            const ScnResult r = runScn(sc);
            if (r.status == core::PrimitiveStatus::COMPLETED) ++done;
            const float clr = r.obsPos - r.finalTravel;
            if (clr < minClr) minClr = clr;
            char msg[160];
            snprintf(msg, sizeof(msg), "obsAtStart %.0f seed %u: status=%d cause=%d clearance %.1f",
                     obs, (unsigned)sc.seed, (int)r.status, (int)r.cause, clr);
            TEST_ASSERT_TRUE_MESSAGE(clr > 0.0f, msg);
        }
        printf("  static obstacle @%.0f mm noisy: DONE %d/20, min clearance %.1f mm (informational)\n",
               obs, done, minClr);
    }
}

// JAMMED NOSE, BLIND FRONT, ZERO TRAVEL (S-MIX false escape, matrix s_mix_run1_20261118-212958,
// 2026-11-18; HARDENED 2026-11-19 per the design review): the robot stood nose-to-wall at a
// doorway corner; every front sample of the whole FWD_CELL was INVALID (origin inside the 20 mm
// blind zone / beam past the corner), so no start gate, no anchor, no floor, no blind rule
// applied; the time model ran out with ZERO travel and the align's no-valid-echo finish reported
// DONE. Three such DONEs advanced the brain a full cell each and it declared ESCAPED with the
// body 31 cm inside the maze. The 2026-11-18 sides rule ("blind + side structure = FAILED") had
// two holes: a junction jam with BOTH sides open read like "outside" (FALSE DONE), and a real
// doorway crossing with jamb echoes on the sides FALSE-FAILED. The rule is now HISTORY-based
// (the manual close-then-invalid idea): the last VALID front reading close + now blind =
// blocked, whatever the sides read; no recent close reading = genuinely open. The nose cannot
// BE inside the dead zone without a prior close approach, so every jam scenario is seeded with
// a real approach move first (plant upgrade, same justification class as the 2026-11-18 harness
// fixes: the old fresh-controller jam was an unphysical teleport into the blind zone).
void test_fwd_cell_jammed_blind_front_zero_travel_fails_never_done() {
    Scn approach;                                    // a normal 1-cell move: aligns ~150 mm from the wall
    for (float gap : {5.0f, 12.0f, 18.0f}) {          // nose inside the blind zone, wall impassable
        Scn jam;
        jam.cells = 1;
        jam.wallOffsetMm = gap - 50.0f - 365.0f;      // wallPos = gap mm ahead of the sonar face
        jam.hardBlockTravelMm = 0.0f;                 // the chassis is already against it
        const SeqResult r = runScnSeq(approach, jam, 0);
        char msg[160];
        snprintf(msg, sizeof(msg), "gap %.0f mm: approach=%d jam=%d cause=%d at %d ms travel %.1f",
                 gap, (int)r.a.status, (int)r.b.status, (int)r.b.cause, r.b.stopMs, r.b.travelAtStop);
        printf("  jammed blind @%.0f mm: %s cause=%d at %d ms, travel %.1f mm\n", gap,
               r.b.status == core::PrimitiveStatus::FAILED ? "FAILED" :
               r.b.status == core::PrimitiveStatus::COMPLETED ? "DONE" : "OTHER",
               (int)r.b.cause, r.b.stopMs, r.b.travelAtStop);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::COMPLETED),
                                      static_cast<int>(r.a.status), "approach move must DONE");
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::FAILED),
                                      static_cast<int>(r.b.status), msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
                                        static_cast<uint8_t>(r.b.failReason), msg);
        TEST_ASSERT_TRUE_MESSAGE(r.b.travelAtStop < 2.0f, msg);   // ~zero travel, as in the live run
        TEST_ASSERT_EQUAL_INT_MESSAGE(9, r.b.cause, msg);         // the close-then-blind cause
    }
    // HOLE (i) of the design review: the SAME jam at a junction/crossroads - BOTH sides
    // open (the side sonars read exactly what they read outside the maze). The sides rule
    // called this DONE (a silent one-cell pose error); the close history must fail it.
    for (float gap : {5.0f, 12.0f, 18.0f}) {
        Scn jam;
        jam.cells = 1;
        jam.wallOffsetMm = gap - 50.0f - 365.0f;
        jam.hardBlockTravelMm = 0.0f;
        jam.openSides = true;                          // crossroads: nothing beside the robot either
        const SeqResult r = runScnSeq(approach, jam, 0);
        char msg[160];
        snprintf(msg, sizeof(msg), "junction jam gap %.0f mm: status=%d cause=%d travel %.1f",
                 gap, (int)r.b.status, (int)r.b.cause, r.b.travelAtStop);
        printf("  junction jam @%.0f mm: %s cause=%d, travel %.1f mm\n", gap,
               r.b.status == core::PrimitiveStatus::FAILED ? "FAILED" :
               r.b.status == core::PrimitiveStatus::COMPLETED ? "DONE" : "OTHER",
               (int)r.b.cause, r.b.travelAtStop);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::FAILED),
                                      static_cast<int>(r.b.status), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(9, r.b.cause, msg);
        TEST_ASSERT_TRUE_MESSAGE(r.b.travelAtStop < 2.0f, msg);
    }
    // The same blocked move, x2 cells (a multi-cell FWD jammed from the start): also FAILED.
    {
        Scn jam;
        jam.cells = 2;
        jam.wallOffsetMm = 12.0f - 50.0f - 2.0f * 365.0f;
        jam.hardBlockTravelMm = 0.0f;
        const SeqResult r = runScnSeq(approach, jam, 0);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::FAILED),
                                      static_cast<int>(r.b.status), "x2 jammed blind must FAILED");
        TEST_ASSERT_TRUE_MESSAGE(r.b.travelAtStop < 2.0f, "x2 jammed blind: ~zero travel");
    }
    // Noisy jam: dropout + noise on top of the blind zone must not turn the block into a DONE.
    for (uint32_t seed = 1; seed <= 10; ++seed) {
        Scn jam;
        jam.wallOffsetMm = 12.0f - 50.0f - 365.0f;
        jam.hardBlockTravelMm = 0.0f;
        jam.noise = true;
        jam.seed = seed * 131u;
        const SeqResult r = runScnSeq(approach, jam, 0);
        char msg[160];
        snprintf(msg, sizeof(msg), "noisy jammed seed %u: status=%d cause=%d travel %.1f",
                 (unsigned)jam.seed, (int)r.b.status, (int)r.b.cause, r.b.travelAtStop);
        // With noise the wall can peek above 20 mm; the move may legitimately fail via the
        // ordinary obstacle invariants (cause 4/6/8) - but never DONE with ~zero travel.
        if (r.b.status == core::PrimitiveStatus::COMPLETED) {
            TEST_ASSERT_TRUE_MESSAGE(r.b.travelAtStop >=
                                     static_cast<float>(config::FWD_ANCHOR_MIN_TRAVEL_MM) - 2.0f, msg);
        } else {
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::OBSTACLE_BLOCKED),
                                            static_cast<uint8_t>(r.b.failReason), msg);
        }
    }
}

// REQUIREMENT A step 2 (review 2026-11-19, S-MIX run2: six blind NO_DATA FWDs completed
// DONE and advanced the belief 3->6 while the robot never moved): a FWD whose front was
// invalid for the WHOLE move must not be a plain DONE. The fully-outside signature (front +
// sides all blind, measured live 2026-11-18) used to end DONE; it now ends
// FAILED(TRAVEL_UNVERIFIED, diagnostic cause 10). The motion itself is unchanged (the time
// model still drives the cell - travel is what the firmware cannot VERIFY without one front
// echo); the BRAIN decides: inside the maze it re-senses / turn-checks / safe-faults, and
// only the exit clear-out legs get judged by the bounded side-echo confirm rule.
void test_fwd_cell_blind_front_open_sides_outside_fails_travel_unverified() {
    for (int cells = 1; cells <= 3; ++cells) {
        Scn sc;
        sc.cells = cells;
        sc.wall = false;          // nothing ahead within sonar range (open field past the exit)
        sc.openSides = true;      // nothing beside either: the robot is out
        const ScnResult r = runScn(sc);
        char msg[160];
        snprintf(msg, sizeof(msg), "outside x%d: status=%d cause=%d at %d ms travel %.1f",
                 cells, (int)r.status, (int)r.cause, r.stopMs, r.travelAtStop);
        printf("  outside open x%d: %s at %d ms, travel %.1f mm\n", cells,
               r.status == core::PrimitiveStatus::COMPLETED ? "DONE" :
               r.status == core::PrimitiveStatus::FAILED ? "FAILED" : "OTHER", r.stopMs, r.travelAtStop);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::FAILED),
                                      static_cast<int>(r.status), msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::TRAVEL_UNVERIFIED),
                                        static_cast<uint8_t>(r.failReason), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(10, r.cause, msg);
        // the wheels DID drive the time model out (it is the verification that is missing,
        // not the motion): at least half the commanded distance was covered
        TEST_ASSERT_TRUE_MESSAGE(r.finalTravel > 0.5f * cells * 365.0f, msg);
    }
}

// REQUIREMENT A step 2, the crossing family (design review hole (ii) re-based): a REAL
// exit crossing - the front looks through the doorway at the open field the whole move
// (nothing in range = INVALID, exactly like a dead-zone jam) while the sides still echo the
// doorway jambs / the last corridor walls. The 2026-11-18 sides rule FALSE-FAILED this; the
// 2026-11-19 history rule made it DONE; the run2 dissection then showed a blind DONE can
// never be trusted (the belief advanced on zero-travel moves). All three crossing variants
// now end FAILED(TRAVEL_UNVERIFIED) - the brain's confirm stage judges them from the side
// evidence (all-blind = its outside proof; near structure = safe fault), never the DONE bit.
void test_fwd_cell_blind_crossing_with_side_jambs_fails_travel_unverified() {
    // (a) The doorway itself: front open (no wall in range), jambs echoing on the sides.
    for (int cells = 1; cells <= 2; ++cells) {
        Scn cross;
        cross.cells = cells;
        cross.wall = false;          // open field through the doorway
        cross.openSides = false;     // sides read 175 mm structure: the jambs / last walls
        const ScnResult r = runScn(cross);
        char msg[120];
        snprintf(msg, sizeof(msg), "doorway x%d: status=%d cause=%d", cells, (int)r.status, (int)r.cause);
        printf("  doorway crossing x%d: %s at %d ms\n", cells,
               r.status == core::PrimitiveStatus::COMPLETED ? "DONE" :
               r.status == core::PrimitiveStatus::FAILED ? "FAILED" : "OTHER", r.stopMs);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::FAILED),
                                      static_cast<int>(r.status), msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::TRAVEL_UNVERIFIED),
                                        static_cast<uint8_t>(r.failReason), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(10, r.cause, msg);
    }
    // (b) The arm ages out: approach (arms ~150 mm at its align), then a 90-deg-turn's worth
    // of idle time, then the blind crossing - a genuine turn+cruise crossing finishes ~4.2 s
    // after the pre-turn align; FWD_CLOSE_BLIND_AGE_MS (3 s) released the close rule, and the
    // whole-move-blind rule now catches what the age window let through (run2's six moves).
    {
        Scn approach;
        Scn cross;
        cross.wall = false;          // open field through the doorway (the original block
                                     // left wall=true: it silently tested a NORMAL wall move
                                     // and passed vacuously - found by the stricter assert)
        const SeqResult r = runScnSeq(approach, cross, 3500);
        char msg[120];
        snprintf(msg, sizeof(msg), "aged arm: approach=%d cross=%d cause=%d",
                 (int)r.a.status, (int)r.b.status, (int)r.b.cause);
        printf("  aged-arm crossing: %s at %d ms\n",
               r.b.status == core::PrimitiveStatus::COMPLETED ? "DONE" : "FAILED", r.b.stopMs);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::COMPLETED),
                                      static_cast<int>(r.a.status), "approach must stay DONE");
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::FAILED),
                                      static_cast<int>(r.b.status), msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::TRAVEL_UNVERIFIED),
                                        static_cast<uint8_t>(r.b.failReason), msg);
    }
    // (c) A valid FAR reading cleared the arm: approach (arms ~150 mm), a corridor move whose
    // front reads ~780 mm the whole way (noted, > FWD_CLOSE_BLIND_MM), then the blind open
    // field with jambs on the sides - sonar-indistinguishable from a jam; also
    // FAILED(TRAVEL_UNVERIFIED). The corridor move itself keeps a valid front: still DONE.
    {
        MockClock clock;
        core::PrimitiveController c;
        Scn approach;
        (void)runMove(approach, c, clock);
        Scn corridor;
        corridor.wall = true;
        corridor.wallOffsetMm = 365.0f;    // wall 2 cells ahead: reads ~780 mm the whole way
        const ScnResult rc = runMove(corridor, c, clock);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::COMPLETED),
                                      static_cast<int>(rc.status), "corridor move must DONE");
        Scn cross;
        cross.wall = false;                // then the open field, jambs on the sides
        const ScnResult r = runMove(cross, c, clock);
        printf("  far-cleared arm crossing: %s at %d ms\n",
               r.status == core::PrimitiveStatus::COMPLETED ? "DONE" : "FAILED", r.stopMs);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::FAILED),
                                      static_cast<int>(r.status), "far-cleared arm: crossing must FAIL(TRAVEL_UNVERIFIED)");
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::TRAVEL_UNVERIFIED),
                                        static_cast<uint8_t>(r.failReason), "far-cleared arm: reason");
    }
}


// A NORMAL FWD AGAINST ITS DESTINATION WALL IS UNCHANGED (regression companion of the two above):
// deterministic + noisy legit moves with a visible end wall must still end DONE, aligned.
void test_fwd_cell_normal_wall_moves_still_done_after_blind_fix() {
    {
        Scn sc;   // deterministic nominal
        const ScnResult r = runScn(sc);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::COMPLETED),
                                      static_cast<int>(r.status), "nominal must stay DONE");
        TEST_ASSERT_TRUE_MESSAGE(r.errToWall < 12.0f && r.errToWall > -12.0f, "aligned within +-12 mm");
    }
    int done = 0;
    for (uint32_t seed = 1; seed <= 20; ++seed) {
        Scn sc; sc.noise = true; sc.seed = seed * 7919u + 3u;
        const ScnResult r = runScn(sc);
        if (r.status == core::PrimitiveStatus::COMPLETED) ++done;
        char msg[120];
        snprintf(msg, sizeof(msg), "normal noisy seed %u: status=%d cause=%d",
                 (unsigned)sc.seed, (int)r.status, (int)r.cause);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(core::PrimitiveStatus::COMPLETED),
                                      static_cast<int>(r.status), msg);
    }
    printf("  normal wall moves after blind fix: DONE %d/20 noisy\n", done);
}

// ---- Post-turn re-centre plant (safety-review F3/F4/F5): pivot at 40 cdeg/tick, then the
// re-centre creep is integrated from the MEAN wheel PWM with the sim mapping (3.2 mm/s per PWM
// above the 64 deadband), first-order tau 50/80 ms. The mock IMU lands the pivot deterministically
// at target + residualCdeg (residual inside the legal TURN_TOLERANCE_CDEG band exercises the
// heading-hold correction asymmetry that caused the 193 mm overshoot). The gate reading can differ
// from the median the re-measure sees (switchMs after the pivot ends) to probe the re-decide.
struct TurnScn {
    int16_t gateMm = 530;          // front reading at the recentre gate (after turn settle)
    bool gateValid = true;
    int16_t medianMm = 530;        // what later fresh samples return (median re-decide input)
    int16_t residualCdeg = -280;   // where the pivot lands relative to the target cardinal
    float creepSpeedScale = 1.0f;
    int switchAfterPivotMs = -1;   // >=0: switch gateMm -> medianMm this long after the pivot ended
    int preemptAtCreepMs = -1;     // >=0: issue a STOP primitive this far into the creep
    int abortAtCreepMs = -1;       // >=0: abort(LINK_LOST) this far into the creep
    int16_t sideMm = 400;          // side sonar reading (for near perimeter check)
    int16_t histFrontMm = 0;       // prior valid front reading for close-history check
    // Batch-6 RCA P6 stale-median scenarios (the HAL median lags the nose): after the pivot ends the front stays VALID at
    // gateMm with NO new generation for holdStaleMs, then the latest sample turns INVALID (nose in the dead zone, invalid
    // samples never bump the generation). holdStaleMs < 0: normal 120 ms cadence. frozenGenForever: valid and frozen for good.
    int holdStaleMs = -1;
    bool frozenGenForever = false;
    // Batch-7 RCA P-C: blind -> blind turn. The front is INVALID for the whole run and (invalid samples never bump the
    // generation) the sample generation never changes: the old gate never saw a "fresh" sample and never backed off.
    bool invalidFrozenGen = false;
};
struct TurnResult {
    core::PrimitiveStatus status = core::PrimitiveStatus::RUNNING;
    proto::PrimitiveFailReason failReason = proto::PrimitiveFailReason::OBSTACLE_BLOCKED;
    int doneMs = -1;
    float travelMm = 0.0f;         // signed integrated creep travel (+ forward)
    int creepOnMs = 0;             // total wheel-on time during the creep
    uint8_t cause = 0;
    bool preempted = false;
    int16_t motorsAfterPreempt = -1;   // pwmL one tick after the preemption (0 = cut)
    int32_t ticksTraveled = 0;
    int pivotEndMs = -1;
};
static TurnResult runTurnRecentre(const TurnScn &ts) {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu;
    core::PrimitiveController c;
    c.setHeadingReference(0);
    TurnResult r;
    imu.headingCdeg = 18000;                        // TURN_L90 target = cardinal 27000 == -9000 wrapped
    range.frontRangeMm = ts.gateMm; range.frontValid = ts.gateValid;
    range.leftRangeMm = ts.sideMm; range.leftValid = true;
    range.rightRangeMm = ts.sideMm; range.rightValid = true;
    if (ts.histFrontMm > 0) {
        c.noteFrontValid(ts.histFrontMm, clock.millis());
    }
    range.frontSampleGen = 1; range.frontSampleTsMs = clock.millis();
    c.start(turnCmd(static_cast<uint8_t>(proto::PrimitiveType::TURN_L90)), motor, range, imu, clock.millis());
    float travel = 0, v = 0;
    bool pivotSeen = false; int pivotEndMs = -1, pivotTicks = 0;
    int creepTicks = 0; bool switched = false;
    float wallAt = static_cast<float>(ts.gateMm);   // surface position: reading = wallAt - travel
    uint32_t gen = 1; int nextGenMs = -1;
    for (int tMs = 10; tMs <= 16000; tMs += 10) {
        clock.advance(10);
        const int pwL = motor.pwmL, pwR = motor.pwmR;
        const bool pivot = (pwL < 0 && pwR > 0) || (pwL > 0 && pwR < 0);
        if (pivot) { pivotSeen = true; ++pivotTicks;
            const int dir = (pwR > 0) ? 1 : -1;     // positive yaw = left pivot (right wheel fwd)
            imu.headingCdeg = static_cast<int16_t>((imu.headingCdeg + dir * 40 + 36000) % 36000);
        } else if (pivotSeen && pivotEndMs < 0) {
            pivotEndMs = tMs;
            // The +40 cdeg/tick stepping lands wherever it first enters the band (from 18000 that
            // is target-280). Snap to the requested residual so the case under test is exact.
            imu.headingCdeg = static_cast<int16_t>(((27000 + ts.residualCdeg) % 36000 + 36000) % 36000);
        }
        if (ts.switchAfterPivotMs >= 0 && pivotEndMs > 0 && !switched && tMs - pivotEndMs >= ts.switchAfterPivotMs) {
            wallAt = static_cast<float>(ts.medianMm); switched = true;   // a different surface appears
        }
        const int pw = (pwL + pwR) / 2;             // linear speed from the mean wheel PWM
        float target = 0.0f;
        if (!pivot && std::abs(pw) > 64) target = (pw > 0 ? 1.0f : -1.0f) * 3.2f * (std::abs(pw) - 64) * ts.creepSpeedScale;
        if (target != 0.0f) ++creepTicks;
        const float tau = (std::fabs(target) >= std::fabs(v)) ? 50.0f : 80.0f;
        v += (target - v) * (10.0f / tau);
        travel += v * 0.010f;
        // The reading tracks the surface as the robot creeps (closed-loop input).
        if (wallAt - travel > 20.0f) {
            range.frontValid = true;
            range.frontRangeMm = static_cast<int16_t>(wallAt - travel);
        } else {
            range.frontValid = false;
            range.frontRangeMm = 20;
        }
        if (ts.invalidFrozenGen) { range.frontValid = false; range.frontRangeMm = 0; }
        const bool staleScn = pivotEndMs > 0 &&
            (ts.frozenGenForever || (ts.holdStaleMs >= 0 && tMs - pivotEndMs < ts.holdStaleMs));
        if (staleScn) {
            range.frontValid = true;                                // stale VALID median: no new generation arrives
            range.frontRangeMm = ts.gateMm;
        } else if (ts.holdStaleMs >= 0 && pivotEndMs > 0) {
            range.frontValid = false;                               // then the dead zone: invalid samples
            range.frontRangeMm = 20;
        }
        if (nextGenMs < 0) nextGenMs = tMs;
        if (tMs >= nextGenMs) {                      // fresh sample every 120 ms (generous vs the 180 ms no-priority cadence)
            if (!staleScn && !ts.invalidFrozenGen) { ++gen; range.frontSampleGen = gen; range.frontSampleTsMs = clock.millis(); }
            nextGenMs += 120;
        }
        if (ts.preemptAtCreepMs >= 0 && creepTicks * 10 == ts.preemptAtCreepMs) {
            proto::CmdPrimitiveMsg stop{};
            stop.request_id = 99; stop.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::STOP); stop.param = 0;
            c.start(stop, motor, range, imu, clock.millis());
            r.preempted = true;
        }
        if (ts.abortAtCreepMs >= 0 && creepTicks * 10 == ts.abortAtCreepMs) {
            c.abort(motor, proto::PrimitiveFailReason::LINK_LOST);
            r.preempted = true;
        }
        const core::PrimitiveStatus st = c.update(motor, range, imu, clock.millis());
        if (r.preempted && r.motorsAfterPreempt < 0) r.motorsAfterPreempt = motor.pwmL;
        if (st != core::PrimitiveStatus::RUNNING) {
            r.status = st; r.doneMs = tMs; r.cause = c.getBlockCause(); r.failReason = c.getFailReason();
            break;
        }
    }
    r.travelMm = travel; r.creepOnMs = creepTicks * 10;
    r.ticksTraveled = c.getTicksTraveled();
    r.pivotEndMs = pivotEndMs;
    return r;
}

// RE-CENTRE BOUND (safety-review F3 + F5): with the turn legally settled at target-280 cdeg the
// heading-hold correction raises the MEAN creep PWM (the MIN_PWM floor lifts the slow wheel), so an
// open-loop timed creep overshot 193 mm for a 120 mm command (review measurement). The creep must
// stay bounded by RECENTER_MAX_MOVE_MM regardless of residual heading error, and a reverse
// re-centre (no rear sensor) by RECENTER_REVERSE_MAX_MM. Cases beyond the reverse cap must SKIP.
void test_recentre_creep_bounded_with_residual_heading_error_and_hard_caps() {
    struct C { const char *name; int16_t gate; int16_t residual; float maxMove; float maxBack; };
    static const C rows[] = {
        // gate 530 -> nearest canonical 410, err +120: forward move at the cap
        {"fwd err +120, residual -280", 530, -280, 122.0f, 1e9f},
        {"fwd err +120, residual 0",    530,    0, 122.0f, 1e9f},
        // gate 290 -> err -120: reverse beyond the 80 mm no-rear-sensor cap -> must SKIP (0 mm)
        {"rev err -120, residual 0",    290,    0, 122.0f, 82.0f},
        {"rev err -120, residual -280", 290, -280, 122.0f, 82.0f},
        // gate 330 -> err -80: at the reverse cap, bounded move
        {"rev err -80, residual -280",  330, -280, 122.0f, 82.0f},
    };
    for (const C &row : rows) {
        TurnScn ts; ts.gateMm = row.gate; ts.medianMm = row.gate; ts.residualCdeg = row.residual;
        // residualCdeg is realised by the plant's 40 cdeg/tick stepping: start the pivot from a
        // heading that lands exactly target+residual (see runTurnRecentre; -280 lands natively).
        const TurnResult t = runTurnRecentre(ts);
        const float moved = std::fabs(t.travelMm);
        char msg[200];
        snprintf(msg, sizeof(msg), "%s: status=%d cause=%d at %d ms, creep %d ms, travel %.1f mm",
                 row.name, (int)t.status, (int)t.cause, t.doneMs, t.creepOnMs, t.travelMm);
        printf("  recentre %-28s -> %s cause=%d at %d ms, creep %d ms, travel %+.1f mm\n", row.name,
               t.status == core::PrimitiveStatus::COMPLETED ? "COMPLETED" :
               t.status == core::PrimitiveStatus::FAILED ? "FAILED" : "RUNNING",
               (int)t.cause, t.doneMs, t.creepOnMs, t.travelMm);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED),
                                        static_cast<uint8_t>(t.status), msg);   // no false TIMEOUT
        TEST_ASSERT_TRUE_MESSAGE(moved <= row.maxMove, msg);                    // hard cap 120 mm + coast
        if (t.travelMm < -0.5f) TEST_ASSERT_TRUE_MESSAGE(moved <= row.maxBack, msg);   // reverse cap 80 mm + coast
    }
}

// RE-CENTRE RE-DECIDE HYGIENE (safety-review F4): the gate reading is only a gate; the phase-1
// median re-decides. A median inside the sonar's unreliable minimum (<30 mm) or beyond the
// re-centre window (>570 mm) must SKIP with zero wheel motion.
void test_recentre_median_out_of_range_skips_without_motion() {
    {   // gate ok (100 -> err -55), then the median arrives at 25 mm (< RECENTER_MIN_FRONT_MM)
        TurnScn ts; ts.gateMm = 100; ts.medianMm = 25; ts.switchAfterPivotMs = 400;
        const TurnResult t = runTurnRecentre(ts);
        char msg[160];
        snprintf(msg, sizeof(msg), "median 25: status=%d travel %.1f creep %d ms", (int)t.status, t.travelMm, t.creepOnMs);
        printf("  recentre median 25 mm (sub-minimum): %s, travel %+.1f mm, creep %d ms\n",
               t.status == core::PrimitiveStatus::COMPLETED ? "COMPLETED" : "OTHER", t.travelMm, t.creepOnMs);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED),
                                        static_cast<uint8_t>(t.status), msg);
        TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) < 0.5f, msg);   // no wheel motion
    }
    {   // gate ok (490 -> err +80 forward), then the median arrives at 600 mm (> RECENTER_MAX_FRONT_MM)
        TurnScn ts; ts.gateMm = 490; ts.medianMm = 600; ts.switchAfterPivotMs = 400;
        const TurnResult t = runTurnRecentre(ts);
        char msg[160];
        snprintf(msg, sizeof(msg), "median 600: status=%d travel %.1f creep %d ms", (int)t.status, t.travelMm, t.creepOnMs);
        printf("  recentre median 600 mm (beyond window): %s, travel %+.1f mm, creep %d ms\n",
               t.status == core::PrimitiveStatus::COMPLETED ? "COMPLETED" : "OTHER", t.travelMm, t.creepOnMs);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED),
                                        static_cast<uint8_t>(t.status), msg);
        TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) < 0.5f, msg);
    }
}

// RE-CENTRE PREEMPTION (safety-review deliverable): STOP and abort() during the creep cut the
// wheels at once (the creep re-issues setPwm every 10 ms tick, so preemption lands within a tick).
void test_recentre_creep_preempted_by_stop_and_abort_cuts_motors() {
    {   // STOP primitive mid-creep
        TurnScn ts; ts.gateMm = 530; ts.medianMm = 530; ts.residualCdeg = 0; ts.preemptAtCreepMs = 30;
        const TurnResult t = runTurnRecentre(ts);
        char msg[160];
        snprintf(msg, sizeof(msg), "STOP mid-creep: preempted=%d status=%d motorsAfter=%d",
                 (int)t.preempted, (int)t.status, (int)t.motorsAfterPreempt);
        printf("  recentre STOP mid-creep: status=%d, motors one tick after: pwmL=%d\n", (int)t.status, (int)t.motorsAfterPreempt);
        TEST_ASSERT_TRUE_MESSAGE(t.preempted, msg);
        TEST_ASSERT_EQUAL_INT16_MESSAGE(0, static_cast<int16_t>(t.motorsAfterPreempt), msg);
        TEST_ASSERT_TRUE(t.status == core::PrimitiveStatus::COMPLETED || t.status == core::PrimitiveStatus::FAILED);
    }
    {   // abort(LINK_LOST) mid-creep
        TurnScn ts; ts.gateMm = 530; ts.medianMm = 530; ts.residualCdeg = 0; ts.abortAtCreepMs = 30;
        const TurnResult t = runTurnRecentre(ts);
        char msg[160];
        snprintf(msg, sizeof(msg), "abort mid-creep: preempted=%d status=%d motorsAfter=%d",
                 (int)t.preempted, (int)t.status, (int)t.motorsAfterPreempt);
        printf("  recentre abort mid-creep: status=%d fail=%d, motors one tick after: pwmL=%d\n",
               (int)t.status, (int)t.failReason, (int)t.motorsAfterPreempt);
        TEST_ASSERT_TRUE_MESSAGE(t.preempted, msg);
        TEST_ASSERT_EQUAL_INT16_MESSAGE(0, static_cast<int16_t>(t.motorsAfterPreempt), msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED),
                                        static_cast<uint8_t>(t.status), msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(proto::PrimitiveFailReason::LINK_LOST),
                                        static_cast<uint8_t>(t.failReason), msg);
    }
}

void test_post_turn_backoff_on_deadzone_with_close_history() {
    TurnScn ts;
    ts.gateMm = 15;
    ts.gateValid = false;
    ts.medianMm = 15;
    ts.sideMm = 120; // sideNear == true
    ts.residualCdeg = 0;
    const TurnResult t = runTurnRecentre(ts);
    char msg[160];
    snprintf(msg, sizeof(msg), "deadzone backoff: status=%d travel %.1f creep %d ms",
             (int)t.status, t.travelMm, t.creepOnMs);
    printf("  recentre post-turn deadzone back-off (close side): %s, travel %+.1f mm, creep %d ms\n",
           t.status == core::PrimitiveStatus::COMPLETED ? "COMPLETED" : "OTHER", t.travelMm, t.creepOnMs);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED),
                                    static_cast<uint8_t>(t.status), msg);
    TEST_ASSERT_TRUE_MESSAGE(t.travelMm < -5.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) <= 82.0f, msg);
}

void test_post_turn_backoff_on_deadzone_without_side_near() {
    // A2 case: open hallway flanks (sideMm=400 > 175) and no closeHist.
    // Unconditional deadzone trigger still pulls nose back by bounded creep (<= 40 mm).
    TurnScn ts;
    ts.gateMm = 15;
    ts.gateValid = false;
    ts.medianMm = 15;
    ts.sideMm = 400; // sideNear == false
    ts.histFrontMm = 0; // closeHist == false
    ts.residualCdeg = 0;
    const TurnResult t = runTurnRecentre(ts);
    char msg[160];
    snprintf(msg, sizeof(msg), "deadzone backoff open flanks: status=%d travel %.1f creep %d ms",
             (int)t.status, t.travelMm, t.creepOnMs);
    printf("  recentre post-turn deadzone back-off (open flanks): %s, travel %+.1f mm, creep %d ms\n",
           t.status == core::PrimitiveStatus::COMPLETED ? "COMPLETED" : "OTHER", t.travelMm, t.creepOnMs);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED),
                                    static_cast<uint8_t>(t.status), msg);
    TEST_ASSERT_TRUE_MESSAGE(t.travelMm < -5.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) <= 82.0f, msg);
    TEST_ASSERT_EQUAL_INT32_MESSAGE(40, t.ticksTraveled, "post-turn back-off must report 40 mm backoff displacement in ticks_traveled");
}

// BATCH-6 RCA P6 (a stale pre-contact median must not pass as "centred"): after the pivot the front value is still the
// VALID 47 mm of the last moments before the nose touched the wall (canonical target 45 => "aligned", no creep), no new
// sample has arrived, and then the sonar goes invalid (nose inside the 20 mm dead zone). The gate must wait for fresh
// samples (bounded) and then run the back-off; the old gate decided on the stale 47 and returned COMPLETED at once.
void test_post_turn_gate_waits_for_fresh_samples_stale_median_then_deadzone_backs_off() {
    TurnScn ts;
    ts.gateMm = 47; ts.gateValid = true; ts.medianMm = 47; ts.residualCdeg = 0; ts.sideMm = 90;
    ts.holdStaleMs = 300;
    const TurnResult t = runTurnRecentre(ts);
    char msg[200];
    snprintf(msg, sizeof(msg), "stale 47 then dead zone: status=%d travel %.1f creep %d ms ticks %d done %d pivotEnd %d",
             (int)t.status, t.travelMm, t.creepOnMs, (int)t.ticksTraveled, t.doneMs, t.pivotEndMs);
    printf("  post-turn gate stale median then dead zone: %s\n", msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
    TEST_ASSERT_TRUE_MESSAGE(t.travelMm < -5.0f, msg);                                  // the back-off ran (old gate: 0 mm)
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) <= 82.0f, msg);                      // and stayed bounded
    TEST_ASSERT_EQUAL_INT32_MESSAGE(40, t.ticksTraveled, "reported back-off displacement");
}

// ... and a stale VALID reading that never gets a fresh sample must not hang the turn: the wait is bounded and the
// existing decision then runs (here the reading is "aligned": no motion, COMPLETED within the bound).
void test_post_turn_gate_freshness_wait_is_bounded() {
    TurnScn ts;
    ts.gateMm = 47; ts.gateValid = true; ts.medianMm = 47; ts.residualCdeg = 0;
    ts.frozenGenForever = true;
    const TurnResult t = runTurnRecentre(ts);
    char msg[200];
    snprintf(msg, sizeof(msg), "frozen valid: status=%d travel %.1f done %d pivotEnd %d", (int)t.status, t.travelMm, t.doneMs, t.pivotEndMs);
    printf("  post-turn gate frozen valid sample (bounded wait): %s\n", msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) < 0.5f, msg);
    TEST_ASSERT_TRUE_MESSAGE(t.pivotEndMs > 0 && t.doneMs - t.pivotEndMs <= 800, msg);   // TURN_GATE_FRESH_MAX_MS 600 + settle/tick slack
}

// A healthy turn (fresh samples keep arriving, reading aligned) pays at most ~2 sonar periods for the gate.
void test_post_turn_gate_with_fresh_samples_adds_at_most_two_sonar_periods() {
    TurnScn ts;
    ts.gateMm = 47; ts.gateValid = true; ts.medianMm = 47; ts.residualCdeg = 0;
    const TurnResult t = runTurnRecentre(ts);
    char msg[200];
    snprintf(msg, sizeof(msg), "fresh 47: status=%d travel %.1f done %d pivotEnd %d", (int)t.status, t.travelMm, t.doneMs, t.pivotEndMs);
    printf("  post-turn gate fresh samples: %s\n", msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) < 0.5f, msg);
    TEST_ASSERT_TRUE_MESSAGE(t.pivotEndMs > 0 && t.doneMs - t.pivotEndMs <= 150 + 2 * 120 + 40, msg);
}


// ---- Batch-7 RCA P-C: a blind -> blind turn must get its back-off (and so the brain its probe credit). The generation never
// changes (invalid samples never bump it), so the old `fGen != turnStartFrontGen_` gate called the invalid sample stale.
void test_post_turn_backoff_when_front_blind_before_and_after_the_pivot_frozen_generation() {
    TurnScn ts;
    ts.gateMm = 0; ts.gateValid = false; ts.medianMm = 0; ts.residualCdeg = 0; ts.sideMm = 120;
    ts.invalidFrozenGen = true;
    const TurnResult t = runTurnRecentre(ts);
    char msg[200];
    snprintf(msg, sizeof(msg), "blind->blind: status=%d travel %.1f ticks %d done %d pivotEnd %d",
             (int)t.status, t.travelMm, (int)t.ticksTraveled, t.doneMs, t.pivotEndMs);
    printf("  post-turn blind->blind back-off (frozen generation): %s\n", msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
    TEST_ASSERT_TRUE_MESSAGE(t.travelMm < -5.0f, msg);                    // the reverse ran (red before P-C: 0 mm)
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) <= 82.0f, msg);        // bounded by the reverse cap
    TEST_ASSERT_EQUAL_INT32_MESSAGE(40, t.ticksTraveled, "the 40 mm is reported (brain probe credit)");
    TEST_ASSERT_TRUE_MESSAGE(t.pivotEndMs > 0 && t.doneMs > t.pivotEndMs, msg);
}

// ---- Batch-7 RCA A2 / design question Q4: the brain-requested wide re-centre (PrimitiveType::RECENTRE).
struct WideScn {
    int16_t wallMm = 239;            // distance to the surface in front at t=0
    bool flicker = false;            // readings jump +-60 mm (a graze): no stable ruler
    bool frozenReading = false;      // the reading never follows the robot (lying sensor)
    int preemptAtCreepMs = -1;       // >=0: STOP primitive this far into the first creep
    float creepSpeedScale = 1.0f;
    float echoGain = 1.0f;           // R4: the reading follows only this fraction of the true motion
    uint8_t param = 0;
};
struct WideResult {
    core::PrimitiveStatus status = core::PrimitiveStatus::RUNNING;
    int doneMs = -1;
    float travelMm = 0.0f;           // signed integrated travel (+ forward)
    float finalReadingMm = 0.0f;
    int32_t ticksTraveled = 0;
    bool preempted = false;
    int16_t motorsAfterPreempt = -1;
    int creepWindows = 0;            // distinct creep episodes (R4: an under-reported step must not end the primitive)
};
static WideResult runWideRecentre(const WideScn &ws) {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu;
    core::PrimitiveController c;
    c.setHeadingReference(0);
    WideResult r;
    imu.headingCdeg = 9000;                            // a cardinal: the hold-heading correction is zero
    range.frontRangeMm = ws.wallMm; range.frontValid = true;
    range.leftRangeMm = 400; range.leftValid = true; range.rightRangeMm = 400; range.rightValid = true;
    range.frontSampleGen = 1; range.frontSampleTsMs = clock.millis();
    proto::CmdPrimitiveMsg cmd{};
    cmd.request_id = 77; cmd.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::RECENTRE); cmd.param = ws.param;
    TEST_ASSERT_TRUE(c.start(cmd, motor, range, imu, clock.millis()));
    float travel = 0, v = 0; int creepTicks = 0; uint32_t gen = 1; int nextGenMs = 0; bool creeping = false;
    for (int tMs = 10; tMs <= 12000; tMs += 10) {
        clock.advance(10);
        const int pw = (motor.pwmL + motor.pwmR) / 2;
        float target = 0.0f;
        if (std::abs(pw) > 64) target = (pw > 0 ? 1.0f : -1.0f) * 3.2f * (std::abs(pw) - 64) * ws.creepSpeedScale;
        if (target != 0.0f) ++creepTicks;
        if (target != 0.0f && !creeping) { creeping = true; ++r.creepWindows; }
        if (target == 0.0f) creeping = false;
        const float tau = (std::fabs(target) >= std::fabs(v)) ? 50.0f : 80.0f;
        v += (target - v) * (10.0f / tau);
        travel += v * 0.010f;
        float reading = ws.frozenReading ? static_cast<float>(ws.wallMm)
                                         : static_cast<float>(ws.wallMm) - travel * ws.echoGain;
        if (ws.flicker) reading += ((tMs / 120) % 2 == 0) ? 60.0f : -60.0f;
        range.frontValid = reading > 20.0f;
        range.frontRangeMm = static_cast<int16_t>(reading > 20.0f ? reading : 0);
        if (tMs >= nextGenMs) { ++gen; range.frontSampleGen = gen; range.frontSampleTsMs = clock.millis(); nextGenMs += 120; }
        if (ws.preemptAtCreepMs >= 0 && creepTicks * 10 == ws.preemptAtCreepMs) {
            proto::CmdPrimitiveMsg stop{};
            stop.request_id = 99; stop.primitive_type = static_cast<uint8_t>(proto::PrimitiveType::STOP); stop.param = 0;
            c.start(stop, motor, range, imu, clock.millis());
            r.preempted = true;
        }
        const core::PrimitiveStatus st = c.update(motor, range, imu, clock.millis());
        if (r.preempted && r.motorsAfterPreempt < 0) r.motorsAfterPreempt = motor.pwmL;
        if (st != core::PrimitiveStatus::RUNNING) { r.status = st; r.doneMs = tMs; break; }
    }
    r.travelMm = travel;
    r.finalReadingMm = static_cast<float>(ws.wallMm) - travel;
    r.ticksTraveled = c.getTicksTraveled();
    return r;
}

// A2: front 239 mm = fold offset +171 mm (robot ahead of the cell centre): reverse toward the canonical 410 in verified steps.
void test_wide_recentre_folds_239mm_and_reverses_toward_the_canonical_position() {
    for (int16_t wall : {239, 287}) {          // fold offsets +171 and +123 (batch-7 A2 truth: +171, +124)
        WideScn ws; ws.wallMm = wall;
        const WideResult t = runWideRecentre(ws);
        char msg[200];
        snprintf(msg, sizeof(msg), "wide recentre %d mm: status=%d travel %.1f final reading %.1f ticks %d done %d",
                 (int)wall, (int)t.status, t.travelMm, t.finalReadingMm, (int)t.ticksTraveled, t.doneMs);
        printf("  %s\n", msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
        TEST_ASSERT_TRUE_MESSAGE(t.travelMm < -60.0f, msg);                                        // a reverse happened
        TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) <= config::RECENTER_WIDE_REVERSE_MAX_MM + 12.0f, msg);   // hard cap + coast
        TEST_ASSERT_TRUE_MESSAGE(t.finalReadingMm > wall + 60.0f && t.finalReadingMm <= 410.0f + 25.0f, msg);   // moved toward 410
        TEST_ASSERT_TRUE_MESSAGE(t.doneMs > 0 && t.doneMs < 10000, msg);
    }
}

// No stable ruler (flickering graze), a reading beyond the re-centre window, or an offset within tolerance: zero motion.
void test_wide_recentre_does_not_move_without_a_stable_valid_ruler() {
    {   WideScn ws; ws.wallMm = 239; ws.flicker = true;
        const WideResult t = runWideRecentre(ws);
        char msg[160]; snprintf(msg, sizeof(msg), "flicker: status=%d travel %.1f", (int)t.status, t.travelMm);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
        TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) < 0.5f, msg);
    }
    {   WideScn ws; ws.wallMm = 700;       // beyond RECENTER_MAX_FRONT_MM
        const WideResult t = runWideRecentre(ws);
        char msg[160]; snprintf(msg, sizeof(msg), "700 mm: status=%d travel %.1f", (int)t.status, t.travelMm);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
        TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) < 0.5f, msg);
    }
    {   WideScn ws; ws.wallMm = 410;       // already canonical
        const WideResult t = runWideRecentre(ws);
        char msg[160]; snprintf(msg, sizeof(msg), "410 mm: status=%d travel %.1f", (int)t.status, t.travelMm);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
        TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) < 0.5f, msg);
    }
}

// A lying sensor (the reading does not follow the robot): the first verified step fails, the re-centre ends there. Total
// reverse stays within ONE step (80 mm + coast), never the full 190 mm budget.
void test_wide_recentre_stops_after_one_step_when_the_reading_does_not_follow() {
    WideScn ws; ws.wallMm = 239; ws.frozenReading = true;
    const WideResult t = runWideRecentre(ws);
    char msg[160]; snprintf(msg, sizeof(msg), "frozen reading: status=%d travel %.1f", (int)t.status, t.travelMm);
    printf("  wide recentre lying sensor: %s\n", msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
    TEST_ASSERT_TRUE_MESSAGE(t.travelMm < -10.0f && std::fabs(t.travelMm) <= config::RECENTER_WIDE_STEP_MM + 12.0f, msg);
}

// R4 (2026-11-20 replay RCA, A2): the ruler under-reports the creep (echoGain 0.3: the robot moved
// 63.5 mm of an 80 mm command but the echo grew only ~19-23 mm). The old >= 40%-of-command verify
// gate ended the re-centre after ONE step, leaving a +154 mm offset at +131 after two attempts.
// Now an undershoot in the RIGHT direction (>= RECENTER_WIDE_VERIFY_MIN_MM) is proof the lattice
// hypothesis holds: the next step re-measures and commands the remaining offset.
void test_wide_recentre_continues_steps_when_the_echo_underreports_the_move() {
    WideScn ws; ws.wallMm = 239; ws.echoGain = 0.3f;
    const WideResult t = runWideRecentre(ws);
    char msg[200];
    snprintf(msg, sizeof(msg), "under-reporting echo: status=%d travel %.1f windows %d final %.1f",
             (int)t.status, t.travelMm, t.creepWindows, t.finalReadingMm);
    printf("  wide recentre under-report: %s\n", msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
    TEST_ASSERT_TRUE_MESSAGE(t.creepWindows >= 2, msg);                       // did NOT stop after the first undershooting step
    TEST_ASSERT_TRUE_MESSAGE(t.travelMm < -80.0f, msg);                       // the steps added up well past one creep
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(t.travelMm) <= config::RECENTER_WIDE_REVERSE_MAX_MM + 12.0f, msg);
}

// STOP preempts the wide re-centre mid-creep: motors cut at once (same path as every primitive).
void test_wide_recentre_is_preempted_by_stop() {
    WideScn ws; ws.wallMm = 239; ws.preemptAtCreepMs = 30;
    const WideResult t = runWideRecentre(ws);
    char msg[160]; snprintf(msg, sizeof(msg), "preempt: preempted=%d motorsAfter=%d", (int)t.preempted, (int)t.motorsAfterPreempt);
    TEST_ASSERT_TRUE_MESSAGE(t.preempted, msg);
    TEST_ASSERT_EQUAL_INT16_MESSAGE(0, t.motorsAfterPreempt, msg);
}

void test_wide_recentre_param_caps_to_one_bounded_step() {
    WideScn ws; ws.wallMm = 300; ws.param = 60;
    const WideResult t = runWideRecentre(ws);
    char msg[160]; snprintf(msg, sizeof(msg), "param=60: status=%d travel %.1f windows %d", (int)t.status, t.travelMm, t.creepWindows);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(t.status), msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, t.creepWindows, msg);
    TEST_ASSERT_TRUE_MESSAGE(t.travelMm < -20.0f && std::fabs(t.travelMm) <= 60.0f + 12.0f, msg);
}

// ---- Batch-7 RCA A3: the creep moves are verified and the speed model is worst-case. A plant 26% faster than the nominal
// creep speed (A3's measured over-run) must not push the nose into the 20 mm dead zone (errToWall >= -25 = nose gap >= 25).
void test_fwd_align_with_a_fast_creep_plant_does_not_end_in_the_dead_zone() {
    for (float scale : {1.0f, 1.26f}) {
        Scn sc; sc.wallOffsetMm = 0.0f; sc.speedScale = scale;
        const ScnResult r = runScn(sc);
        char msg[200];
        snprintf(msg, sizeof(msg), "speedScale %.2f: status=%d stop %d ms errToWall %.1f cause=%d", scale, (int)r.status, r.stopMs, r.errToWall, (int)r.cause);
        printf("  fwd align fast creep: %s\n", msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(r.status), msg);
        TEST_ASSERT_TRUE_MESSAGE(r.errToWall >= -25.0f, msg);
    }
}

// Obstacles are specified by D = how far in FRONT of the nominal destination wall they sit
// (nominal wall = 50 + cells*365 mm from the sonar face at travel 0) and by the true travel at
// which they appear; their sonar distance at appearance is then gap = wall - D - travel.
// Detectable band: D must exceed the invariants' tolerance (80 mm + travel uncertainty), see MOTION.md.
void test_fwd_cell_sudden_obstacles_fail_and_stop_before_contact() {
    struct Ob { int cells; bool wall; float appearTravel; float D; };
    static const Ob obs[] = {   // x1 with noise: FAILED classification not required (inside the noisy band), contact-free is
        {1, true, 20, 200},  {1, true, 40, 200},  {1, false, 20, 200},  {1, false, 40, 200},
        {2, true, 100, 300}, {2, true, 250, 300},  {2, false, 100, 300}, {2, false, 250, 300},
        {3, true, 150, 300}, {3, true, 450, 300},  {3, true, 600, 300},  {3, false, 150, 300}, {3, false, 600, 300},
    };
    for (const Ob &o : obs) {
        for (int noisy = 0; noisy <= 1; ++noisy) {
            const int reps = noisy ? 20 : 1;
            int failed = 0; float minClr = 1e9f;
            for (int k = 0; k < reps; ++k) {
                Scn sc; sc.cells = o.cells; sc.wall = o.wall; sc.noise = noisy != 0; sc.seed = 100u + k * 31u + o.cells;
                const float wallNominal = 50.0f + o.cells * 365.0f;
                sc.obsAppearTravel = o.appearTravel; sc.obsGapMm = wallNominal - o.D - o.appearTravel;
                const ScnResult r = runScn(sc);
                char msg[200];
                snprintf(msg, sizeof(msg), "x%d wall=%d travel=%.0f D=%.0f gap=%.0f noise=%d seed=%d: status=%d cause=%d at %d ms (obsAppeared=%d)",
                         o.cells, o.wall, o.appearTravel, o.D, sc.obsGapMm, noisy, k, (int)r.status, (int)r.cause, r.stopMs, r.obsAppeared);
                TEST_ASSERT_TRUE_MESSAGE(r.obsAppeared, msg);
                if (!(noisy && o.cells == 1)) TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(r.status), msg);
                if (r.status == core::PrimitiveStatus::FAILED) ++failed;
                const float clr = r.obsPos - r.finalTravel;
                if (clr < 0) printf("    CONTACT x%d wall=%d appear@%.0f noise=%d seed=%d cause=%d stop %d ms travelAtStop %.0f final %.0f obsPos %.0f\n", o.cells, o.wall, o.appearTravel, noisy, k, (int)r.cause, r.stopMs, r.travelAtStop, r.finalTravel, r.obsPos);
                if (clr < minClr) minClr = clr;
            }
            printf("  obstacle x%d wall=%d appear@%.0f D=%.0f noise=%d: FAILED %d/%d, min clearance after coast %.1f mm\n",
                   o.cells, o.wall, o.appearTravel, o.D, noisy, failed, reps, minClr);
            char msg[200];
            snprintf(msg, sizeof(msg), "x%d wall=%d travel=%.0f D=%.0f noise=%d: contact (clearance %.1f mm)", o.cells, o.wall, o.appearTravel, o.D, noisy, minClr);
            TEST_ASSERT_TRUE_MESSAGE(minClr > 0.0f, msg);
        }
    }
}

// LATE obstacle at x1 (appears after 150-250 mm of travel, so it sits inside the end-wall
// tolerance band): the hard floor must stop the robot before contact. The class (FAILED, or DONE
// because the reading is consistent with the end wall) is documented, not asserted.
void test_fwd_cell_late_obstacle_x1_hard_floor_stops_before_contact() {
    // D = distance in front of the nominal end wall (415 mm). A floor stop is DONE only if the implied wall
    // position matches the expected end wall within the tolerance (~150 mm in the gated phase), so D >= 200 must be FAILED.
    struct Ob { float appearTravel; float gap; };
    static const Ob obs[] = {{30, 185}, {60, 155}, {60, 205}, {100, 165}, {150, 150}, {150, 200}, {250, 110}, {250, 130}, {250, 160}};
    for (const Ob &o : obs) {
        for (int wall = 0; wall <= 1; ++wall) {
            Scn sc; sc.cells = 1; sc.wall = wall != 0; sc.obsAppearTravel = o.appearTravel; sc.obsGapMm = o.gap;
            const ScnResult r = runScn(sc);
            const float clr = r.obsPos - r.finalTravel;
            const float D = 415.0f - (o.appearTravel + o.gap);
            printf("  late x1 wall=%d appear@%.0f gap %.0f (D=%.0f): %s cause=%d at %d ms, clearance %.1f mm\n", wall, o.appearTravel, o.gap,
                   D, r.status == core::PrimitiveStatus::FAILED ? "FAILED" : "DONE", (int)r.cause, r.stopMs, clr);
            char msg[160];
            snprintf(msg, sizeof(msg), "late x1 wall=%d appear@%.0f gap %.0f D=%.0f: status=%d cause=%d clearance %.1f mm", wall, o.appearTravel, o.gap, D, (int)r.status, (int)r.cause, clr);
            TEST_ASSERT_TRUE_MESSAGE(clr > 0.0f, msg);
            TEST_ASSERT_TRUE(r.status != core::PrimitiveStatus::RUNNING);
            if (D >= 200.0f) TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(r.status), msg);
        }
    }
}

// Obstacle closer than anything the brakes can handle must still be FAILED (never DONE) when it is
// not the end wall, even though contact cannot be avoided: appears far from the nominal wall.
void test_fwd_cell_obstacle_inside_braking_distance_is_failed_never_done() {
    const float gaps[] = {40.0f, 70.0f, 100.0f};
    for (int cells = 2; cells <= 3; ++cells) {
        for (float gap : gaps) {
            Scn sc; sc.cells = cells; sc.obsAppearTravel = 100.0f + 365.0f * (cells - 2); sc.obsGapMm = gap;
            const ScnResult r = runScn(sc);
            char msg[160];
            snprintf(msg, sizeof(msg), "x%d gap %.0f: status=%d cause=%d", cells, gap, (int)r.status, (int)r.cause);
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(r.status), msg);
            printf("  inside braking distance x%d gap %.0f: FAILED cause=%d, clearance %.1f mm (contact=%d)\n", cells, gap, (int)r.cause, r.obsPos - r.finalTravel, r.contact);
        }
    }
}

// DOCUMENTED LIMIT: an obstacle in the creep zone (the last ~120 mm before the wall stop) is by geometry
// closer than ~120 mm to the end wall, i.e. inside the +-tolerance (~150 mm in the gated phase, see
// MOTION.md). It cannot be told from the wall: the robot stops before contact and reports DONE.
void test_fwd_cell_obstacle_in_creep_zone_is_inside_the_documented_tolerance_limit() {
    for (float gap : {120.0f, 100.0f}) {   // closer than ~100 mm is inside the braking distance
        Scn sc; sc.cells = 3; sc.obsAppearTravel = 900.0f; sc.obsGapMm = gap;
        const ScnResult r = runScn(sc);
        const float clr = r.obsPos - r.finalTravel;
        printf("  x3 creep-zone obstacle gap %.0f (D=%.0f): %s cause=%d at %d ms, clearance %.1f mm\n", gap, 1145.0f - (900.0f + gap),
               r.status == core::PrimitiveStatus::FAILED ? "FAILED" : "DONE", (int)r.cause, r.stopMs, clr);
        TEST_ASSERT_TRUE(r.status != core::PrimitiveStatus::RUNNING);
        TEST_ASSERT_TRUE(clr > 0.0f);
    }
}

// FRONT BLINDNESS: the wall was in view, then the front goes silent. The robot must stop within the
// travel budget (150 ms at cruise = 56 mm) instead of driving on the time model, wait, and end FAILED
// after FWD_BLIND_FAIL_MS if the sensor never returns.
void test_fwd_cell_front_blindness_stops_the_robot_and_fails_if_it_persists() {
    for (int cells = 1; cells <= 3; ++cells) {
        Scn sc; sc.cells = cells; sc.blindFromMs = 400; sc.blindLenMs = 100000;
        const ScnResult r = runScn(sc);
        char msg[160];
        snprintf(msg, sizeof(msg), "x%d permanent blindness: status=%d cause=%d at %d ms", cells, (int)r.status, (int)r.cause, r.stopMs);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(r.status), msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(7, r.cause, msg);
        // true travel when the last valid sample was taken (t~400 ms) plus what the 150 ms budget allows + coast
        // plant: ~85 mm travelled at 400 ms; near (<400 mm) budget 56 mm, far 112 mm; + coast/margin 40 mm
        const float bound = 85.0f + (cells == 1 ? 56.0f : 112.0f) + 40.0f;
        printf("  permanent blindness x%d: FAILED(cause 7) at %d ms, travel %.0f mm (wall %.0f)\n", cells, r.stopMs, r.finalTravel, r.wallPos);
        TEST_ASSERT_TRUE_MESSAGE(r.finalTravel < bound, msg);   // stopped, did not drive on
    }
}

// Near obstacle that appears together with a blind period: stopped before contact, never DONE.
void test_fwd_cell_near_obstacle_plus_blind_period_is_failed_before_contact() {
    struct Ob { int cells; float appearTravel; float gap; int blindMs; };
    static const Ob obs[] = {{1, 60, 205, 300}, {2, 150, 380, 300}, {3, 450, 330, 400}, {3, 100, 500, 600}};
    for (const Ob &o : obs) {
        Scn sc; sc.cells = o.cells; sc.obsAppearTravel = o.appearTravel; sc.obsGapMm = o.gap; sc.blindMs = o.blindMs;
        const ScnResult r = runScn(sc);
        const float clr = r.obsPos - r.finalTravel;
        char msg[160];
        snprintf(msg, sizeof(msg), "x%d appear@%.0f gap %.0f blind %d: status=%d cause=%d at %d ms clearance %.1f", o.cells, o.appearTravel, o.gap, o.blindMs, (int)r.status, (int)r.cause, r.stopMs, clr);
        printf("  obstacle+blind %s\n", msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(r.status), msg);
        TEST_ASSERT_TRUE_MESSAGE(clr > 0.0f, msg);
    }
}

// 100% front dropout for 400 ms starting at the obstacle's appearance: never DONE, no contact.
void test_fwd_cell_front_blind_400ms_at_obstacle_appearance_is_failed() {
    for (int cells = 2; cells <= 3; ++cells) {
        Scn sc; sc.cells = cells; sc.obsAppearTravel = 100.0f; sc.obsGapMm = (cells == 2) ? 350.0f : 500.0f; sc.blindMs = 400;
        const ScnResult r = runScn(sc);
        char msg[160];
        snprintf(msg, sizeof(msg), "x%d blind 400 ms: status=%d cause=%d at %d ms", cells, (int)r.status, (int)r.cause, r.stopMs);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(r.status), msg);
        printf("  blind 400 ms x%d: FAILED cause=%d at %d ms, clearance %.1f mm (contact=%d)\n", cells, (int)r.cause, r.stopMs, r.obsPos - r.finalTravel, r.contact);
        TEST_ASSERT_TRUE_MESSAGE(r.obsPos - r.finalTravel > 0.0f, msg);
    }
}

// Start-reference outlier: one high outlier in the first samples must not fail a legit wall,
// and a lone low/high start sample is not trusted as the wall.
void test_fwd_cell_start_outlier_does_not_fail_legit_wall() {
    for (int cells = 1; cells <= 3; ++cells) {
        Scn sc; sc.cells = cells; sc.startOutlierMm = 480.0f; sc.seed = 11 + cells;
        const ScnResult r = runScn(sc);
        char msg[120];
        snprintf(msg, sizeof(msg), "x%d high start outlier: status=%d cause=%d", cells, (int)r.status, (int)r.cause);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::COMPLETED), static_cast<uint8_t>(r.status), msg);
    }
}

// The state machine asks the sonar for front priority only while a forward move runs.
class PriorityTrackingRange : public MockRange {
public:
    bool priority = false;
    int calls = 0;
    void setFrontPriority(bool p) override { priority = p; ++calls; }
};
void test_state_machine_requests_front_sonar_priority_only_while_driving_forward() {
    MockClock clock; MockMotor motor; PriorityTrackingRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 1000; range.frontValid = true; range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    clock.advance(10); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_FALSE(range.priority);
    proto::CmdPrimitiveMsg cmd = fwdCmd(1); cmd.request_id = 7;
    proto::Frame inFrame; inFrame.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE); inFrame.seq = 3;
    inFrame.payload_len = cmd.pack(inFrame.payload, sizeof(inFrame.payload));
    proto::Frame outFrame; bool hasOut = false;
    TEST_ASSERT_TRUE(sm.handleFrame(inFrame, clock.millis(), outFrame, hasOut));
    clock.advance(10); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_TRUE(range.priority);
    for (int i = 0; i < 900 && sm.getState() == core::State::RUNNING_PRIMITIVE; ++i) {
        clock.advance(10); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    }
    clock.advance(10); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_FALSE(range.priority);   // observation at rest uses the plain F L R cycle
}

// ----------------------------------------------------------------------------
// Sim HAL: firmware-timed sonar interface (sim/SIM_HAL_FIRMWARE_SCHEDULE.md)
// ----------------------------------------------------------------------------
void test_sim_range_generation_advances_only_when_the_wire_generation_changes() {
    sim::SimRange r;
    const uint32_t g0 = r.getFrontSampleGeneration();
    r.setFrontSonarWithGen(300, true, 7, 1000);       // first datagram counts as new
    const uint32_t g1 = r.getFrontSampleGeneration();
    TEST_ASSERT_EQUAL_UINT32(g0 + 1, g1);
    TEST_ASSERT_EQUAL_UINT32(1000, r.getFrontSampleTimestampMs());
    r.setFrontSonarWithGen(300, true, 7, 1020);       // same generation: frozen sample, 50 Hz repeat
    r.setFrontSonarWithGen(300, true, 7, 1040);
    TEST_ASSERT_EQUAL_UINT32(g1, r.getFrontSampleGeneration());
    TEST_ASSERT_EQUAL_UINT32(1000, r.getFrontSampleTimestampMs());   // timestamp of the measurement, not of the datagram
    r.setFrontSonarWithGen(280, true, 8, 1100);       // a new measurement
    TEST_ASSERT_EQUAL_UINT32(g1 + 1, r.getFrontSampleGeneration());
    TEST_ASSERT_EQUAL_UINT32(1100, r.getFrontSampleTimestampMs());
    int16_t mm; bool valid;
    r.getFrontSonar(mm, valid);
    TEST_ASSERT_EQUAL_INT16(280, mm);
    TEST_ASSERT_TRUE(valid);
    // legacy datagram (no generation info): every datagram is a new sample (old behaviour)
    const uint32_t g2 = r.getFrontSampleGeneration();
    r.setFrontSonar(280, true, 1200); r.setFrontSonar(280, true, 1220);
    TEST_ASSERT_EQUAL_UINT32(g2 + 2, r.getFrontSampleGeneration());
    r.setFrontPriority(true);
    TEST_ASSERT_TRUE(r.getFrontPriority());
    r.setFrontPriority(false);
    TEST_ASSERT_FALSE(r.getFrontPriority());
}

static void putLe16(uint8_t *b, int16_t v) { b[0] = v & 0xFF; b[1] = (v >> 8) & 0xFF; }
static void putLe32(uint8_t *b, uint32_t v) { for (int i = 0; i < 4; ++i) b[i] = (v >> (8 * i)) & 0xFF; }

void test_sim_socket_parses_24_byte_sensor_datagram_and_sends_5_byte_motor_datagram() {
    const int port = 6137;
    sim::SimSocket sock(port);
    TEST_ASSERT_TRUE(sock.open());
    sim::SimRange range; sim::SimImu imu; sim::SimBattery bat; sim::SimMotor motor;
    int cli = ::socket(AF_INET, SOCK_DGRAM, 0);
    TEST_ASSERT_TRUE(cli >= 0);
    sockaddr_in me{}; me.sin_family = AF_INET; me.sin_addr.s_addr = htonl(INADDR_LOOPBACK); me.sin_port = 0;
    TEST_ASSERT_EQUAL_INT(0, ::bind(cli, (sockaddr *)&me, sizeof(me)));
    sockaddr_in dst{}; dst.sin_family = AF_INET; dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK); dst.sin_port = htons(port);
    auto sendSensor = [&](int16_t front, uint32_t gen, size_t len) {
        uint8_t d[24] = {0};
        putLe16(d + 0, front); putLe16(d + 2, 200); putLe16(d + 4, 210); putLe16(d + 6, 0); putLe16(d + 8, 0);
        putLe16(d + 10, 7400); putLe32(d + 12, 0); putLe32(d + 16, 0); putLe32(d + 20, gen);
        TEST_ASSERT_EQUAL_INT((int)len, (int)::sendto(cli, d, len, 0, (sockaddr *)&dst, sizeof(dst)));
        pollfd p{cli, 0, 0}; (void)p;
        usleep(3000);
    };
    sendSensor(350, 11, 24); sock.updateInputs(range, imu, bat, motor, 5000);
    const uint32_t gA = range.getFrontSampleGeneration();
    TEST_ASSERT_EQUAL_UINT32(5000, range.getFrontSampleTimestampMs());
    sendSensor(350, 11, 24); sock.updateInputs(range, imu, bat, motor, 5020);     // repeated datagram, same generation
    TEST_ASSERT_EQUAL_UINT32(gA, range.getFrontSampleGeneration());
    sendSensor(340, 12, 24); sock.updateInputs(range, imu, bat, motor, 5040);     // new measurement
    TEST_ASSERT_EQUAL_UINT32(gA + 1, range.getFrontSampleGeneration());
    int16_t mm; bool valid; range.getFrontSonar(mm, valid);
    TEST_ASSERT_EQUAL_INT16(340, mm);
    sendSensor(335, 0, 20); sock.updateInputs(range, imu, bat, motor, 5060);      // legacy 20-byte datagram still accepted
    TEST_ASSERT_EQUAL_UINT32(gA + 2, range.getFrontSampleGeneration());
    // motor datagram: 5 bytes, bit0 = front priority
    for (int prio = 0; prio <= 1; ++prio) {
        range.setFrontPriority(prio != 0);
        motor.setPwm(180, -120);
        sock.sendOutputs(motor.getPwmL(), motor.getPwmR(), range.getFrontPriority() ? 0x01 : 0x00);
        uint8_t rx[16] = {0};
        pollfd pf{cli, POLLIN, 0};
        TEST_ASSERT_TRUE(::poll(&pf, 1, 500) > 0);
        const ssize_t n = ::recv(cli, rx, sizeof(rx), 0);
        TEST_ASSERT_EQUAL_INT(5, (int)n);
        TEST_ASSERT_EQUAL_INT16(180, (int16_t)(rx[0] | (rx[1] << 8)));
        TEST_ASSERT_EQUAL_INT16(-120, (int16_t)(rx[2] | (rx[3] << 8)));
        TEST_ASSERT_EQUAL_UINT8(prio ? 1 : 0, rx[4] & 0x01);
    }
    ::close(cli);
    sock.close();
}

// After a blind pause the median-of-3 must not mask a new near obstacle with OLD far values: the history is
// flushed on the first fresh sample and the restart decision is made on fresh data only.
void test_fwd_cell_blind_pause_then_near_obstacle_on_first_fresh_sample_does_not_restart() {
    for (int cells = 2; cells <= 3; ++cells) {
        Scn sc; sc.cells = cells; sc.blindFromMs = 450; sc.blindLenMs = 500;      // wall in view, then blind 500 ms
        sc.obsAppearTravel = 120.0f; sc.obsGapMm = 380.0f - (cells == 3 ? 0.0f : 80.0f);   // appears during the blind period
        const ScnResult r = runScn(sc);
        char msg[200];
        snprintf(msg, sizeof(msg), "x%d: status=%d cause=%d restarts=%d stop %d ms clearance %.1f", cells, (int)r.status, (int)r.cause, r.restarts, r.stopMs, r.obsPos - r.finalTravel);
        printf("  blind pause + near obstacle %s\n", msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::PrimitiveStatus::FAILED), static_cast<uint8_t>(r.status), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, r.restarts, msg);
        TEST_ASSERT_TRUE_MESSAGE(r.obsPos - r.finalTravel > 0.0f, msg);
    }
}

// ----------------------------------------------------------------------------
// CMD_WHEELS vs primitives: a wheels command never overwrites a running primitive, and a primitive start
// cancels any active wheels lease (the E2E feedback loop: the firmware's own /cmd_vel echoed back as CMD_WHEELS).
// ----------------------------------------------------------------------------
static bool smSendWheels(core::StateMachine &sm, MockClock &clock, int16_t l, int16_t r, uint16_t ttl, proto::Frame *outErr = nullptr) {
    proto::CmdWheelsMsg w; w.left = l; w.right = r; w.ttl_ms = ttl;
    proto::Frame in; in.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_WHEELS); in.seq = 77;
    in.payload_len = w.pack(in.payload, sizeof(in.payload));
    proto::Frame out; bool hasOut = false;
    const bool ok = sm.handleFrame(in, clock.millis(), out, hasOut);
    if (outErr && hasOut) *outErr = out;
    return ok;
}
static bool smSendPrimitive(core::StateMachine &sm, MockClock &clock, uint8_t type, uint8_t param) {
    proto::CmdPrimitiveMsg c = fwdCmd(param);
    c.primitive_type = type; c.request_id = 5;
    proto::Frame in; in.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_PRIMITIVE); in.seq = 78;
    in.payload_len = c.pack(in.payload, sizeof(in.payload));
    proto::Frame out; bool hasOut = false;
    return sm.handleFrame(in, clock.millis(), out, hasOut);
}


static void collectEvents(core::StateMachine &sm, bool &sawDone, bool &sawFailed, uint8_t &failReason, bool &sawObs, bool &sawLog);

// ----------------------------------------------------------------------------
// CMD_WHEELS preempts a RESTING STOP primitive (measured 2026-11-17, S-MIX):
// a STOP owns no motion - a manual take-over in its window must drive, not
// bounce off ERR_BAD_STATE. Motion primitives keep the guard (test above).
// ----------------------------------------------------------------------------
void test_cmd_wheels_preempts_a_resting_stop_primitive() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::STOP), 0));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));
    // manual take-over BEFORE the next tick closes the STOP: must be accepted
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 160, 160, 350));
    TEST_ASSERT_EQUAL_INT16(160, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(160, motor.pwmR);
    // RUNNING_PRIMITIVE until the next tick emits the abort; the lease is live either way
    TEST_ASSERT_TRUE(sm.wheelLeaseActive());
    // the aborted STOP ends FAILED(client-abort) on the next tick, with NO CELL_OBS
    bool done = false, failed = false, obs = false, log = false; uint8_t reason = 0xFF;
    clock.advance(10); feedHeartbeat(sm, clock.millis()); range.frontSampleGen++; sm.tick(clock.millis());
    collectEvents(sm, done, failed, reason, obs, log);
    TEST_ASSERT_TRUE_MESSAGE(failed, "the preempted STOP must end PRIMITIVE_FAILED");
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::DISARMED_ABORT), reason);
    TEST_ASSERT_FALSE_MESSAGE(done, "no PRIMITIVE_DONE for an aborted STOP");
    TEST_ASSERT_FALSE_MESSAGE(obs, "no CELL_OBS for an aborted STOP");
    TEST_ASSERT_EQUAL_INT16(160, motor.pwmL);   // the manual command keeps driving
}

// ----------------------------------------------------------------------------
// The REAL measured cause of "manual dead after A->B" (S-MIX, 2026-11-17):
// the final FWD aligns the robot ~40 mm from the wall ahead; the hard
// near-field obstacle stop then refuses FORWARD manual commands (correct
// safety), sharing ERROR BAD_STATE with the state rejection. Turn-in-place
// stays available, and forward recovers once the front is clear.
// ----------------------------------------------------------------------------
void test_manual_forward_into_a_near_wall_is_refused_but_turns_drive() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    // arm while the corridor is clear (ARM is allowed at any front range since the
    // S-ESTOP deadlock fix; only MOTION is refused near a wall), then arrive at the
    // wall: the final A->B FWD ends ~40 mm from it while ARMED.
    range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    range.frontRangeMm = 40;
    clock.advance(20); range.frontSampleGen++; feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    proto::Frame err; err.msg_id = 0;
    TEST_ASSERT_FALSE(smSendWheels(sm, clock, 120, 120, 350, &err));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), err.msg_id);
    proto::ErrorMsg em; em.unpack(err.payload, err.payload_len);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::ErrorCode::BAD_STATE), em.error_code);
    TEST_ASSERT_EQUAL_UINT8(1, sm.manualBlockReason());       // 1 = obstacle within safe distance
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);                   // never driven into the wall
    // turning in place is NOT forward: it must stay available at the wall
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()), "state after refusal");
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 140, -140, 350));
    TEST_ASSERT_EQUAL_INT16(140, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(-140, motor.pwmR);
    // forward recovers the moment the front is clear (new cell, wall far away)
    range.frontRangeMm = 300; range.frontSampleGen++;
    clock.advance(20); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 120, 120, 350));
    TEST_ASSERT_EQUAL_INT16(120, motor.pwmL);
    TEST_ASSERT_EQUAL_UINT8(0, sm.manualBlockReason());
}

// ----------------------------------------------------------------------------
// The manual wedge (measured 2026-11-18, S-ESTOP debug runs): with ArrowUp held the
// robot drove nose-first into a wall; the gate stopped the motors at a valid 131 mm,
// but the reading then turned INVALID (below the 20 mm sonar minimum / origin past the
// wall face) and the old gate treated "invalid" as "not blocked", so the next held
// CMD_WHEELS re-applied full PWM blind. The HC-SR04 cannot echo an obstacle nearer
// than its minimum range (datasheet 2 cm; transducer ring-down), so close-then-invalid
// means BLOCKED. Also the stop threshold must scale with speed: at full PWM (602 mm/s
// measured) the cached sample can be a whole 180 ms sonar cycle old and the chassis
// coasts 12.6 mm after the cut.
// ----------------------------------------------------------------------------
void test_manual_hold_arrowup_full_pwm_stops_before_wall_and_holds_blocked() {
    // Sweep the wall distance so every sonar-sample PHASE is exercised: the worst case
    // is the pre-fire sample landing just above the stop threshold (the robot then
    // travels a whole 108 mm sample interval blind before the gate sees it). A single
    // deterministic wall distance can sit on a benign phase and hide the failure.
    double minClearance = 1e9;
    double maxPos = 0.0;
    int totalRefused = 0;
    for (int wallOff = 0; wallOff <= 40; wallOff += 5) {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
        core::StateMachine sm(motor, range, imu, battery, clock);
        sm.begin(clock.millis());
        range.frontRangeMm = 1000; range.frontValid = true; range.frontSampleGen = 1; range.frontSampleTsMs = clock.currentMs;
        TEST_ASSERT_TRUE(sm.arm(clock.millis()));

        // Plant model: 602 mm/s at PWM 255 (2026-11-15 characterization table). After
        // the PWM cut the chassis keeps moving at FULL speed for the actuation-halt
        // window (WORST case, conservative vs the measured ~linear deceleration): the
        // live strace 2026-11-18 measured the sim chain halting ~250 ms after the cut
        // (gate fired on a 172 mm sample, PWM 0 twelve ms later, robot settled ~75-130
        // mm further on). The sonar samples every 180 ms (worst non-priority cadence)
        // and reports invalid below 20 mm.
        const double wallMm = 1000.0 + wallOff;
        const double speedMmPer10ms = 6.02;
        const int haltSteps = 25;  // 250 ms actuation halt at full speed
        double posMm = 0.0;
        int coastSteps = 0;
        uint32_t nextSampleMs = clock.currentMs;
        int refused = 0;

        for (int step = 0; step < 1500; ++step) {  // up to 15 s of 10 ms steps
            if (static_cast<int32_t>(clock.currentMs - nextSampleMs) >= 0) {
                const double d = wallMm - posMm;
                if (d < 20.0) {
                    range.frontValid = false;  // dead zone: no echo returns
                } else {
                    range.frontValid = true;
                    range.frontRangeMm = static_cast<int16_t>(d);
                }
                range.frontSampleGen++;
                range.frontSampleTsMs = clock.currentMs;
                nextSampleMs += 180;
            }
            if (step % 10 == 0) {  // held key: the bridge resends CMD_WHEELS at 10 Hz
                proto::Frame err; err.msg_id = 0;
                if (!smSendWheels(sm, clock, 255, 255, 350, &err)) ++refused;
                feedHeartbeat(sm, clock.millis());
            }
            sm.tick(clock.millis());
            if (motor.pwmL > 0) {
                posMm += speedMmPer10ms;
                coastSteps = haltSteps;
            } else if (coastSteps > 0) {
                posMm += speedMmPer10ms;  // worst case: no deceleration during the halt window
                --coastSteps;
            }
            clock.advance(10);
            if (refused > 0 && motor.pwmL == 0 && coastSteps <= 0) break;  // settled: gate tripped, refusal seen
        }
        const double clearance = wallMm - posMm;
        if (clearance < minClearance) minClearance = clearance;
        if (posMm > maxPos) maxPos = posMm;
        totalRefused += refused;
        TEST_ASSERT_EQUAL_INT16_MESSAGE(0, motor.pwmL, "motors must stay off once the gate trips");
        TEST_ASSERT_EQUAL_UINT8(1, sm.manualBlockReason());  // stopped on a valid close reading
    }

    char msg[96];
    snprintf(msg, sizeof(msg), "worst-phase clearance %.1f mm (need >= 50)", minClearance);
    TEST_ASSERT_TRUE_MESSAGE(minClearance >= 50.0, msg);
    snprintf(msg, sizeof(msg), "robot must actually have driven (max pos %.1f mm)", maxPos);
    TEST_ASSERT_TRUE_MESSAGE(maxPos > 300.0, msg);
    TEST_ASSERT_TRUE_MESSAGE(totalRefused > 0, "the held forward command must eventually be refused");
}

void test_manual_close_then_invalid_is_held_blocked_until_valid_far() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1; range.frontSampleTsMs = clock.currentMs;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    // the measured wedge telemetry: last valid reading 131 mm -> gate stops the motors
    range.frontRangeMm = 131; range.frontSampleGen++; range.frontSampleTsMs = clock.currentMs;
    clock.advance(20); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    proto::Frame err; err.msg_id = 0;
    TEST_ASSERT_FALSE(smSendWheels(sm, clock, 255, 255, 350, &err));
    TEST_ASSERT_EQUAL_UINT8(1, sm.manualBlockReason());
    // the echo disappears (dead zone / origin past the wall face): the held key keeps
    // sending full-PWM commands for 1.2 s - the OLD gate released the block here and
    // the robot wedged; the hold must keep forward refused with the motors off
    range.frontValid = false;
    for (int i = 0; i < 12; ++i) {
        TEST_ASSERT_FALSE_MESSAGE(smSendWheels(sm, clock, 255, 255, 350, &err), "held forward must stay refused while invalid-after-close");
        TEST_ASSERT_EQUAL_INT16_MESSAGE(0, motor.pwmL, "no blind full-PWM burst while invalid-after-close");
        clock.advance(100); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    }
    TEST_ASSERT_EQUAL_UINT8(3, sm.manualBlockReason());
    // turning in place and REVERSING stay available: the only way out of the corner
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 140, -140, 350));
    TEST_ASSERT_EQUAL_INT16(140, motor.pwmL);
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, -150, -150, 350));
    TEST_ASSERT_EQUAL_INT16(-150, motor.pwmL);
    // a valid reading just below the hold bound (249 < 250) updates the held-close
    // reference: the block re-latches when the sonar goes invalid again
    range.frontValid = true; range.frontRangeMm = 249; range.frontSampleGen++; range.frontSampleTsMs = clock.currentMs;
    clock.advance(20); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    range.frontValid = false;
    TEST_ASSERT_FALSE(smSendWheels(sm, clock, 255, 255, 350, &err));
    TEST_ASSERT_EQUAL_UINT8(3, sm.manualBlockReason());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    // a valid FAR reading (>= 250, here after backing away to 400 mm) releases the hold
    range.frontValid = true; range.frontRangeMm = 400; range.frontSampleGen++; range.frontSampleTsMs = clock.currentMs;
    clock.advance(20); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 255, 255, 350));
    TEST_ASSERT_EQUAL_INT16(255, motor.pwmL);
    TEST_ASSERT_EQUAL_UINT8(0, sm.manualBlockReason());
}

// REQUIREMENT A step 1 (review 2026-11-19): the close-then-blind history does not
// survive an E-STOP -> DISARM -> Recover -> ARM cycle while the robot sits jammed nose-first
// (the last valid close read ages out during the recovery clicks). ARM with an INVALID front
// must seed the shared history "close/unknown, fresh": manual forward stays refused (the
// close-then-invalid hold), a FWD commanded at once is refused at START, turns and reverse
// remain available, and once the seed ages out the move runs and ends
// FAILED(TRAVEL_UNVERIFIED) - the brain-side evidence path - instead of a blind DONE.
void test_arm_with_blind_front_seeds_history_and_blocks_forward() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    // jammed nose-first: the front reads INVALID at ARM (nose past the wall face)
    range.frontValid = false; range.frontRangeMm = 0;
    range.frontSampleGen = 1; range.frontSampleTsMs = clock.currentMs;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    // manual forward: refused by the seeded close hold, motors stay 0
    proto::Frame err;
    TEST_ASSERT_FALSE(smSendWheels(sm, clock, 255, 255, 350, &err));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_UINT8(3, sm.manualBlockReason());
    // reverse stays available (the operator's way out of the jam)
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, -150, -150, 350));
    TEST_ASSERT_EQUAL_INT16(-150, motor.pwmL);
    // autonomy restarted at once: the FWD is refused at START while the seed is fresh
    clock.advance(500); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_FALSE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL), 1));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
    // a TURN is never blocked by the seed (no front read at turn start); abort it at once
    TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::TURN_L90), 0));
    proto::EstopMsg est; proto::Frame ein, eout; bool hasE = false;
    ein.msg_id = static_cast<uint8_t>(proto::MsgId::ESTOP); ein.seq = 90;
    ein.payload_len = est.pack(ein.payload, sizeof(ein.payload));
    sm.handleFrame(ein, clock.millis(), eout, hasE);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_ESTOP), static_cast<uint8_t>(sm.getState()));
    // the full Recover: DISARM -> ARM (front still invalid -> the seed refreshes)
    proto::DisarmMsg dis; proto::Frame din, dout; bool hasD = false;
    din.msg_id = static_cast<uint8_t>(proto::MsgId::DISARM); din.seq = 91;
    din.payload_len = dis.pack(din.payload, sizeof(din.payload));
    sm.handleFrame(din, clock.millis(), dout, hasD);
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_FALSE(smSendWheels(sm, clock, 200, 200, 350, &err));
    TEST_ASSERT_EQUAL_UINT8(3, sm.manualBlockReason());
    // a valid >= 250 mm front reading (the nose was freed / the robot was turned) releases
    range.frontValid = true; range.frontRangeMm = 600;
    range.frontSampleGen++; range.frontSampleTsMs = clock.currentMs;
    clock.advance(20); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 200, 200, 350));
    TEST_ASSERT_EQUAL_INT16(200, motor.pwmL);
    TEST_ASSERT_EQUAL_UINT8(0, sm.manualBlockReason());
}

// REQUIREMENT A step 1, age-out half: with NO close history at all (fresh boot, open field)
// or after the 3 s window, a blind FWD must START (the open-corridor / exit-crossing case)
// and end FAILED(TRAVEL_UNVERIFIED) - never a blind DONE, and never a stuck refusal.
void test_fwd_blind_start_ages_out_then_fails_travel_unverified() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontValid = false; range.frontRangeMm = 0;
    range.frontSampleGen = 1; range.frontSampleTsMs = clock.currentMs;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));          // seeds close/unknown NOW
    // outlive the seed window with heartbeats (no re-ARM: the seed must not refresh)
    for (int i = 0; i < 32; ++i) { clock.advance(100); feedHeartbeat(sm, clock.millis()); }
    TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL), 1));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));
    // drive it to completion blind: FAILED(TRAVEL_UNVERIFIED) on the wire, motors off after
    bool done = false, failed = false, obs = false, log = false; uint8_t reason = 0xFF;
    for (int i = 0; i < 1000 && !failed && !done; ++i) {
        clock.advance(10);
        if (i % 10 == 0) feedHeartbeat(sm, clock.millis());
        sm.tick(clock.millis());
        collectEvents(sm, done, failed, reason, obs, log);
    }
    TEST_ASSERT_TRUE_MESSAGE(failed, "the blind move must end PRIMITIVE_FAILED");
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::TRAVEL_UNVERIFIED), reason);
    TEST_ASSERT_FALSE_MESSAGE(done, "a whole-move-blind FWD must never be PRIMITIVE_DONE");
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
}

void test_manual_far_invalid_in_open_corridor_still_drives() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 900; range.frontValid = true; range.frontSampleGen = 1; range.frontSampleTsMs = clock.currentMs;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 200, 200, 350));
    TEST_ASSERT_EQUAL_INT16(200, motor.pwmL);
    // an open corridor with a dropped sample (25% dropout profile): last valid 900 mm
    // is FAR - the close-hold must not engage, and within the 500 ms stale grace the
    // held key keeps driving (this is the required not-near-a-wall behaviour)
    range.frontValid = false;
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 200, 200, 350));
    TEST_ASSERT_EQUAL_INT16(200, motor.pwmL);
    for (int i = 0; i < 4; ++i) {  // 400 ms of blindness: still within the grace
        clock.advance(100); feedHeartbeat(sm, clock.millis());
        TEST_ASSERT_TRUE(smSendWheels(sm, clock, 200, 200, 350));
        sm.tick(clock.millis());
        TEST_ASSERT_EQUAL_INT16_MESSAGE(200, motor.pwmL, "far-blind must not stop inside the 500 ms grace");
    }
    // persistent blindness past MANUAL_SONAR_STALE_MS still stops (unchanged rule)
    clock.advance(150); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_UINT8(2, sm.manualBlockReason());
    // ...and the first fresh far sample + command recovers immediately
    range.frontValid = true; range.frontRangeMm = 850; range.frontSampleGen++; range.frontSampleTsMs = clock.currentMs;
    clock.advance(20); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 200, 200, 350));
    TEST_ASSERT_EQUAL_INT16(200, motor.pwmL);
}

// ----------------------------------------------------------------------------
// The S-ESTOP recover deadlock (measured 2026-11-17, GUI runs s_estop_*): the
// manual safety stop parks the robot 29-46 mm from a wall; E-STOP latches; the
// guided Recover (DISARM -> ARM) then had its ARM refused forever by the
// safe-to-arm obstacle gate - and a DISARMED robot can never drive itself away.
// Recovery near a wall must ARM; the motion-time obstacle stop still refuses
// driving INTO the wall (turning/reversing stay available).
// ----------------------------------------------------------------------------
void test_estop_recovery_arms_with_a_wall_close_ahead() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    // manual drive ends with the front sonar ~40 mm from the wall (safety stop trip)
    range.frontRangeMm = 40; range.frontSampleGen++;
    clock.advance(20); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    // E-STOP latch, then the guided recovery sequence DISARM -> ARM
    sm.estop(0, clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_ESTOP), static_cast<uint8_t>(sm.getState()));
    sm.disarm(0, clock.millis());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::DISARMED), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_TRUE_MESSAGE(sm.arm(clock.millis()),
        "ARM after E-STOP recovery must succeed with a wall 40 mm ahead: a disarmed robot cannot move away");
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
    // motion safety is NOT weakened: forward into the wall is still refused...
    proto::Frame err; err.msg_id = 0;
    TEST_ASSERT_FALSE(smSendWheels(sm, clock, 120, 120, 350, &err));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), err.msg_id);
    TEST_ASSERT_EQUAL_UINT8(1, sm.manualBlockReason());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    // ...while turning away stays available to leave the corner
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 140, -140, 350));
    TEST_ASSERT_EQUAL_INT16(140, motor.pwmL);
}

void test_cmd_wheels_during_running_primitive_is_rejected_and_never_touches_the_pwm() {
    const uint8_t types[] = {static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL), static_cast<uint8_t>(proto::PrimitiveType::TURN_L90),
                             static_cast<uint8_t>(proto::PrimitiveType::TURN_R90), static_cast<uint8_t>(proto::PrimitiveType::TURN_180)};
    for (uint8_t type : types) {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
        core::StateMachine sm(motor, range, imu, battery, clock);
        sm.begin(clock.millis());
        range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
        TEST_ASSERT_TRUE(sm.arm(clock.millis()));
        TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, type, 2));
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));
        for (int i = 0; i < 6; ++i) { clock.advance(10); feedHeartbeat(sm, clock.millis()); range.frontSampleGen++; sm.tick(clock.millis()); }
        const int16_t pl = motor.pwmL, pr = motor.pwmR;
        // echo of the firmware's own output, forward and reverse and zero, with long and short leases
        const int16_t cmds[][2] = {{pl, pr}, {200, 200}, {-150, -150}, {0, 0}, {255, -255}};
        for (const auto &c : cmds) {
            proto::Frame err; err.msg_id = 0;
            TEST_ASSERT_FALSE(smSendWheels(sm, clock, c[0], c[1], 300, &err));
            TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), err.msg_id);
            proto::ErrorMsg em; em.unpack(err.payload, err.payload_len);
            TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::ErrorCode::BAD_STATE), em.error_code);
            TEST_ASSERT_EQUAL_INT16(pl, motor.pwmL);          // the PWM is exactly what the primitive set
            TEST_ASSERT_EQUAL_INT16(pr, motor.pwmR);
            TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));
            TEST_ASSERT_FALSE(sm.wheelLeaseActive());   // a rejected command leaves no lease behind
        }
        // and the rejected leases leave nothing behind: after the primitive ends the motors are not driven by a stale lease
        for (int i = 0; i < 2500 && sm.getState() == core::State::RUNNING_PRIMITIVE; ++i) { clock.advance(10); feedHeartbeat(sm, clock.millis()); range.frontSampleGen++; sm.tick(clock.millis()); }
        for (int i = 0; i < 10; ++i) { clock.advance(10); feedHeartbeat(sm, clock.millis()); range.frontSampleGen++; sm.tick(clock.millis()); }
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
    }
}

void test_primitive_start_cancels_an_active_cmd_wheels_lease() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 100, 100, 350));           // manual lease 350 ms active
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmL);
    clock.advance(20); feedHeartbeat(sm, clock.millis()); range.frontSampleGen++; sm.tick(clock.millis());
    TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL), 3));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_FALSE_MESSAGE(sm.wheelLeaseActive(), "a primitive start must cancel the wheels lease");
    // run past the old lease deadline (350 ms): the primitive must keep driving, uninterrupted by the old lease
    for (int i = 0; i < 60; ++i) {
        clock.advance(10); feedHeartbeat(sm, clock.millis()); range.frontSampleGen++; sm.tick(clock.millis());
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::RUNNING_PRIMITIVE), static_cast<uint8_t>(sm.getState()));
        TEST_ASSERT_FALSE(sm.wheelLeaseActive());
        TEST_ASSERT_TRUE_MESSAGE(motor.pwmL > 0 && motor.pwmR > 0, "lease expiry must not cut a running primitive");
    }
}

// A CMD_PRIMITIVE rejected at start (obstacle already in front) still clears the wheels lease: safe, and documented.
void test_primitive_rejected_for_obstacle_still_clears_the_wheels_lease() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 100, 100, 350));
    TEST_ASSERT_TRUE(sm.wheelLeaseActive());
    range.frontRangeMm = 120; range.frontSampleGen++;                  // obstacle right in front
    TEST_ASSERT_FALSE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL), 1));
    TEST_ASSERT_FALSE(sm.wheelLeaseActive());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
}

// ----------------------------------------------------------------------------
// STOP / E-STOP preempt a running primitive immediately; FAULT -> re-ARM -> manual drive recovers on the first fresh sample
// ----------------------------------------------------------------------------
static void collectEvents(core::StateMachine &sm, bool &sawDone, bool &sawFailed, uint8_t &failReason, bool &sawObs, bool &sawLog) {
    proto::Frame evt;
    while (sm.popEvent(evt)) {
        if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_DONE)) sawDone = true;
        if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::CELL_OBS)) sawObs = true;
        if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::LOG)) sawLog = true;
        if (evt.msg_id == static_cast<uint8_t>(proto::MsgId::PRIMITIVE_FAILED)) {
            sawFailed = true;
            proto::PrimitiveFailedMsg f; f.unpack(evt.payload, evt.payload_len); failReason = f.reason;
        }
    }
}

void test_stop_primitive_preempts_a_running_primitive_immediately() {
    const uint8_t types[] = {static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL), static_cast<uint8_t>(proto::PrimitiveType::TURN_R90)};
    for (uint8_t type : types) {
        MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
        core::StateMachine sm(motor, range, imu, battery, clock);
        sm.begin(clock.millis());
        range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
        TEST_ASSERT_TRUE(sm.arm(clock.millis()));
        TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, type, 3));
        for (int i = 0; i < 20; ++i) { clock.advance(10); feedHeartbeat(sm, clock.millis()); range.frontSampleGen++; sm.tick(clock.millis()); }
        TEST_ASSERT_TRUE(motor.pwmL != 0 || motor.pwmR != 0);
        // STOP while running: accepted, motors zero BEFORE the next control tick
        TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::STOP), 0));
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
        clock.advance(10); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
        bool done = false, failed = false, obs = false, log = false; uint8_t reason = 0;
        collectEvents(sm, done, failed, reason, obs, log);
        TEST_ASSERT_TRUE(failed);
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::PrimitiveFailReason::DISARMED_ABORT), reason);
        TEST_ASSERT_FALSE(done);
        TEST_ASSERT_FALSE(obs);
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
        // and the robot can run another primitive afterwards
        TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::TURN_L90), 0));
    }
}


void test_stop_primitive_with_any_param_never_commands_nonzero_motors() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));

    // STOP with param=1..255 must NEVER move the robot: motors always zero
    const uint8_t testParams[] = {1, 10, 40, 80, 128, 255};
    for (uint8_t param : testParams) {
        TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::STOP), param));
        clock.advance(10); feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
        TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::ARMED), static_cast<uint8_t>(sm.getState()));
    }
}

void test_estop_preempts_a_running_fwd_immediately() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_TRUE(smSendPrimitive(sm, clock, static_cast<uint8_t>(proto::PrimitiveType::FWD_CELL), 3));
    for (int i = 0; i < 20; ++i) { clock.advance(10); feedHeartbeat(sm, clock.millis()); range.frontSampleGen++; sm.tick(clock.millis()); }
    TEST_ASSERT_TRUE(motor.pwmL > 0);
    sm.estop(0, clock.millis());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmR);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_ESTOP), static_cast<uint8_t>(sm.getState()));
    clock.advance(10); sm.tick(clock.millis());
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
}

void test_fault_then_rearm_then_cmd_wheels_recovers_on_the_first_fresh_front_sample() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    range.frontRangeMm = 1500; range.frontValid = true; range.frontSampleGen = 1;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    clock.advance(20); range.frontSampleGen++; feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 100, 100, 350));            // drives before the fault
    sm.notifyLinkDown(clock.millis());                                    // FAULT_LINK, motors zero
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_LINK), static_cast<uint8_t>(sm.getState()));
    // the fault lasts longer than the freshness window and the sonar produces NO new sample meanwhile (gen frozen)
    for (int i = 0; i < 80; ++i) { clock.advance(10); sm.tick(clock.millis()); }
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));                             // re-ARM
    // first manual command straight after the re-ARM: no fresh sample yet -> refused, with a visible reason
    proto::Frame err; err.msg_id = 0;
    TEST_ASSERT_FALSE(smSendWheels(sm, clock, 100, 100, 350, &err));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), err.msg_id);
    TEST_ASSERT_EQUAL_UINT8(2, sm.manualBlockReason());                   // 2 = front sonar stale
    bool done = false, failed = false, obs = false, log = false; uint8_t reason = 0;
    collectEvents(sm, done, failed, reason, obs, log);
    TEST_ASSERT_TRUE_MESSAGE(log, "the refusal must be visible as a LOG frame");
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    // ...the inhibit clears on the FIRST fresh sample: the very next CMD_WHEELS drives (no extra waiting)
    clock.advance(20); range.frontSampleGen++; feedHeartbeat(sm, clock.millis()); sm.tick(clock.millis());
    TEST_ASSERT_TRUE(smSendWheels(sm, clock, 100, 100, 350));
    TEST_ASSERT_EQUAL_INT16(100, motor.pwmL);
    TEST_ASSERT_EQUAL_UINT8(0, sm.manualBlockReason());
}

// ---- v2.3 runtime cell geometry (owner-configured maze, core/cell_geometry.h) ----
#include "core/cell_geometry.h"

void test_geometry_defaults_match_the_reference_maze() {
    core::geom::reset();
    TEST_ASSERT_EQUAL_INT16(config::CELL_LENGTH_MM, core::geom::cellLengthMm());
    TEST_ASSERT_EQUAL_INT16(config::FRONT_STOP_MM, core::geom::frontStopMm());
    TEST_ASSERT_EQUAL_INT16(config::FWD_ALIGN_TARGET_MM, core::geom::fwdAlignTargetMm());
    TEST_ASSERT_EQUAL_INT16(config::SIDE_CENTER_TARGET_MM, core::geom::sideCenterTargetMm());
    TEST_ASSERT_EQUAL_UINT32(config::CELL_MS, core::geom::cellMs());
}

void test_geometry_follows_the_owner_cell_size_and_rejects_impossible_cells() {
    core::geom::reset();
    TEST_ASSERT_TRUE(core::geom::set(450, 465));
    TEST_ASSERT_EQUAL_INT16(465, core::geom::cellLengthMm());
    TEST_ASSERT_EQUAL_INT16(config::FRONT_STOP_MM + 50, core::geom::frontStopMm());     // 50 mm more gap ahead
    TEST_ASSERT_EQUAL_INT16(150, core::geom::sideCenterTargetMm());                       // (450 - 150) / 2
    TEST_ASSERT_UINT32_WITHIN(1, (465u * 1000u) / config::CRUISE_SPEED_MM_S, core::geom::cellMs());
    TEST_ASSERT_FALSE(core::geom::set(290, 305));     // the car cannot pivot in 290 mm
    TEST_ASSERT_FALSE(core::geom::set(350, 350));     // no wall
    TEST_ASSERT_FALSE(core::geom::set(700, 715));
    TEST_ASSERT_EQUAL_INT16(465, core::geom::cellLengthMm());   // unchanged by a refused value
    core::geom::reset();
}

static bool sendSetGeometry(core::StateMachine &sm, uint32_t nowMs, uint16_t inner, uint16_t pitch, proto::Frame &out) {
    proto::Frame in;
    in.msg_id = static_cast<uint8_t>(proto::MsgId::SET_GEOMETRY);
    in.seq = 7;
    proto::SetGeometryMsg g;
    g.inner_mm = inner;
    g.pitch_mm = pitch;
    in.payload_len = g.pack(in.payload, sizeof(in.payload));
    bool hasOut = false;
    const bool ok = sm.handleFrame(in, nowMs, out, hasOut);
    if (!hasOut) out.msg_id = 0;
    return ok;
}

void test_set_geometry_frame_applies_and_moves_the_wall_thresholds() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::geom::reset();
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    proto::Frame out;
    TEST_ASSERT_TRUE(sendSetGeometry(sm, clock.millis(), 450, 465, out));
    TEST_ASSERT_EQUAL_INT16(465, core::geom::cellLengthMm());
    TEST_ASSERT_EQUAL_INT16(core::WallClassifier::SIDE_WALL_THRESHOLD_MM + 50, sm.getWallClassifier().sideThresholdMm());
    TEST_ASSERT_FALSE(sendSetGeometry(sm, clock.millis(), 200, 215, out));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), out.msg_id);
    proto::ErrorMsg err;
    TEST_ASSERT_TRUE(err.unpack(out.payload, out.payload_len));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::ErrorCode::INVALID_PARAM), err.error_code);
    TEST_ASSERT_EQUAL_INT16(465, core::geom::cellLengthMm());
    core::geom::reset();
}

void test_hello_ack_advertises_geometry_capability() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.begin(clock.millis());
    proto::Frame in, out;
    in.msg_id = static_cast<uint8_t>(proto::MsgId::HELLO);
    in.seq = 1;
    proto::HelloMsg hello;
    in.payload_len = hello.pack(in.payload, sizeof(in.payload));
    bool hasOut = false;
    sm.handleFrame(in, clock.millis(), out, hasOut);
    TEST_ASSERT_TRUE(hasOut);
    proto::HelloAckMsg ack;
    TEST_ASSERT_TRUE(ack.unpack(out.payload, out.payload_len));
    TEST_ASSERT_EQUAL_UINT8(proto::PROTOCOL_MINOR_VERSION, ack.fw_version_minor);
    TEST_ASSERT_TRUE((ack.capabilities & static_cast<uint32_t>(proto::Capability::GEOMETRY)) != 0);
}

// ---- v2.4 horn (CMD_HORN, core/horn.h) ----
class MockBuzzer : public core::IBuzzer {
public:
    bool on = false;
    int writes = 0;
    void setOn(bool v) override { on = v; ++writes; }
};

static bool sendHorn(core::StateMachine &sm, uint32_t nowMs, uint8_t on, uint16_t ttlMs, proto::Frame &out) {
    proto::Frame in;
    in.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_HORN);
    in.seq = 9;
    proto::CmdHornMsg h;
    h.on = on;
    h.ttl_ms = ttlMs;
    in.payload_len = h.pack(in.payload, sizeof(in.payload));
    bool hasOut = false;
    const bool ok = sm.handleFrame(in, nowMs, out, hasOut);
    if (!hasOut) out.msg_id = 0;
    return ok;
}

static uint32_t helloCaps(core::StateMachine &sm, uint32_t nowMs) {
    proto::Frame in, out;
    in.msg_id = static_cast<uint8_t>(proto::MsgId::HELLO);
    proto::HelloMsg hello;
    in.payload_len = hello.pack(in.payload, sizeof(in.payload));
    bool hasOut = false;
    sm.handleFrame(in, nowMs, out, hasOut);
    proto::HelloAckMsg ack;
    ack.unpack(out.payload, out.payload_len);
    return ack.capabilities;
}

void test_horn_sounds_while_held_and_stops_on_release() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery; MockBuzzer buzzer;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.attachBuzzer(&buzzer);
    sm.begin(clock.millis());
    proto::Frame out;
    // DISARMED: the horn still works (it is not motion) and never moves the wheels.
    TEST_ASSERT_TRUE(sendHorn(sm, clock.millis(), 1, 400, out));
    TEST_ASSERT_TRUE(buzzer.on);
    TEST_ASSERT_EQUAL_INT16(0, motor.pwmL);
    // Held: each repeat (every 150 ms) extends the lease past the first deadline.
    for (int i = 0; i < 6; ++i) {
        clock.advance(150);
        sm.tick(clock.millis());
        TEST_ASSERT_TRUE(buzzer.on);
        TEST_ASSERT_TRUE(sendHorn(sm, clock.millis(), 1, 400, out));
    }
    // Released: off at once.
    TEST_ASSERT_TRUE(sendHorn(sm, clock.millis(), 0, 0, out));
    TEST_ASSERT_FALSE(buzzer.on);
    TEST_ASSERT_FALSE(sm.getHorn().isOn());
    // on=1 with ttl 0 is also off.
    TEST_ASSERT_TRUE(sendHorn(sm, clock.millis(), 1, 0, out));
    TEST_ASSERT_FALSE(buzzer.on);
}

void test_horn_lease_expires_when_release_is_lost() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery; MockBuzzer buzzer;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.attachBuzzer(&buzzer);
    sm.begin(clock.millis());
    proto::Frame out;
    TEST_ASSERT_TRUE(sendHorn(sm, clock.millis(), 1, 400, out));
    clock.advance(390); sm.tick(clock.millis());
    TEST_ASSERT_TRUE(buzzer.on);
    clock.advance(10); sm.tick(clock.millis());
    TEST_ASSERT_FALSE(buzzer.on);
    // A huge TTL is clamped to HORN_MAX_TTL_MS.
    TEST_ASSERT_TRUE(sendHorn(sm, clock.millis(), 1, 60000, out));
    clock.advance(config::HORN_MAX_TTL_MS); sm.tick(clock.millis());
    TEST_ASSERT_FALSE(buzzer.on);
}

void test_horn_stops_on_link_loss_and_in_faulted_tick() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery; MockBuzzer buzzer;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.attachBuzzer(&buzzer);
    sm.begin(clock.millis());
    proto::Frame out;
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_TRUE(sendHorn(sm, clock.millis(), 1, 1000, out));
    TEST_ASSERT_TRUE(buzzer.on);
    sm.notifyLinkDown(clock.millis());
    TEST_ASSERT_FALSE(buzzer.on);
    // A watchdog trip (early return in tick) must not keep the horn sounding past its lease either.
    sm.begin(clock.millis());
    TEST_ASSERT_TRUE(sm.arm(clock.millis()));
    TEST_ASSERT_TRUE(sendHorn(sm, clock.millis(), 1, 400, out));
    clock.advance(250); sm.tick(clock.millis());   // watchdog (200 ms) trips -> FAULT_LINK
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::State::FAULT_LINK), static_cast<uint8_t>(sm.getState()));
    clock.advance(200); sm.tick(clock.millis());
    TEST_ASSERT_FALSE(buzzer.on);
}

void test_horn_capability_and_unsupported_without_buzzer() {
    MockClock clock; MockMotor motor; MockRange range; MockImu imu; MockBattery battery; MockBuzzer buzzer;
    core::StateMachine bare(motor, range, imu, battery, clock);
    bare.begin(clock.millis());
    TEST_ASSERT_EQUAL_UINT32(0, helloCaps(bare, clock.millis()) & static_cast<uint32_t>(proto::Capability::HORN));
    proto::Frame out;
    TEST_ASSERT_FALSE(sendHorn(bare, clock.millis(), 1, 400, out));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::MsgId::ERROR), out.msg_id);
    proto::ErrorMsg err;
    TEST_ASSERT_TRUE(err.unpack(out.payload, out.payload_len));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::ErrorCode::UNSUPPORTED), err.error_code);

    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.attachBuzzer(&buzzer);
    sm.begin(clock.millis());
    TEST_ASSERT_EQUAL_UINT32(0x01FE, helloCaps(sm, clock.millis()));   // 0x00FE + HORN (0x100)
    // Malformed payload -> INVALID_PARAM, horn untouched.
    proto::Frame in;
    in.msg_id = static_cast<uint8_t>(proto::MsgId::CMD_HORN);
    in.payload_len = 2;
    bool hasOut = false;
    TEST_ASSERT_FALSE(sm.handleFrame(in, clock.millis(), out, hasOut));
    TEST_ASSERT_TRUE(hasOut);
    TEST_ASSERT_TRUE(err.unpack(out.payload, out.payload_len));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(proto::ErrorCode::INVALID_PARAM), err.error_code);
    TEST_ASSERT_FALSE(buzzer.on);
}


// Owner 2026-12-09: the car joins "Youssef's iPhone" typed with ' while the iPhone broadcasts U+2019.
static void test_ssid_match_ignores_apostrophe_style_and_case(void) {
    TEST_ASSERT_TRUE(echomaze::core::ssidMatches("Youssef's iPhone", "Youssef\xE2\x80\x99s iPhone"));
    TEST_ASSERT_TRUE(echomaze::core::ssidMatches("Youssef\xE2\x80\x99s iPhone", "Youssef's iPhone"));
    TEST_ASSERT_TRUE(echomaze::core::ssidMatches("youssef's iphone", "Youssef\xE2\x80\x98s iPhone"));
    TEST_ASSERT_TRUE(echomaze::core::ssidMatches("Omar_saleh", "Omar_saleh"));
    TEST_ASSERT_FALSE(echomaze::core::ssidMatches("Youssef's iPhone", "Youssefs iPhone"));
    TEST_ASSERT_FALSE(echomaze::core::ssidMatches("Youssef's iPhone", "Youssef's iPhone 2"));
    TEST_ASSERT_FALSE(echomaze::core::ssidMatches("Omar_saleh", "Omar_saleh_5G"));
    TEST_ASSERT_FALSE(echomaze::core::ssidMatches("", ""));
    TEST_ASSERT_FALSE(echomaze::core::ssidMatches(nullptr, "x"));
}

int main(int argc, char **argv) {
    UNITY_BEGIN();

    RUN_TEST(test_codec_reproduces_golden_vectors);
    RUN_TEST(test_geometry_defaults_match_the_reference_maze);
    RUN_TEST(test_geometry_follows_the_owner_cell_size_and_rejects_impossible_cells);
    RUN_TEST(test_set_geometry_frame_applies_and_moves_the_wall_thresholds);
    RUN_TEST(test_hello_ack_advertises_geometry_capability);
    RUN_TEST(test_horn_sounds_while_held_and_stops_on_release);
    RUN_TEST(test_horn_lease_expires_when_release_is_lost);
    RUN_TEST(test_horn_stops_on_link_loss_and_in_faulted_tick);
    RUN_TEST(test_horn_capability_and_unsupported_without_buzzer);
    RUN_TEST(test_watchdog_trips_at_350ms);
    RUN_TEST(test_heartbeat_only_feeds_watchdog_for_ten_seconds);
    RUN_TEST(test_cannot_move_while_disarmed);
    RUN_TEST(test_no_encoder_mode_cell_time_and_sonar_gate);
    RUN_TEST(test_hello_ack_advertises_no_encoders);
    RUN_TEST(test_estop_latches_until_disarm_and_arm);
    RUN_TEST(test_battery_cutoff_with_hysteresis);
    RUN_TEST(test_primitive_timeout_triggers_failed);
    RUN_TEST(test_turn_l90_converges_within_tolerance);
    RUN_TEST(test_turn_timeout_is_two_times_expected_plus_margin);
    RUN_TEST(test_fwd_cell_stops_at_front_wall);
    RUN_TEST(test_link_drop_mid_primitive_and_recovery);
    RUN_TEST(test_sonar_edge_width_and_nonblocking_three_timeout_timing);
    RUN_TEST(test_sonar_channel_has_no_fake_boot_value_and_reseeds_after_misses);
    RUN_TEST(test_sonar_front_motion_bypasses_kalman_without_extra_stop_lag);
    RUN_TEST(test_sonar_calibration_identity_and_per_channel_models);
    RUN_TEST(test_sonar_calibration_rounds_and_saturates);
    RUN_TEST(test_range_kalman_converges_and_reduces_constant_noise);
    RUN_TEST(test_range_kalman_dropout_grows_covariance_without_fabricating_echo);
    RUN_TEST(test_range_kalman_rejects_short_spike);
    RUN_TEST(test_range_kalman_reinitializes_on_confirmed_scene_step);
    RUN_TEST(test_gyro_zaru_recovers_wrong_boot_bias_while_disarmed);
    RUN_TEST(test_zaru_gate_disarmed_is_stationary);
    RUN_TEST(test_zaru_gate_armed_idle_becomes_stationary_after_settle);
    RUN_TEST(test_zaru_gate_motion_restarts_the_settle);
    RUN_TEST(test_zaru_gate_survives_millis_wrap);
    RUN_TEST(test_gyro_scale_default_is_the_datasheet_conversion);
    RUN_TEST(test_gyro_scale_correction_from_a_measured_rotation);
    RUN_TEST(test_gyro_scale_correction_guards_a_zero_measurement);
    RUN_TEST(test_gyro_dt_uses_the_measured_gap_so_late_cycles_keep_their_rotation);
    RUN_TEST(test_gyro_dt_first_read_zero_gap_and_long_stall);
    RUN_TEST(test_gyro_full_scale_has_headroom_for_a_pivot_and_clipping_is_detected);
    RUN_TEST(test_gyro_rate_word_saturates_instead_of_wrapping);
    RUN_TEST(test_gyro_zaru_rejects_a_handled_car);
    RUN_TEST(test_gyro_zaru_never_learns_while_motors_may_run);
    RUN_TEST(test_turn_pwm_floor_applies_outside_band_even_at_zero_rate_command);
    RUN_TEST(test_turn_stall_boost_steps_up_bounded_then_times_out_as_failure);
    RUN_TEST(test_turn_stall_boost_recovers_a_stiff_plant);
    RUN_TEST(test_turn_settles_with_motors_off_and_reports_final_error);
    RUN_TEST(test_turn_coasting_out_of_band_during_settle_resumes_instead_of_done);
    RUN_TEST(test_turn_all_types_converge_in_band_without_overshoot_on_stiction_plant);
    RUN_TEST(test_stalled_turn_surfaces_primitive_failed_timeout_never_done);
    RUN_TEST(test_cell_obs_follows_every_primitive_done);
    RUN_TEST(test_cell_obs_after_fwd_cell_done);
    RUN_TEST(test_no_cell_obs_after_failed_turn);
    RUN_TEST(test_cell_constants_follow_365mm_pitch_and_single_speed_number);
    RUN_TEST(test_fwd_cell_blocked_when_wall_closer_than_the_destination);
    RUN_TEST(test_fwd_cell_defers_midrange_block_check_until_closing_evidence);
    RUN_TEST(test_fwd_cell_false_range_gate_from_grazed_side_wall_is_ignored);
    RUN_TEST(test_fwd_cell_open_ahead_uses_time_and_battery_compensation);
    RUN_TEST(test_turns_target_absolute_cardinals_and_never_accumulate_error);
    RUN_TEST(test_arm_sets_heading_reference_and_rearm_after_fault_keeps_it);
    RUN_TEST(test_cell_obs_publishes_arm_relative_ccw_cardinal_index);
    RUN_TEST(test_fwd_cell_holds_the_absolute_cardinal_not_the_start_heading);
    RUN_TEST(test_both_side_walls_fold_gyro_bias_into_heading_reference);
    // R1 lateral PD wall-centering (2026-11-20 replay RCA)
    RUN_TEST(test_lateral_pd_dual_wall_convergence);
    RUN_TEST(test_lateral_pd_single_wall_tracking);
    RUN_TEST(test_lateral_pd_clamp_and_yaw_authority_cap);
    RUN_TEST(test_lateral_pd_doorway_dropout_guard);
    RUN_TEST(test_lateral_pd_acoustic_deadband_guard);
    RUN_TEST(test_lateral_pd_malformed_side_readings_stay_bounded);
    RUN_TEST(test_cell_obs_survives_noise_20mm_and_25pct_dropout);
    RUN_TEST(test_cell_obs_marks_dead_side_unknown_and_ignores_invalid_readings);
    RUN_TEST(test_direct_wall_classifier_marks_no_echo_unknown_never_open);
    RUN_TEST(test_wall_observation_majority_vote_resists_outliers);
    RUN_TEST(test_flat_grazed_reading_with_noise_never_gates_or_fails);
    RUN_TEST(test_link_loss_mid_fwd_cell_cuts_motors_with_link_lost);
    RUN_TEST(test_link_loss_mid_turn_cuts_motors_with_link_lost);
    RUN_TEST(test_tcp_drop_mid_primitive_reports_link_lost);
    RUN_TEST(test_manual_forward_inhibit_on_sustained_front_sonar_loss);
    RUN_TEST(test_fwd_cell_1_sudden_mid_move_obstacle_fails);
    RUN_TEST(test_fwd_cell_sudden_mid_cell_obstacle_fails);
    RUN_TEST(test_manual_forward_inhibit_on_frozen_valid_sensor_sample);
    RUN_TEST(test_fw001_safety_actuator_cut_locks_pwm_under_contention);
    RUN_TEST(test_fw002_event_queue_priority_eviction_of_cell_obs);
    RUN_TEST(test_fw003_imu_freshness_50ms_failure_and_no_auto_arm);
    RUN_TEST(test_state_machine_sudden_mid_motion_obstacle_fails_without_pose_advance);
    RUN_TEST(test_fwd_cell_1_replays_sim_sudden_obstacle_traces_fail_before_contact);
    RUN_TEST(test_fwd_cell_sudden_obstacle_reconstructed_from_sim_summary_rows);
    RUN_TEST(test_fwd_cell_legit_wall_noise_offset_speed_and_invalid_start_always_done);
    RUN_TEST(test_fwd_cell_offset_start_pm120_and_pm110_pass_40_seeds);
    RUN_TEST(test_fwd_cell_static_obstacle_inside_anchor_window_never_silent);
    RUN_TEST(test_fwd_cell_jammed_blind_front_zero_travel_fails_never_done);
    RUN_TEST(test_fwd_cell_blind_front_open_sides_outside_fails_travel_unverified);
    RUN_TEST(test_fwd_cell_blind_crossing_with_side_jambs_fails_travel_unverified);
    RUN_TEST(test_arm_with_blind_front_seeds_history_and_blocks_forward);
    RUN_TEST(test_fwd_blind_start_ages_out_then_fails_travel_unverified);
    RUN_TEST(test_fwd_cell_normal_wall_moves_still_done_after_blind_fix);
    RUN_TEST(test_recentre_creep_bounded_with_residual_heading_error_and_hard_caps);
    RUN_TEST(test_recentre_median_out_of_range_skips_without_motion);
    RUN_TEST(test_recentre_creep_preempted_by_stop_and_abort_cuts_motors);
    RUN_TEST(test_post_turn_backoff_on_deadzone_with_close_history);
    RUN_TEST(test_post_turn_backoff_on_deadzone_without_side_near);
    RUN_TEST(test_post_turn_gate_waits_for_fresh_samples_stale_median_then_deadzone_backs_off);
    RUN_TEST(test_post_turn_gate_freshness_wait_is_bounded);
    RUN_TEST(test_post_turn_gate_with_fresh_samples_adds_at_most_two_sonar_periods);
    RUN_TEST(test_post_turn_backoff_when_front_blind_before_and_after_the_pivot_frozen_generation);
    RUN_TEST(test_wide_recentre_folds_239mm_and_reverses_toward_the_canonical_position);
    RUN_TEST(test_wide_recentre_does_not_move_without_a_stable_valid_ruler);
    RUN_TEST(test_wide_recentre_stops_after_one_step_when_the_reading_does_not_follow);
    RUN_TEST(test_wide_recentre_continues_steps_when_the_echo_underreports_the_move);
    RUN_TEST(test_wide_recentre_is_preempted_by_stop);
    RUN_TEST(test_wide_recentre_param_caps_to_one_bounded_step);
    RUN_TEST(test_fwd_align_with_a_fast_creep_plant_does_not_end_in_the_dead_zone);
    RUN_TEST(test_fwd_cell_sudden_obstacles_fail_and_stop_before_contact);
    RUN_TEST(test_fwd_cell_obstacle_inside_braking_distance_is_failed_never_done);
    RUN_TEST(test_fwd_cell_late_obstacle_x1_hard_floor_stops_before_contact);
    RUN_TEST(test_fwd_cell_obstacle_in_creep_zone_is_inside_the_documented_tolerance_limit);
    RUN_TEST(test_fwd_cell_front_blindness_stops_the_robot_and_fails_if_it_persists);
    RUN_TEST(test_fwd_cell_near_obstacle_plus_blind_period_is_failed_before_contact);
    RUN_TEST(test_fwd_cell_front_blind_400ms_at_obstacle_appearance_is_failed);
    RUN_TEST(test_fwd_cell_start_outlier_does_not_fail_legit_wall);
    RUN_TEST(test_state_machine_requests_front_sonar_priority_only_while_driving_forward);
    RUN_TEST(test_fwd_cell_blind_pause_then_near_obstacle_on_first_fresh_sample_does_not_restart);
    RUN_TEST(test_cmd_wheels_preempts_a_resting_stop_primitive);
    RUN_TEST(test_estop_recovery_arms_with_a_wall_close_ahead);
    RUN_TEST(test_manual_forward_into_a_near_wall_is_refused_but_turns_drive);
    RUN_TEST(test_manual_hold_arrowup_full_pwm_stops_before_wall_and_holds_blocked);
    RUN_TEST(test_manual_close_then_invalid_is_held_blocked_until_valid_far);
    RUN_TEST(test_manual_far_invalid_in_open_corridor_still_drives);
    RUN_TEST(test_cmd_wheels_during_running_primitive_is_rejected_and_never_touches_the_pwm);
    RUN_TEST(test_primitive_start_cancels_an_active_cmd_wheels_lease);
    RUN_TEST(test_primitive_rejected_for_obstacle_still_clears_the_wheels_lease);
    RUN_TEST(test_stop_primitive_preempts_a_running_primitive_immediately);
    RUN_TEST(test_stop_primitive_with_any_param_never_commands_nonzero_motors);
    RUN_TEST(test_estop_preempts_a_running_fwd_immediately);
    RUN_TEST(test_fault_then_rearm_then_cmd_wheels_recovers_on_the_first_fresh_front_sample);
    RUN_TEST(test_sim_range_generation_advances_only_when_the_wire_generation_changes);
    RUN_TEST(test_sim_socket_parses_24_byte_sensor_datagram_and_sends_5_byte_motor_datagram);
    RUN_TEST(test_ssid_match_ignores_apostrophe_style_and_case);

    return UNITY_END();
}
