#ifndef ECHOMAZE_SIM_HAL_H
#define ECHOMAZE_SIM_HAL_H

#include <stdint.h>
#include <chrono>
#include <atomic>
#include <string>
#include "core/hal/iclock.h"
#include "core/hal/imotor.h"
#include "core/hal/irange.h"
#include "core/hal/iimu.h"
#include "core/hal/ibattery.h"
#include "pins.h"

namespace echomaze {
namespace sim {

class SimClock : public core::IClock {
public:
    SimClock();
    uint32_t millis() override;
    uint32_t micros() override;
    void setSimTimeMs(uint32_t simMs);
private:
    std::chrono::steady_clock::time_point startTime_;
    std::atomic<uint32_t> simTimeMs_{0};
    std::atomic<bool> useSimTime_{false};
};

class SimMotor : public core::IMotor {
public:
    SimMotor() : pwmL_(0), pwmR_(0), ticksL_(0), ticksR_(0), hasEncoders_(HAS_ENCODERS), emergencyStop_(false) {}

    void setPwm(int16_t left, int16_t right) override {
        if (emergencyStop_.load(std::memory_order_seq_cst)) {
            pwmL_ = 0;
            pwmR_ = 0;
            return;
        }
        pwmL_ = left;
        pwmR_ = right;
    }

    void stop() override {
        pwmL_ = 0;
        pwmR_ = 0;
    }

    void emergencyStop() override {
        emergencyStop_.store(true, std::memory_order_seq_cst);
        pwmL_ = 0;
        pwmR_ = 0;
    }

    void clearEmergencyStop() override {
        emergencyStop_.store(false, std::memory_order_seq_cst);
    }

    bool isEmergencyStopped() const override {
        return emergencyStop_.load(std::memory_order_seq_cst);
    }

    void getTicks(int32_t &left, int32_t &right) override {
        left = ticksL_;
        right = ticksR_;
    }

    void resetTicks() override {
        ticksL_ = 0;
        ticksR_ = 0;
    }

    bool hasEncoders() const override {
        return hasEncoders_;
    }

    void setTicks(int32_t l, int32_t r) {
        ticksL_ = l;
        ticksR_ = r;
    }

    void setHasEncoders(bool val) {
        hasEncoders_ = val;
    }

    int16_t getPwmL() const { return pwmL_; }
    int16_t getPwmR() const { return pwmR_; }

private:
    int16_t pwmL_;
    int16_t pwmR_;
    int32_t ticksL_;
    int32_t ticksR_;
    bool hasEncoders_;
    std::atomic<bool> emergencyStop_;
};

class SimRange : public core::IRange {
public:
    SimRange()
        : frontMm_(400), leftMm_(400), rightMm_(400),
          frontValid_(true), leftValid_(true), rightValid_(true),
          frontGen_(1), frontTsMs_(0) {}

    void getFrontSonar(int16_t &rangeMm, bool &valid) override {
        rangeMm = frontMm_;
        valid = frontValid_;
    }

    uint32_t getFrontSampleGeneration() const override {
        return frontGen_;
    }

    uint32_t getFrontSampleTimestampMs() const override {
        return frontTsMs_;
    }

    void getLeftSonar(int16_t &rangeMm, bool &valid) override {
        rangeMm = leftMm_;
        valid = leftValid_;
    }

    void getRightSonar(int16_t &rangeMm, bool &valid) override {
        rangeMm = rightMm_;
        valid = rightValid_;
    }

    // Legacy / no generation info: every datagram counts as a new sample (old 20-byte sensor datagram).
    void setFrontSonar(int16_t mm, bool valid, uint32_t tsMs = 0) {
        frontMm_ = mm;
        frontValid_ = valid;
        frontGen_++;
        frontTsMs_ = tsMs;
    }
    // Datagram with the adapter's front sample generation: the HAL generation (and timestamp) advance only
    // when the adapter produced a NEW measurement, like the real sensor, so a frozen-but-valid sonar stays
    // observable. The first datagram counts as new.
    void setFrontSonarWithGen(int16_t mm, bool valid, uint32_t wireGen, uint32_t tsMs) {
        frontMm_ = mm;
        frontValid_ = valid;
        if (!wireGenKnown_ || wireGen != lastWireGen_) {
            frontGen_++;
            frontTsMs_ = tsMs;
            lastWireGen_ = wireGen;
            wireGenKnown_ = true;
        }
    }
    void setFrontPriority(bool priority) override { frontPriority_ = priority; }
    bool getFrontPriority() const { return frontPriority_; }
    void setFrontOnly(bool frontOnly) override { frontOnly_ = frontOnly; }
    bool getFrontOnly() const { return frontOnly_; }
    void setLeftSonar(int16_t mm, bool valid) { leftMm_ = mm; leftValid_ = valid; }
    void setRightSonar(int16_t mm, bool valid) { rightMm_ = mm; rightValid_ = valid; }

private:
    int16_t frontMm_;
    int16_t leftMm_;
    int16_t rightMm_;
    bool frontValid_;
    bool leftValid_;
    bool rightValid_;
    uint32_t frontGen_;
    uint32_t frontTsMs_;
    uint32_t lastWireGen_ = 0;
    bool wireGenKnown_ = false;
    bool frontPriority_ = false;
    bool frontOnly_ = false;
};

class SimImu : public core::IImu {
public:
    SimImu() : headingCdeg_(0), gyroZ_(0), ax_(0), ay_(0), consecutiveFailures_(0) {}

    bool isHealthy() const override { return consecutiveFailures_ < 5; }
    uint32_t getConsecutiveFailures() const override { return consecutiveFailures_; }
    void setConsecutiveFailures(uint32_t count) { consecutiveFailures_ = count; }

    int16_t getHeadingCdeg() override { return headingCdeg_; }
    int16_t getGyroZ() override { return gyroZ_; }
    void getAccel(int16_t &ax, int16_t &ay) override { ax = ax_; ay = ay_; }
    void resetHeading() override { headingCdeg_ = 0; }
    void setHeadingCdeg(int16_t cdeg) override { headingCdeg_ = cdeg; }
    void setGyroZ(int16_t z) { gyroZ_ = z; }
    void setAccel(int16_t ax, int16_t ay) { ax_ = ax; ay_ = ay; }

private:
    int16_t headingCdeg_;
    int16_t gyroZ_;
    int16_t ax_;
    int16_t ay_;
    uint32_t consecutiveFailures_;
};

class SimBattery : public core::IBattery {
public:
    SimBattery() : batteryMv_(7400) {}
    uint16_t getBatteryMv() override { return batteryMv_; }
    void setBatteryMv(uint16_t mv) { batteryMv_ = mv; }

private:
    uint16_t batteryMv_;
};

/**
 * SimSocket: Local socket IPC for simulator integration (Gazebo bridge).
 * Uses non-blocking UDP socket on port 6000.
 */
class SimSocket {
public:
    SimSocket(int port = 6000);
    ~SimSocket();

    bool open();
    void close();
    void setClock(SimClock *clk) { clock_ = clk; }

    /**
     * Poll incoming sensor telemetry from Gazebo simulator.
     */
    void updateInputs(SimRange &range, SimImu &imu, SimBattery &battery, SimMotor &motor, uint32_t nowMs = 0);

    /**
     * Transmit motor PWM commands to Gazebo simulator.
     */
    // flags bit0 = front-sonar priority (the real F-L-F-R schedule); the adapter accepts 4- or 5-byte datagrams.
    void sendOutputs(int16_t pwmL, int16_t pwmR, uint8_t flags = 0);

private:
    int port_;
    int sockfd_;
    int simPeerPort_;
    bool peerKnown_;
    bool warnedLegacyDatagram_ = false;
    SimClock *clock_ = nullptr;
};

} // namespace sim
} // namespace echomaze

#endif // ECHOMAZE_SIM_HAL_H
