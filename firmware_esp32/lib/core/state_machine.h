#ifndef ECHOMAZE_CORE_STATE_MACHINE_H
#define ECHOMAZE_CORE_STATE_MACHINE_H

#include <stdint.h>
#include "proto/proto_types.h"
#include "proto/messages.h"
#include "proto/codec.h"
#include "hal/imotor.h"
#include "hal/irange.h"
#include "hal/iimu.h"
#include "hal/iclock.h"
#include "hal/ibattery.h"
#include "watchdog.h"
#include "battery_monitor.h"
#include "primitive_controller.h"
#include "wall_classifier.h"
#include "horn.h"

namespace echomaze {
namespace core {

enum class State : uint8_t {
    DISARMED = 0,
    ARMED = 1,
    RUNNING_PRIMITIVE = 2,
    FAULT_LINK = 3,
    FAULT_BATTERY = 4,
    FAULT_ESTOP = 5
};

class StateMachine {
public:
    static constexpr int16_t SAFE_ARM_MIN_FRONT_MM = 150; // mm
    // After PRIMITIVE_DONE wait this long (chassis settled, one full sequential
    // front/left/right sonar cycle) before sampling walls for CELL_OBS.
    static constexpr uint32_t CELL_OBS_DELAY_MS = 200;

    StateMachine(IMotor &motor,
                 IRange &range,
                 IImu &imu,
                 IBattery &battery,
                 IClock &clock);

    void begin(uint32_t nowMs);

    /**
     * Periodic system tick. Must be called regularly (e.g. at 50 Hz).
     */
    void tick(uint32_t nowMs);

    /**
     * Process an incoming protocol frame and generate an optional response frame.
     */
    bool handleFrame(const proto::Frame &inFrame,
                     uint32_t nowMs,
                     proto::Frame &outFrame,
                     bool &hasOutFrame);

    /**
     * High-level state transitions.
     */
    bool arm(uint32_t nowMs);
    void disarm(uint8_t reason, uint32_t nowMs);
    void estop(uint8_t source, uint32_t nowMs);
    void notifyLinkDown(uint32_t nowMs);

    State getState() const { return state_; }
    // Diagnostic: a CMD_WHEELS lease is pending (always false while a primitive runs).
    // Diagnostic: why the last forward CMD_WHEELS was refused (1 obstacle within the stop
    // threshold, 2 stale front sonar, 3 close-then-invalid hold, 0 none).
    uint8_t manualBlockReason() const { return manualBlockReason_; }
    bool wheelLeaseActive() const { return wheelLeaseDeadlineMs_ > 0; }
    proto::DriveMode getDriveMode() const { return driveMode_; }
    uint8_t getFaultFlags() const { return faultFlags_; }

    /** Optional horn buzzer (v2.4). Without it CMD_HORN answers ERROR(UNSUPPORTED) and HORN is not advertised. */
    void attachBuzzer(IBuzzer *buzzer) { horn_.attach(buzzer); }
    const Horn &getHorn() const { return horn_; }

    PrimitiveController &getPrimitiveController() { return primitiveController_; }
    BatteryMonitor &getBatteryMonitor() { return batteryMonitor_; }
    Watchdog &getWatchdog() { return watchdog_; }
    WallClassifier &getWallClassifier() { return wallClassifier_; }

    proto::TelemetryMsg buildTelemetry(uint32_t nowMs);

    /**
     * Event queue for asynchronous notifications (e.g. PRIMITIVE_DONE, PRIMITIVE_FAILED).
     */
    static constexpr size_t EVENT_QUEUE_SIZE = 8;
    bool enqueueEvent(const proto::Frame &f);
    bool popEvent(proto::Frame &f);
    uint32_t getEventDropCount() const { return eventDropCount_; }

private:
    void transitionTo(State newState, uint32_t nowMs);
    void abortPrimitiveForLinkLoss();
    bool checkObstacleStop();
    // Manual forward stop threshold scaled by the last forward PWM magnitude:
    // clearance + speed*worst-sample-age + coast, floored at SAFE_ARM_MIN_FRONT_MM
    // (see the MANUAL_* constants in robot_config.h for the measured basis).
    int16_t manualStopThresholdMm() const;

    IMotor &motor_;
    IRange &range_;
    IImu &imu_;
    IBattery &battery_;
    IClock &clock_;

    State state_;
    proto::DriveMode driveMode_;
    uint8_t faultFlags_;

    Watchdog watchdog_;
    BatteryMonitor batteryMonitor_;
    PrimitiveController primitiveController_;
    WallClassifier wallClassifier_;
    Horn horn_;

    uint32_t sessionId_;
    uint16_t outSeq_;
    uint32_t wheelLeaseDeadlineMs_;
    uint32_t lastFrontValidMs_;
    uint32_t lastFrontSampleGen_;
    int16_t lastValidFrontMm_;      // last VALID front sample, -1 = never; < MANUAL_INVALID_HOLD_MM + invalid now = hold blocked
    int16_t manualPwmMag_;          // magnitude of the last forward CMD_WHEELS (drives the speed-scaled stop threshold)
    bool forwardInhibited_;
    uint8_t manualBlockReason_;     // 0 none, 1 obstacle within the stop threshold, 2 front sonar stale/never valid, 3 close-then-invalid hold
    uint32_t lastBlockLogMs_;
    void emitLog(proto::LogLevel level, const char *text);
    bool manualForward_;
    bool obsPending_;
    uint32_t obsDueMs_;
    uint32_t obsNextSampleMs_;
    WallObservation obsAccum_;

    proto::Frame eventQueue_[EVENT_QUEUE_SIZE];
    size_t eventHead_;
    size_t eventTail_;
    size_t eventCount_;
    uint32_t eventDropCount_;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_CORE_STATE_MACHINE_H
