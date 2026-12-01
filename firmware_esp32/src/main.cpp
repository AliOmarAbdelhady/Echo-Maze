#ifndef SIM_BACKEND

#include <Arduino.h>
#include <Network.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include "secrets.h"
#include "pins.h"
#include "proto/codec.h"
#include "proto/messages.h"
#include "core/state_machine.h"
#include "hal_esp32/esp32_motors.h"
#include "hal_esp32/esp32_sonar.h"
#include "hal_esp32/esp32_imu.h"
#include "hal_esp32/esp32_battery.h"

using namespace echomaze;

// ----------------------------------------------------------------------------
// Concrete ESP32 Clock Implementation
// ----------------------------------------------------------------------------
class Esp32Clock : public core::IClock {
public:
    uint32_t millis() override { return ::millis(); }
    uint32_t micros() override { return ::micros(); }
};

// ----------------------------------------------------------------------------
// Static Hardware & Core Singletons
// ----------------------------------------------------------------------------
static Esp32Clock          halClock;
static esp32::Esp32Motors  halMotors;
static esp32::Esp32Sonar   halSonar;
static esp32::Esp32Imu     halImu;
static esp32::Esp32Battery halBattery;

static core::StateMachine stateMachine(halMotors, halSonar, halImu, halBattery, halClock);

static WiFiServer tcpServer(proto::DEFAULT_TCP_PORT);
static WiFiClient tcpClient;
static proto::StreamParser streamParser;

// Mutex for safe cross-core state machine access
static SemaphoreHandle_t smMutex = NULL;

// ----------------------------------------------------------------------------
// Protocol Parser Callback
// ----------------------------------------------------------------------------
static void onFrameReceived(const proto::Frame &inFrame, void *userData) {
    (void)userData;
    proto::Frame outFrame;
    bool hasOut = false;

    // Safety cut: if emergency stop or disarm is requested, cut actuator outputs immediately
    // without waiting for smMutex, so that even if the control task is blocked or holding the
    // mutex, actuators are zeroed within bounded time.
    if (inFrame.msg_id == static_cast<uint8_t>(proto::MsgId::ESTOP) ||
        inFrame.msg_id == static_cast<uint8_t>(proto::MsgId::DISARM)) {
        halMotors.emergencyStop();
    }

    // The control task holds this mutex while it advances bounded sonar
    // scheduler and sensor steps.
    if (xSemaphoreTake(smMutex, pdMS_TO_TICKS(40)) == pdTRUE) {
        stateMachine.handleFrame(inFrame, millis(), outFrame, hasOut);
        xSemaphoreGive(smMutex);
    }

    if (hasOut && tcpClient && tcpClient.connected()) {
        uint8_t wire[proto::MAX_WIRE_FRAME_SIZE];
        size_t wireLen = proto::encode_frame(outFrame, wire, sizeof(wire));
        if (wireLen > 0) {
            tcpClient.write(wire, wireLen);
        }
    }
}

// ----------------------------------------------------------------------------
// Network Initialization (Wi-Fi STA + AP Fallback + mDNS)
// ----------------------------------------------------------------------------
static void setupNetwork() {
    Serial.printf("[WiFi] Attempting STA connection to '%s'...\n", WIFI_STA_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASSWORD);

    unsigned long startMs = millis();
    bool connected = false;
    while (millis() - startMs < 8000) {
        if (WiFi.status() == WL_CONNECTED) {
            connected = true;
            break;
        }
        delay(250);
        Serial.print(".");
    }
    Serial.println();

    if (connected) {
        Serial.printf("[WiFi] STA Connected! IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
        // Fallback to standalone SoftAP
        uint8_t mac[6];
        WiFi.macAddress(mac);
        char apSsid[32];
        snprintf(apSsid, sizeof(apSsid), "EchoMaze-%02X%02X", mac[4], mac[5]);

        Serial.printf("[WiFi] STA connection failed. Starting SoftAP '%s' (IP: 192.168.4.1)...\n", apSsid);
        WiFi.mode(WIFI_AP);
        WiFi.softAP(apSsid, "echomaze123");
    }

    // Initialize mDNS
    if (MDNS.begin("echomaze")) {
        MDNS.addService("echomaze", "tcp", proto::DEFAULT_TCP_PORT);
        Serial.println("[mDNS] Responding at echomaze.local:5000");
    } else {
        Serial.println("[mDNS] Failed to start mDNS responder");
    }

    // Start TCP Server
    tcpServer.begin();
    Serial.printf("[TCP] Listening on port %d (Single-client with replacement)\n", proto::DEFAULT_TCP_PORT);
}

// ----------------------------------------------------------------------------
// FreeRTOS Task: Core 1 Control Loop @ 100 Hz
// ----------------------------------------------------------------------------
static void controlTask(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // 10 ms = 100 Hz

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // Sensor HAL state, motor slew targets, and StateMachine are shared
        // with commsTask; protect the complete control-side transaction.
        // Sonar sampling is bounded by ECHO_TIMEOUT_US.
        if (xSemaphoreTake(smMutex, pdMS_TO_TICKS(40)) == pdTRUE) {
            // 1. Advance sequential 3x HC-SR04 sonar scheduler (Front -> Left -> Right)
            halSonar.stepSequential();

            // 2. Read MPU6050 and integrate yaw @ 100 Hz
            halImu.update(0.01f);

            // 3. Step soft-start motor PWM slew ramp (150 ms ramp)
            halMotors.stepSlew();

            // 4. Tick state machine
            // Refresh after locking and sampling; comms may have fed the
            // watchdog after the timestamp taken at task entry.
            stateMachine.tick(millis());
            xSemaphoreGive(smMutex);
        }
    }
}

// ----------------------------------------------------------------------------
// FreeRTOS Task: Core 0 Comms Loop
// ----------------------------------------------------------------------------
static void commsTask(void *pvParameters) {
    (void)pvParameters;
    uint32_t lastTelemetryMs = 0;
    bool hadClient = false;

    for (;;) {
        // 1. Check for incoming TCP client connection (single client with replacement)
        if (tcpServer.hasClient()) {
            WiFiClient newClient = tcpServer.accept();
            if (hadClient || (tcpClient && tcpClient.connected())) {
                Serial.println("[TCP] Replacing existing client connection with new incoming client.");
                tcpClient.stop();
                if (xSemaphoreTake(smMutex, pdMS_TO_TICKS(40)) == pdTRUE) {
                    stateMachine.notifyLinkDown(millis());
                    xSemaphoreGive(smMutex);
                }
            }
            tcpClient = newClient;
            tcpClient.setNoDelay(true);
            streamParser.reset();
            hadClient = true;
            Serial.printf("[TCP] Client connected from %s\n", tcpClient.remoteIP().toString().c_str());
        }

        // Detect client disconnection
        if (hadClient && (!tcpClient || !tcpClient.connected())) {
            Serial.println("[TCP] Client disconnected.");
            hadClient = false;
            if (xSemaphoreTake(smMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                stateMachine.notifyLinkDown(millis());
                xSemaphoreGive(smMutex);
            }
        }

        // 2. Read incoming data stream from connected client
        if (tcpClient && tcpClient.connected()) {
            while (tcpClient.available()) {
                uint8_t byte = tcpClient.read();
                streamParser.feed(byte);
            }

            // Drain asynchronous event queue (PRIMITIVE_DONE, PRIMITIVE_FAILED, etc.)
            proto::Frame evtFrame;
            bool hasEvt = false;
            do {
                hasEvt = false;
                if (xSemaphoreTake(smMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    hasEvt = stateMachine.popEvent(evtFrame);
                    xSemaphoreGive(smMutex);
                }
                if (hasEvt) {
                    uint8_t wire[proto::MAX_WIRE_FRAME_SIZE];
                    size_t wireLen = proto::encode_frame(evtFrame, wire, sizeof(wire));
                    if (wireLen > 0) {
                        tcpClient.write(wire, wireLen);
                    }
                }
            } while (hasEvt);

            // 3. Emit 50 Hz high-rate Telemetry packet (every 20 ms)
            uint32_t nowMs = millis();
            if (nowMs - lastTelemetryMs >= 20) {
                lastTelemetryMs = nowMs;

                proto::TelemetryMsg t;
                if (xSemaphoreTake(smMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    t = stateMachine.buildTelemetry(nowMs);
                    xSemaphoreGive(smMutex);
                }

                proto::Frame tFrame;
                tFrame.msg_id = static_cast<uint8_t>(proto::MsgId::TELEMETRY);
                tFrame.seq = 0;
                tFrame.payload_len = t.pack(tFrame.payload, sizeof(tFrame.payload));

                uint8_t wire[proto::MAX_WIRE_FRAME_SIZE];
                size_t wireLen = proto::encode_frame(tFrame, wire, sizeof(wire));
                if (wireLen > 0) {
                    tcpClient.write(wire, wireLen);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// ----------------------------------------------------------------------------
// Arduino Entrypoints
// ----------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n[EchoMaze] Booting ESP32 Firmware v2.2...");

    smMutex = xSemaphoreCreateMutex();

    halMotors.begin();
    halSonar.begin();
    halImu.begin();
    halBattery.begin();

    stateMachine.begin(millis());
    streamParser.setCallback(onFrameReceived, nullptr);

    setupNetwork();

    // Core 1: Control loop @ 100 Hz (Priority 5)
    xTaskCreatePinnedToCore(controlTask, "control_100hz", 4096, NULL, 5, NULL, 1);

    // Core 0: Comms and networking (Priority 4)
    xTaskCreatePinnedToCore(commsTask, "comms_core0", 8192, NULL, 4, NULL, 0);

    Serial.println("[EchoMaze] Dual-core FreeRTOS tasks started.");
}

void loop() {
    // FreeRTOS tasks handle control and comms; idle loop yields to scheduler
    vTaskDelay(pdMS_TO_TICKS(1000));
}

#endif // !SIM_BACKEND
