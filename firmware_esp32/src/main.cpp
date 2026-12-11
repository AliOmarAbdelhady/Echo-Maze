#ifndef SIM_BACKEND

#include <Arduino.h>
#include <Network.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <esp_system.h>
#include "secrets.h"
#include "pins.h"
#include "proto/codec.h"
#include "proto/messages.h"
#include "core/state_machine.h"
#include "core/zaru_gate.h"
#include "core/ssid_match.h"
#include "hal_esp32/esp32_motors.h"
#include "hal_esp32/esp32_sonar.h"
#include "hal_esp32/esp32_imu.h"
#include "hal_esp32/esp32_battery.h"
#include "hal_esp32/esp32_buzzer.h"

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
static core::ZaruGate zaruGate(config::GYRO_ZARU_ARMED_SETTLE_MS);
static esp32::Esp32Sonar   halSonar;
static esp32::Esp32Imu     halImu;
static esp32::Esp32Battery halBattery;
static esp32::Esp32Buzzer  halBuzzer;

static core::StateMachine stateMachine(halMotors, halSonar, halImu, halBattery, halClock);

static WiFiServer tcpServer(proto::DEFAULT_TCP_PORT);
static WiFiClient tcpClient;
static proto::StreamParser streamParser;

// Mutex for safe cross-core state machine access
static SemaphoreHandle_t smMutex = NULL;

// Comms task stack, in BYTES (ESP-IDF xTaskCreatePinnedToCore takes bytes, not words).
// 8192 overflowed on the real car (2026-12-03): "Stack canary watchpoint triggered (comms_core0)"
// with lwIP/Wi-Fi TX (tcpip_send_msg_wait_sem -> esp_wifi_internal_tx) running on this task's
// stack under onFrameReceived -> tcpClient.write. The 1 KB frame buffers below are kept off the
// stack for the same reason; they are used ONLY by commsTask (onFrameReceived is called from
// streamParser.feed inside commsTask), so static storage is race-free.
static constexpr uint32_t COMMS_TASK_STACK_BYTES = 16384;
static proto::Frame commsOutFrame;                          // reply built in onFrameReceived
static proto::Frame commsEvtFrame;                          // async event drained in commsTask
static proto::Frame commsTelemetryFrame;                    // 50 Hz telemetry frame
static uint8_t commsWire[proto::MAX_WIRE_FRAME_SIZE];       // COBS wire buffer for every send

// ----------------------------------------------------------------------------
// Boot diagnostics (NVS, survives power-off): why the last resets happened and how far each
// boot got. Lets a reset loop on battery power (no serial attached) be read back later over
// USB. Printed at every boot; the history keeps the most recent BOOT_DIAG_HISTORY_CHARS.
// ----------------------------------------------------------------------------
static Preferences bootDiag;
static constexpr size_t BOOT_DIAG_HISTORY_CHARS = 240;
enum BootStage : uint8_t {
    STAGE_SETUP = 1, STAGE_HAL = 2, STAGE_WIFI_BEGIN = 3, STAGE_WIFI_DONE = 4,
    STAGE_TCP = 5, STAGE_RUNNING = 6
};

static const char *resetReasonName(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_EXT:       return "EXT_PIN";
        case ESP_RST_SW:        return "SOFTWARE";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "OTHER_WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

static void bootDiagMark(BootStage stage) { bootDiag.putUChar("stage", stage); }

static void bootDiagStart() {
    bootDiag.begin("bootdiag", false);
    const uint32_t bootNo = bootDiag.getUInt("count", 0) + 1;
    const uint8_t prevStage = bootDiag.getUChar("stage", 0);
    const esp_reset_reason_t reason = esp_reset_reason();
    String hist = bootDiag.getString("hist", "");
    hist += "#" + String(bootNo) + " " + resetReasonName(reason) + " (prev boot reached stage " +
            String(prevStage) + "); ";
    if (hist.length() > BOOT_DIAG_HISTORY_CHARS) {
        hist = hist.substring(hist.length() - BOOT_DIAG_HISTORY_CHARS);
    }
    bootDiag.putUInt("count", bootNo);
    bootDiag.putString("hist", hist);
    bootDiag.putUChar("stage", STAGE_SETUP);
    Serial.printf("[Boot] #%lu reset reason: %s; previous boot reached stage %u "
                  "(1=setup 2=hal 3=wifi_begin 4=wifi_done 5=tcp 6=running)\n",
                  static_cast<unsigned long>(bootNo), resetReasonName(reason), prevStage);
    Serial.printf("[Boot] history: %s\n", hist.c_str());
    Serial.printf("[Boot] previous boot network: %s\n", bootDiag.getString("net", "-").c_str());
    Serial.printf("[Boot] previous boot last status: %s\n", bootDiag.getString("live", "-").c_str());
    bootDiag.putString("net", "-");
    bootDiag.putString("live", "-");
}

// ----------------------------------------------------------------------------
// Protocol Parser Callback
// ----------------------------------------------------------------------------
static void onFrameReceived(const proto::Frame &inFrame, void *userData) {
    (void)userData;
    proto::Frame &outFrame = commsOutFrame;
    outFrame = proto::Frame{};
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
        size_t wireLen = proto::encode_frame(outFrame, commsWire, sizeof(commsWire));
        if (wireLen > 0) {
            tcpClient.write(commsWire, wireLen);
        }
    }
}

// ----------------------------------------------------------------------------
// Network Initialization (Wi-Fi STA + AP Fallback + mDNS)
// ----------------------------------------------------------------------------
// Network mode (set in secrets.h): WIFI_AP_ONLY 1 makes the car its own hotspot at boot so the
// laptop and phone join it directly (no router). Otherwise STA is tried first, SoftAP is the fallback.
// WPA2 needs a passphrase of 8..63 characters (Arduino-ESP32 WiFiAP::softAP / ESP-IDF wifi_ap_config_t).
#ifndef WIFI_AP_ONLY
#define WIFI_AP_ONLY 0
#endif
#ifndef WIFI_AP_PASSWORD
#define WIFI_AP_PASSWORD "echomaze123"
#endif
#ifndef WIFI_STA_RETRY_FOREVER
#define WIFI_STA_RETRY_FOREVER 0
#endif

// Lower the radio TX power to cut current peaks on the battery 5 V rail (see robot_config.h).
static void applyTxPower() {
    delay(config::WIFI_TX_POWER_SETTLE_MS);
    const bool ok = WiFi.setTxPower(static_cast<wifi_power_t>(config::WIFI_TX_POWER_QDBM));
    Serial.printf("[WiFi] TX power %.2f dBm %s (reads back %d qdBm)\n", config::WIFI_TX_POWER_QDBM / 4.0,
                  ok ? "set" : "NOT set", static_cast<int>(WiFi.getTxPower()));
}

static void startSoftAp() {
    char apSsid[32];
#ifdef WIFI_AP_SSID
    snprintf(apSsid, sizeof(apSsid), "%s", WIFI_AP_SSID);
#else
    uint8_t mac[6];
    WiFi.macAddress(mac);
    snprintf(apSsid, sizeof(apSsid), "EchoMaze-%02X%02X", mac[4], mac[5]);
#endif
    WiFi.mode(WIFI_AP);
    const bool ok = WiFi.softAP(apSsid, WIFI_AP_PASSWORD);
    applyTxPower();
    Serial.printf("[WiFi] SoftAP '%s' %s, IP: %s\n", apSsid, ok ? "started" : "FAILED",
                  WiFi.softAPIP().toString().c_str());
}

static void setupNetwork() {
    bootDiagMark(STAGE_WIFI_BEGIN);
#if WIFI_AP_ONLY
    bootDiag.putString("net", "AP-only mode");
    startSoftAp();
#else
    // Configured networks, in order of preference (secrets.h). The car scans first and joins the first one that is
    // on the air, using the SCANNED name bytes: an iPhone hotspot name with a typographic apostrophe then still
    // matches a name typed with ' (core/ssid_match.h). The ESP32 radio is 2.4 GHz only (Espressif ESP32
    // datasheet), so a phone hotspot must offer 2.4 GHz (iPhone: Personal Hotspot > Maximize Compatibility).
    struct StaNet { const char *ssid; const char *pass; };
    static const StaNet kStaNets[] = {
        {WIFI_STA_SSID, WIFI_STA_PASSWORD},
#ifdef WIFI_STA_SSID_2
        {WIFI_STA_SSID_2, WIFI_STA_PASSWORD_2},
#endif
#ifdef WIFI_STA_SSID_3
        {WIFI_STA_SSID_3, WIFI_STA_PASSWORD_3},
#endif
    };
    WiFi.mode(WIFI_STA);
    applyTxPower();
    // Rejoin by itself if the hotspot drops mid-run (Arduino-ESP32 WiFiSTA auto-reconnect; set explicitly).
    WiFi.setAutoReconnect(true);
    bool connected = false;
    unsigned long startMs = millis();
    // WIFI_STA_RETRY_FOREVER 1 (secrets.h): keep scanning for the configured network instead of opening the
    // car's own SoftAP, so the car always ends up on the owner's hotspot once it is switched on.
    for (uint32_t attempt = 1;; ++attempt) {
        String joinSsid = kStaNets[0].ssid;      // nothing configured seen (hidden network, scan error): try the first
        const char *joinPass = kStaNets[0].pass;
        const int16_t seen = WiFi.scanNetworks();
        Serial.printf("[WiFi] scan: %d network(s)\n", static_cast<int>(seen));
        bool picked = false;
        for (const StaNet &net : kStaNets) {
            for (int16_t i = 0; i < seen && !picked; ++i) {
                const String name = WiFi.SSID(i);
                if (echomaze::core::ssidMatches(net.ssid, name.c_str())) {
                    joinSsid = name;
                    joinPass = net.pass;
                    picked = true;
                    Serial.printf("[WiFi] found '%s' (RSSI %d dBm, channel %d)\n", name.c_str(),
                                  static_cast<int>(WiFi.RSSI(i)), static_cast<int>(WiFi.channel(i)));
                }
            }
            if (picked) break;
        }
        WiFi.scanDelete();
        if (!picked) Serial.println("[WiFi] no configured network seen in the scan (5 GHz only? hidden?)");
        Serial.printf("[WiFi] Attempting STA connection to '%s' (attempt %u)...\n", joinSsid.c_str(),
                      static_cast<unsigned>(attempt));
        WiFi.begin(joinSsid.c_str(), joinPass);

        const unsigned long tryMs = millis();
        while (millis() - tryMs < 8000) {
            if (WiFi.status() == WL_CONNECTED) {
                connected = true;
                break;
            }
            delay(250);
            Serial.print(".");
        }
        Serial.println();
        if (connected || !WIFI_STA_RETRY_FOREVER) break;
        Serial.println("[WiFi] not joined yet; retrying (WIFI_STA_RETRY_FOREVER)");
        WiFi.disconnect();  // not disconnect(true): that switches the radio off
        delay(1000);
    }

    if (connected) {
        Serial.printf("[WiFi] STA Connected! IP: %s\n", WiFi.localIP().toString().c_str());
        bootDiag.putString("net", "STA connected after " + String(millis() - startMs) + " ms, IP " +
                                      WiFi.localIP().toString() + ", RSSI " + String(WiFi.RSSI()) + " dBm");
    } else {
        bootDiag.putString("net", "STA FAILED (status " + String(static_cast<int>(WiFi.status())) +
                                      ") -> SoftAP");
        Serial.println("[WiFi] STA connection failed. Falling back to SoftAP.");
        startSoftAp();
    }
#endif

    bootDiagMark(STAGE_WIFI_DONE);

    // Initialize mDNS
    if (MDNS.begin("echomaze")) {
        MDNS.addService("echomaze", "tcp", proto::DEFAULT_TCP_PORT);
        Serial.println("[mDNS] Responding at echomaze.local:5000");
    } else {
        Serial.println("[mDNS] Failed to start mDNS responder");
    }

    // Start TCP Server
    tcpServer.begin();
    bootDiagMark(STAGE_TCP);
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
            //    The gyro bias is re-estimated (zero angular rate update) whenever the car is
            //    stationary: DISARMED/FAULT, or ARMED and idle with the motors stopped and settled
            //    (core/zaru_gate.h). Otherwise leftover bias drifts the heading during a run.
            {
                const core::State st = stateMachine.getState();
                const bool enabled = st == core::State::ARMED || st == core::State::RUNNING_PRIMITIVE;
                const bool stationary = zaruGate.stationary(
                    enabled, st == core::State::RUNNING_PRIMITIVE, halMotors.isStill(), millis());
                halImu.update(0.01f, stationary);
            }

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
    UBaseType_t minFreeStack = COMMS_TASK_STACK_BYTES;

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
            proto::Frame &evtFrame = commsEvtFrame;
            bool hasEvt = false;
            do {
                hasEvt = false;
                evtFrame = proto::Frame{};
                if (xSemaphoreTake(smMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    hasEvt = stateMachine.popEvent(evtFrame);
                    xSemaphoreGive(smMutex);
                }
                if (hasEvt) {
                    size_t wireLen = proto::encode_frame(evtFrame, commsWire, sizeof(commsWire));
                    if (wireLen > 0) {
                        tcpClient.write(commsWire, wireLen);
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

                proto::Frame &tFrame = commsTelemetryFrame;
                tFrame = proto::Frame{};
                tFrame.msg_id = static_cast<uint8_t>(proto::MsgId::TELEMETRY);
                tFrame.seq = 0;
                tFrame.payload_len = t.pack(tFrame.payload, sizeof(tFrame.payload));

                size_t wireLen = proto::encode_frame(tFrame, commsWire, sizeof(commsWire));
                if (wireLen > 0) {
                    tcpClient.write(commsWire, wireLen);
                }
            }
        }

        // Report each new low of free comms stack once, so the margin is visible on serial.
        UBaseType_t freeStack = uxTaskGetStackHighWaterMark(NULL);
        if (freeStack < minFreeStack) {
            minFreeStack = freeStack;
            Serial.printf("[Comms] stack low-water mark: %u bytes free of %u\n",
                          static_cast<unsigned>(freeStack),
                          static_cast<unsigned>(COMMS_TASK_STACK_BYTES));
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// ----------------------------------------------------------------------------
// Arduino Entrypoints
// ----------------------------------------------------------------------------
void setup() {
    halBuzzer.begin();   // horn pin LOW first, before anything slow
    Serial.begin(115200);
    delay(200);
    Serial.println("\n[EchoMaze] Booting ESP32 Firmware v2.2...");
    bootDiagStart();

    smMutex = xSemaphoreCreateMutex();

    halMotors.begin();
    halSonar.begin();
    halImu.begin();
    halBattery.begin();
    bootDiagMark(STAGE_HAL);

    stateMachine.attachBuzzer(&halBuzzer);   // advertises CAP_HORN, accepts CMD_HORN (protocol v2.4)
    stateMachine.begin(millis());
    streamParser.setCallback(onFrameReceived, nullptr);

    setupNetwork();

    // Core 1: Control loop @ 100 Hz (Priority 5)
    xTaskCreatePinnedToCore(controlTask, "control_100hz", 4096, NULL, 5, NULL, 1);

    // Core 0: Comms and networking (Priority 4)
    xTaskCreatePinnedToCore(commsTask, "comms_core0", COMMS_TASK_STACK_BYTES, NULL, 4, NULL, 0);

    Serial.println("[EchoMaze] Dual-core FreeRTOS tasks started.");
    bootDiagMark(STAGE_RUNNING);
}

void loop() {
    // FreeRTOS tasks handle control and comms. This idle loop only records a Wi-Fi status
    // snapshot to NVS every 10 s (boot diagnostics; read back over USB at the next boot).
    static uint32_t lastSnapMs = 0;
    const uint32_t nowMs = millis();
    if (nowMs - lastSnapMs >= 10000) {
        lastSnapMs = nowMs;
        const bool sta = (WiFi.getMode() & WIFI_MODE_STA) != 0;
        String snap = "t=" + String(nowMs / 1000) + "s mode=" + (sta ? "STA" : "AP") +
                      " status=" + String(static_cast<int>(WiFi.status())) +
                      " RSSI=" + String(sta ? WiFi.RSSI() : 0) + " dBm client=" +
                      String(tcpClient.connected() ? 1 : 0);
        bootDiag.putString("live", snap);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
}

#endif // !SIM_BACKEND
