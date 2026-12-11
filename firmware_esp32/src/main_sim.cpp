#ifdef SIM_BACKEND

#include <iostream>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <signal.h>
#include <string.h>

#include "pins.h"
#include "proto/codec.h"
#include "proto/messages.h"
#include "core/state_machine.h"
#include "sim_hal.h"

using namespace echomaze;

// The digital twin has no speaker: the horn (protocol v2.4 CMD_HORN) is logged on each on/off change so it can be
// exercised end to end through the gateway and checked in the stack log.
class SimBuzzer : public core::IBuzzer {
public:
    void setOn(bool on) override {
        if (on == on_) return;
        on_ = on;
        std::cout << "[EchoMaze Virtual ESP32] HORN " << (on ? "ON" : "OFF") << std::endl;
    }

private:
    bool on_ = false;
};

static bool sendAll(int &client_fd, uint32_t &connGen, const uint8_t *data, size_t totalLen, core::StateMachine &sm, uint32_t nowMs) {
    if (client_fd < 0 || totalLen == 0) return false;
    size_t sent = 0;
    while (sent < totalLen) {
        ssize_t n = send(client_fd, data + sent, totalLen - sent, MSG_NOSIGNAL);
        if (n > 0) {
            sent += static_cast<size_t>(n);
        } else if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                fd_set write_fds;
                FD_ZERO(&write_fds);
                FD_SET(client_fd, &write_fds);
                struct timeval tv = {0, 5000}; // 5ms timeout
                int ret = select(client_fd + 1, nullptr, &write_fds, nullptr, &tv);
                if (ret > 0 && FD_ISSET(client_fd, &write_fds)) {
                    continue;
                }
            }
            // Fatal socket error or timeout (EPIPE, ECONNRESET, etc.)
            close(client_fd);
            client_fd = -1;
            connGen++;
            sm.notifyLinkDown(nowMs);
            return false;
        } else {
            close(client_fd);
            client_fd = -1;
            connGen++;
            sm.notifyLinkDown(nowMs);
            return false;
        }
    }
    return true;
}

static volatile bool g_running = true;

static void sigint_handler(int sig) {
    (void)sig;
    g_running = false;
}

int main(int argc, char **argv) {
    signal(SIGINT, sigint_handler);
    signal(SIGTERM, sigint_handler);

    int tcp_port = (argc > 1) ? atoi(argv[1]) : proto::DEFAULT_TCP_PORT;
    int udp_port = (argc > 2) ? atoi(argv[2]) : 6000;

    std::cout << "[EchoMaze Virtual ESP32] Starting Native Sim Backend (TCP:" << tcp_port << ", UDP:" << udp_port << ")..." << std::endl;

    sim::SimClock clock;
    sim::SimMotor motor;
    sim::SimRange range;
    sim::SimImu imu;
    sim::SimBattery battery;
    sim::SimSocket simSocket(udp_port);
    simSocket.setClock(&clock);

    if (simSocket.open()) {
        std::cout << "[EchoMaze Virtual ESP32] SimSocket listening on UDP :" << udp_port << " for Gazebo/simulator" << std::endl;
    } else {
        std::cerr << "[EchoMaze Virtual ESP32] Warning: Could not open UDP :" << udp_port << " (running standalone)" << std::endl;
    }

    SimBuzzer buzzer;
    core::StateMachine sm(motor, range, imu, battery, clock);
    sm.attachBuzzer(&buzzer);
    sm.begin(clock.millis());

    // TCP Server on port 5000 (Single client, replacement semantics)
    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        std::cerr << "[EchoMaze Virtual ESP32] Failed to create TCP socket" << std::endl;
        return 1;
    }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    int flags = fcntl(server_fd, F_GETFL, 0);
    fcntl(server_fd, F_SETFL, flags | O_NONBLOCK);

    struct sockaddr_in address;
    memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(tcp_port);

    if (bind(server_fd, (struct sockaddr *)&address, sizeof(address)) < 0) {
        std::cerr << "[EchoMaze Virtual ESP32] Failed to bind TCP :" << tcp_port << std::endl;
        return 1;
    }

    if (listen(server_fd, 1) < 0) {
        std::cerr << "[EchoMaze Virtual ESP32] Failed to listen on TCP :" << tcp_port << std::endl;
        return 1;
    }

    std::cout << "[EchoMaze Virtual ESP32] TCP Server listening on 0.0.0.0:" << tcp_port << std::endl;

    int client_fd = -1;
    uint32_t connGen = 0;
    proto::StreamParser parser;

    struct ParserContext {
        int &client_fd;
        uint32_t &connGen;
        core::StateMachine *sm;
        core::IClock *clock;
    } ctx = {client_fd, connGen, &sm, &clock};

    auto onFrame = [](const proto::Frame &inFrame, void *userdata) {
        auto *c = static_cast<ParserContext *>(userdata);
        if (!c || c->client_fd < 0) return;

        proto::Frame outFrame;
        bool hasOut = false;
        c->sm->handleFrame(inFrame, c->clock->millis(), outFrame, hasOut);

        if (hasOut) {
            uint8_t wire[proto::MAX_WIRE_FRAME_SIZE];
            size_t wireLen = proto::encode_frame(outFrame, wire, sizeof(wire));
            if (wireLen > 0) {
                sendAll(c->client_fd, c->connGen, wire, wireLen, *(c->sm), c->clock->millis());
            }
        }
    };

    parser.setCallback(onFrame, &ctx);

    uint32_t lastTelemetryMs = 0;

    while (g_running) {
        uint32_t nowMs = clock.millis();

        // Check for new client connection
        struct sockaddr_in client_addr;
        socklen_t addrlen = sizeof(client_addr);
        int new_fd = accept(server_fd, (struct sockaddr *)&client_addr, &addrlen);
        if (new_fd >= 0) {
            if (client_fd >= 0) {
                std::cout << "[EchoMaze Virtual ESP32] Replacing existing client connection" << std::endl;
                // A replacement socket is a new control session. Force the
                // old armed session to stop and require an explicit fresh ARM.
                sm.notifyLinkDown(nowMs);
                close(client_fd);
            }
            connGen++;
            int cflags = fcntl(new_fd, F_GETFL, 0);
            fcntl(new_fd, F_SETFL, cflags | O_NONBLOCK);
            client_fd = new_fd;
            parser.reset();
            std::cout << "[EchoMaze Virtual ESP32] Client connected from "
                      << inet_ntoa(client_addr.sin_addr) << ":" << ntohs(client_addr.sin_port) << std::endl;
        }

        // Read from client (drain available bytes)
        if (client_fd >= 0) {
            uint8_t buf[1024];
            ssize_t n;
            bool disconnected = false;
            while ((n = recv(client_fd, buf, sizeof(buf), 0)) > 0) {
                parser.feed(buf, n);
            }
            if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                disconnected = true;
            }
            if (disconnected) {
                std::cout << "[EchoMaze Virtual ESP32] Client disconnected" << std::endl;
                close(client_fd);
                client_fd = -1;
                connGen++;
                sm.notifyLinkDown(nowMs);
            }
        }

        // Receive simulator inputs before the control tick.
        simSocket.updateInputs(range, imu, battery, motor, clock.millis());

        // State machine tick @ 100 Hz
        // Re-read after frame handling: callbacks may have refreshed the
        // watchdog later than the loop-entry timestamp; using the stale value
        // here would underflow its unsigned elapsed-time calculation.
        sm.tick(clock.millis());

        // Publish the post-tick command. Sending before tick leaked one stale
        // non-zero PWM datagram after watchdog/STOP processing and consumed a
        // full control period of the external cutoff margin.
        simSocket.sendOutputs(motor.getPwmL(), motor.getPwmR(), static_cast<uint8_t>(
            (range.getFrontPriority() ? 0x01 : 0x00) | (range.getFrontOnly() ? 0x02 : 0x00)));

        // Drain asynchronous event queue (PRIMITIVE_DONE, PRIMITIVE_FAILED, etc.)
        proto::Frame evtFrame;
        while (client_fd >= 0 && sm.popEvent(evtFrame)) {
            uint8_t wire[proto::MAX_WIRE_FRAME_SIZE];
            size_t wireLen = proto::encode_frame(evtFrame, wire, sizeof(wire));
            if (wireLen > 0) {
                sendAll(client_fd, connGen, wire, wireLen, sm, clock.millis());
            }
        }

        // 50 Hz Telemetry broadcast to connected client
        if (client_fd >= 0 && (nowMs - lastTelemetryMs >= 20)) {
            lastTelemetryMs = nowMs;
            proto::TelemetryMsg t = sm.buildTelemetry(nowMs);
            proto::Frame tFrame;
            tFrame.msg_id = static_cast<uint8_t>(proto::MsgId::TELEMETRY);
            tFrame.seq = 0;
            tFrame.payload_len = t.pack(tFrame.payload, sizeof(tFrame.payload));

            uint8_t wire[proto::MAX_WIRE_FRAME_SIZE];
            size_t wireLen = proto::encode_frame(tFrame, wire, sizeof(wire));
            if (wireLen > 0) {
                sendAll(client_fd, connGen, wire, wireLen, sm, nowMs);
            }
        }

        usleep(10000); // 10 ms sleep -> 100 Hz loop
    }

    if (client_fd >= 0) close(client_fd);
    if (server_fd >= 0) close(server_fd);
    std::cout << "[EchoMaze Virtual ESP32] Stopped." << std::endl;
    return 0;
}

#endif // SIM_BACKEND
