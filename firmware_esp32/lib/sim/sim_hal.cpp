#include "sim_hal.h"
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <string.h>
#include <iostream>

namespace echomaze {
namespace sim {

SimClock::SimClock() : simTimeMs_(0), useSimTime_(false) {
    startTime_ = std::chrono::steady_clock::now();
}

void SimClock::setSimTimeMs(uint32_t simMs) {
    if (simMs > 0) {
        simTimeMs_.store(simMs, std::memory_order_relaxed);
        useSimTime_.store(true, std::memory_order_relaxed);
    }
}

uint32_t SimClock::millis() {
    if (useSimTime_.load(std::memory_order_relaxed)) {
        return simTimeMs_.load(std::memory_order_relaxed);
    }
    auto now = std::chrono::steady_clock::now();
    return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(now - startTime_).count());
}

uint32_t SimClock::micros() {
    if (useSimTime_.load(std::memory_order_relaxed)) {
        return simTimeMs_.load(std::memory_order_relaxed) * 1000;
    }
    auto now = std::chrono::steady_clock::now();
    return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(now - startTime_).count());
}

SimSocket::SimSocket(int port)
    : port_(port), sockfd_(-1), simPeerPort_(0), peerKnown_(false) {}

SimSocket::~SimSocket() {
    close();
}

bool SimSocket::open() {
    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd_ < 0) return false;

    // Set non-blocking
    int flags = fcntl(sockfd_, F_GETFL, 0);
    fcntl(sockfd_, F_SETFL, flags | O_NONBLOCK);

    struct sockaddr_in servaddr;
    memset(&servaddr, 0, sizeof(servaddr));
    servaddr.sin_family = AF_INET;
    servaddr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    servaddr.sin_port = htons(port_);

    if (bind(sockfd_, (const struct sockaddr *)&servaddr, sizeof(servaddr)) < 0) {
        close();
        return false;
    }

    return true;
}

void SimSocket::close() {
    if (sockfd_ >= 0) {
        ::close(sockfd_);
        sockfd_ = -1;
    }
}

// Binary packet layout from simulator:
// [front_mm (2B)] [left_mm (2B)] [right_mm (2B)] [heading_cdeg (2B)] [gyro_z (2B)] [vbat_mv (2B)] [ticks_l (4B)] [ticks_r (4B)] [front_gen (4B, optional)]
void SimSocket::updateInputs(SimRange &range, SimImu &imu, SimBattery &battery, SimMotor &motor, uint32_t nowMs) {
    if (sockfd_ < 0) return;

    uint8_t buf[64];
    struct sockaddr_in peer;
    socklen_t peerLen = sizeof(peer);

    ssize_t n = recvfrom(sockfd_, buf, sizeof(buf), 0, (struct sockaddr *)&peer, &peerLen);
    if (n >= 20) {
        peerKnown_ = true;
        simPeerPort_ = ntohs(peer.sin_port);

        int16_t front = static_cast<int16_t>(buf[0] | (buf[1] << 8));
        int16_t left  = static_cast<int16_t>(buf[2] | (buf[3] << 8));
        int16_t right = static_cast<int16_t>(buf[4] | (buf[5] << 8));
        int16_t head  = static_cast<int16_t>(buf[6] | (buf[7] << 8));
        int16_t gyroZ = static_cast<int16_t>(buf[8] | (buf[9] << 8));
        uint16_t vbat = static_cast<uint16_t>(buf[10] | (buf[11] << 8));
        int32_t tl    = static_cast<int32_t>(buf[12] | (buf[13] << 8) | (buf[14] << 16) | (buf[15] << 24));
        int32_t tr    = static_cast<int32_t>(buf[16] | (buf[17] << 8) | (buf[18] << 16) | (buf[19] << 24));

        if (n >= 24) {
            // Bytes 20..23: adapter front sample generation (increments only on a new valid measurement).
            const uint32_t wireGen = static_cast<uint32_t>(buf[20]) | (static_cast<uint32_t>(buf[21]) << 8) |
                                     (static_cast<uint32_t>(buf[22]) << 16) | (static_cast<uint32_t>(buf[23]) << 24);
            if (n >= 28 && clock_) {
                const uint32_t simMs = static_cast<uint32_t>(buf[24]) | (static_cast<uint32_t>(buf[25]) << 8) |
                                       (static_cast<uint32_t>(buf[26]) << 16) | (static_cast<uint32_t>(buf[27]) << 24);
                clock_->setSimTimeMs(simMs);
                nowMs = simMs;
            }
            range.setFrontSonarWithGen(front, front > 0 && front < 4000, wireGen, nowMs);
        } else {
            if (!warnedLegacyDatagram_) {
                std::cerr << "[SimSocket] 20-byte sensor datagram: no front sample generation from the adapter; "
                             "every datagram counts as a new front sample (frozen-valid sonar cannot be observed)"
                          << std::endl;
                warnedLegacyDatagram_ = true;
            }
            range.setFrontSonar(front, front > 0 && front < 4000, nowMs);
        }
        range.setLeftSonar(left, left > 0 && left < 4000);
        range.setRightSonar(right, right > 0 && right < 4000);

        imu.setHeadingCdeg(head);
        imu.setGyroZ(gyroZ);
        battery.setBatteryMv(vbat);
        motor.setTicks(tl, tr);
    }
}

// Binary packet layout to simulator:
// [pwm_l (2B LE)] [pwm_r (2B LE)] [flags (1B): bit0 = front-sonar priority]
void SimSocket::sendOutputs(int16_t pwmL, int16_t pwmR, uint8_t flags) {
    if (sockfd_ < 0 || !peerKnown_) return;

    uint8_t buf[5];
    buf[0] = static_cast<uint8_t>(pwmL & 0xFF);
    buf[1] = static_cast<uint8_t>((pwmL >> 8) & 0xFF);
    buf[2] = static_cast<uint8_t>(pwmR & 0xFF);
    buf[3] = static_cast<uint8_t>((pwmR >> 8) & 0xFF);
    buf[4] = flags;

    struct sockaddr_in peer;
    memset(&peer, 0, sizeof(peer));
    peer.sin_family = AF_INET;
    peer.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    peer.sin_port = htons(simPeerPort_);

    sendto(sockfd_, buf, sizeof(buf), 0, (const struct sockaddr *)&peer, sizeof(peer));
}

} // namespace sim
} // namespace echomaze
