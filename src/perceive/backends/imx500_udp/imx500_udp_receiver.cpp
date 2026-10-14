/**
 *
 * UDP listener for detection packets sent by the postprocessor object
 * detection class in rpicamera (DE-Version).
 * Related to [https://github.com/raspberrypi/rpicam-apps/pull/851]
 *
 * Ported from droneengage_yolo_ai/src/yolo_ai/udp_de_object_detection_tracking.cpp
 * (singleton -> owned instance; size check now also covers the category field).
 */

#include <iostream>
#include <vector>
#include <sstream>
#include <cstring>
#include <stdexcept>

#include "../../../helpers/colors.hpp"

#include "imx500_udp_receiver.hpp"

using namespace de::perceive::imx500_udp;

// Start delimiter used to validate the beginning of a valid packet.
static const uint32_t START_DELIMITER = 0xDDCCBBAA;

// Minimum expected size of a valid packet, excluding the name string bytes:
// delimiter + 4 doubles + name length byte + category + confidence.
static const size_t MIN_PACKET_SIZE = sizeof(START_DELIMITER) + (sizeof(double) * 4)
                                    + sizeof(uint8_t) + sizeof(uint32_t) + sizeof(float);

bool de::perceive::imx500_udp::parseDetectionPacket(const char* buffer, size_t size, ParsedDetection& detection_data)
{
    // memcpy-based reads: the fields are packed at odd offsets after the
    // 4-byte delimiter, so a cast to double*/uint32_t* would be unaligned.
    if (size < MIN_PACKET_SIZE) {
        std::cerr << "Packet too small to be a valid detection." << std::endl;
        return false;
    }

    uint32_t delimiter;
    std::memcpy(&delimiter, buffer, sizeof(delimiter));
    if (delimiter != START_DELIMITER) {
        std::cerr << "Invalid packet: delimiter not found." << std::endl;
        return false;
    }

    size_t offset = sizeof(START_DELIMITER);

    // Read x, y, width, and height.
    std::memcpy(&detection_data.x,      buffer + offset, sizeof(double)); offset += sizeof(double);
    std::memcpy(&detection_data.y,      buffer + offset, sizeof(double)); offset += sizeof(double);
    std::memcpy(&detection_data.width,  buffer + offset, sizeof(double)); offset += sizeof(double);
    std::memcpy(&detection_data.height, buffer + offset, sizeof(double)); offset += sizeof(double);

    // Read the length of the object's name.
    uint8_t name_length;
    std::memcpy(&name_length, buffer + offset, sizeof(uint8_t));
    offset += sizeof(uint8_t);

    if (offset + name_length + sizeof(uint32_t) + sizeof(float) > size) {
        std::cerr << "Invalid packet: name length exceeds buffer size." << std::endl;
        return false;
    }

    // Extract the name string.
    detection_data.name.assign(buffer + offset, name_length);
    offset += name_length;

    std::memcpy(&detection_data.category, buffer + offset, sizeof(uint32_t));
    offset += sizeof(uint32_t);

    // Read the confidence score.
    std::memcpy(&detection_data.confidence, buffer + offset, sizeof(float));

    return true;
}

CUdpAiReceiver::~CUdpAiReceiver() {
    uninit();
}

void CUdpAiReceiver::init(const int port, ONRECIEVE callback) {
    std::lock_guard<std::mutex> lock(m_mutex);

    if (sockfd_ != -1) {
        std::cerr << "CUdpAiReceiver is already initialized." << std::endl;
        return;
    }

    port_ = port;
    m_callback = callback;
    m_exit = false;

    // Create a UDP socket.
    if ((sockfd_ = socket(AF_INET, SOCK_DGRAM, 0)) < 0) {
        perror("Failed to create socket");
        throw std::runtime_error("Failed to create socket.");
    }

    // Set up server address structure.
    memset(&servaddr_, 0, sizeof(servaddr_));
    servaddr_.sin_family = AF_INET;
    servaddr_.sin_addr.s_addr = INADDR_ANY;
    servaddr_.sin_port = htons(port_);

    // Bind the socket to the specified IP address and port.
    if (bind(sockfd_, (const struct sockaddr *)&servaddr_, sizeof(servaddr_)) < 0) {
        perror("Failed to bind socket");
        close(sockfd_);
        sockfd_ = -1;
        throw std::runtime_error("Failed to bind socket.");
    }

    // When port 0 was requested the kernel picks an ephemeral port; read it
    // back so callers (and tests) can learn where packets are expected.
    if (port_ == 0) {
        socklen_t addr_len = sizeof(servaddr_);
        if (getsockname(sockfd_, (struct sockaddr *)&servaddr_, &addr_len) == 0) {
            port_ = ntohs(servaddr_.sin_port);
        }
    }

    std::cout << "Listening for UDP detection packets on port " << port_ << "..." << std::endl;

    // Start the receive thread.
    m_receiveThread = std::thread(&CUdpAiReceiver::run, this);

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Start UDP AI Receiver on port: " << _INFO_CONSOLE_BOLD_TEXT << port_ << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void CUdpAiReceiver::uninit() {
    std::lock_guard<std::mutex> lock(m_mutex);

    // If the socket is not open, the receiver is not initialized.
    if (sockfd_ == -1) {
        return;
    }

    std::cout << "Stopping CUdpAiReceiver..." << std::endl;

    m_exit = true; // Signal the thread to exit.

    // shutdown() unblocks the recvfrom in `run` (close alone does not
    // reliably wake a blocking recv on Linux), then close.
    shutdown(sockfd_, SHUT_RDWR);
    close(sockfd_);
    sockfd_ = -1;

    // Wait for the thread to finish.
    if (m_receiveThread.joinable()) {
        m_receiveThread.join();
    }

    // Reset member variables to their initial state.
    port_ = -1;
    m_callback = nullptr;

    std::cout << "CUdpAiReceiver stopped and resources released." << std::endl;
}

int CUdpAiReceiver::boundPort() const {
    return port_;
}

void CUdpAiReceiver::run() {
    char buffer[MAX_BUFFER_SIZE];
    ParsedDetection detection;
    socklen_t len;

    while (!m_exit) {
        len = sizeof(clientaddr_);

        // Receive data from the socket.
        ssize_t n = recvfrom(sockfd_, (char*)buffer, MAX_BUFFER_SIZE, 0,
                             (struct sockaddr *)&clientaddr_, &len);

        // Check if `m_exit` has been set, which happens when `uninit` is called.
        // If the socket is closed, `recvfrom` will return with an error, and we should check
        // the exit flag to distinguish between a graceful shutdown and an actual error.
        if (m_exit) {
            break;
        }

        if (n < 0) {
            perror("recvfrom failed");
            continue; // Continue the loop to check `m_exit` again.
        }

        // If a valid callback is set and parsing is successful, invoke the callback.
        if (m_callback && parseDetectionPacket(buffer, n, detection)) {
            m_callback(detection);
        }
    }
}
