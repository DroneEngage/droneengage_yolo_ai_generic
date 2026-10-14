#ifndef IMX500_UDP_RECEIVER_H
#define IMX500_UDP_RECEIVER_H

/**
 * @brief UDP receiver for the IMX500 / rpicam-apps DE postprocessor feed.
 * Ported from droneengage_yolo_ai (udp_de_object_detection_tracking.*) as
 * a regular member class (was a singleton) so a backend instance owns it.
 *
 * Wire format per datagram (one detection per packet):
 *   u32   start delimiter 0xDDCCBBAA
 *   4xf64 x, y, width, height (normalized top-left box)
 *   u8    name length, then name bytes
 *   u32   category (class id)
 *   f32   confidence [0..1]
 */

#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>

#include <string>
#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <functional>

namespace de
{
namespace perceive
{
namespace imx500_udp
{

struct ParsedDetection {
    double x, y;          // Top-left corner coordinates of the detected object's bounding box
    double width, height; // Dimensions of the detected object's bounding box
    std::string name;     // The name or label of the detected object (e.g., "person", "car")
    uint32_t category;    // object class-id
    float confidence;     // The confidence score of the detection (0.0 to 1.0)
};

using ONRECIEVE = std::function<void(ParsedDetection)>;

// Parses the raw datagram into ParsedDetection; public so tests can feed
// recorded packets without a socket.
bool parseDetectionPacket(const char* buffer, size_t size, ParsedDetection& detection_data);

class CUdpAiReceiver {
    public:
        CUdpAiReceiver() = default;
        ~CUdpAiReceiver();

        CUdpAiReceiver(CUdpAiReceiver const&)         = delete;
        void operator=(CUdpAiReceiver const&)        = delete;

        // Binds the UDP socket and starts the receive thread.
        // Throws std::runtime_error on socket/bind failure.
        void init(const int port, ONRECIEVE callback);

        // Stops the receive thread and cleans up resources.
        void uninit();

        // Actual bound port (valid after init; differs from the requested
        // port when 0 was passed for an ephemeral port).
        int boundPort() const;

    private:
        void run();

    private:
        int sockfd_ = -1;                 // Socket file descriptor
        int port_ = -1;                   // UDP port number
        struct sockaddr_in servaddr_;     // Server address structure
        struct sockaddr_in clientaddr_;   // Client address structure (for `recvfrom` to store sender's info)
        static const int MAX_BUFFER_SIZE = 1024; // Maximum size for the UDP receive buffer

        std::atomic_bool m_exit {false}; // Atomic flag to safely signal the thread to exit.
        ONRECIEVE m_callback = nullptr;  // Callback function pointer.
        std::thread m_receiveThread;     // The thread that will run the `run()` method.
        std::mutex m_mutex;              // Mutex for thread-safe operations.
};

}
}
}

#endif // IMX500_UDP_RECEIVER_H
