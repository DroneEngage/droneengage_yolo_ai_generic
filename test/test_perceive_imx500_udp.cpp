/**
 * @file test_perceive_imx500_udp.cpp
 * @brief imx500_udp backend test: a recorded wire packet fed over a real
 *        loopback UDP socket must produce the matching observation.
 *
 * Wire format (one detection per datagram):
 *   u32 0xDDCCBBAA | 4xf64 x,y,w,h | u8 name_len + name | u32 category | f32 conf
 *
 * Built with BUILD_TESTS=ON; run ./test/test_perceive_imx500_udp.
 */

#include <chrono>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

#include "../src/de_common/de_databus/messages.hpp"
#include "../src/perceive/perceive_backend.hpp"
#include "../src/perceive/backends/imx500_udp/imx500_udp_receiver.hpp"
#include "../src/perceive/backends/imx500_udp/imx500_udp_backend.hpp"

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

static const std::vector<std::string> CLASSES = {"person", "car", "dog"};

// builds a wire-format detection datagram
static std::vector<uint8_t> makePacket(double x, double y, double w, double h,
                                       const std::string& name, uint32_t category, float conf)
{
    std::vector<uint8_t> p;
    auto append = [&](const void* data, size_t n)
    {
        const uint8_t* b = (const uint8_t*) data;
        p.insert(p.end(), b, b + n);
    };

    const uint32_t delimiter = 0xDDCCBBAA;
    const uint8_t name_len = (uint8_t) name.size();
    append(&delimiter, sizeof(delimiter));
    append(&x, sizeof(double));
    append(&y, sizeof(double));
    append(&w, sizeof(double));
    append(&h, sizeof(double));
    append(&name_len, sizeof(name_len));
    append(name.data(), name.size());
    append(&category, sizeof(category));
    append(&conf, sizeof(conf));
    return p;
}

static bool sendPacket(int port, const std::vector<uint8_t>& packet)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return false;

    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    const ssize_t sent = sendto(fd, packet.data(), packet.size(), 0,
                                (struct sockaddr*) &addr, sizeof(addr));
    close(fd);
    return sent == (ssize_t) packet.size();
}

class CollectingSink : public de::perceive::IObservationSink
{
public:
    std::vector<de::ai::ObservationFrame> frames;
    std::vector<int> statuses;

    void onObservations(const de::ai::ObservationFrame& frame) override { frames.push_back(frame); }
    void onDetectionStatus(const int& status) override { statuses.push_back(status); }
    void onOverlayDetections(const Json_de) override {}
    void onOverlayRemove() override {}
};

static bool waitForFrames(const CollectingSink& sink, size_t count)
{
    for (int i = 0; i < 200 && sink.frames.size() < count; ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return sink.frames.size() >= count;
}

bool test_parse_packet()
{
    std::cout << "Testing: recorded wire packet parses..." << std::endl;

    const auto packet = makePacket(0.10, 0.20, 0.30, 0.40, "person", 0, 0.87f);

    de::perceive::imx500_udp::ParsedDetection d;
    ASSERT_TRUE(de::perceive::imx500_udp::parseDetectionPacket((const char*) packet.data(), packet.size(), d));
    ASSERT_TRUE(d.x > 0.09 && d.x < 0.11);
    ASSERT_TRUE(d.width > 0.29 && d.width < 0.31);
    ASSERT_EQ(d.name, std::string("person"));
    ASSERT_EQ(d.category, (uint32_t) 0);
    ASSERT_TRUE(d.confidence > 0.86f && d.confidence < 0.88f);

    // garbage and truncation are rejected
    const std::vector<uint8_t> garbage = {0x01, 0x02, 0x03};
    ASSERT_TRUE(!de::perceive::imx500_udp::parseDetectionPacket((const char*) garbage.data(), garbage.size(), d));

    auto truncated = packet;
    truncated.resize(packet.size() - 3);   // clip inside the trailing float
    ASSERT_TRUE(!de::perceive::imx500_udp::parseDetectionPacket((const char*) truncated.data(), truncated.size(), d));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_backend_udp_to_obs()
{
    std::cout << "Testing: backend + live UDP packet -> matching obs..." << std::endl;

    CollectingSink sink;
    auto& backend = de::perceive::imx500_udp::CImx500UdpBackend::getInstance();

    de::perceive::BackendConfig config;
    config.cam_id = "DE-IMX500";
    config.class_names = CLASSES;
    config.external_ai_feed_port = 0;   // ephemeral; read back via boundPort()

    ASSERT_TRUE(backend.init(config, &sink));
    const int port = backend.boundPort();
    ASSERT_TRUE(port > 0);

    std::thread runner([&]{ backend.run(); });
    backend.detect();

    // feed the recorded packet
    ASSERT_TRUE(sendPacket(port, makePacket(0.10, 0.20, 0.30, 0.40, "person", 0, 0.87f)));
    ASSERT_TRUE(waitForFrames(sink, 1));

    {
        const de::ai::ObservationFrame& f = sink.frames[0];
        ASSERT_EQ(f.cam_id, std::string("DE-IMX500"));
        ASSERT_TRUE(f.tm_capture > 0);
        ASSERT_EQ(f.obs.size(), (size_t) 1);

        const de::ai::Observation& o = f.obs[0];
        ASSERT_EQ(o.cls, std::string("person"));
        ASSERT_TRUE(o.has_cls_id && o.cls_id == 0);
        ASSERT_TRUE(o.conf > 0.86 && o.conf < 0.88);
        ASSERT_TRUE(o.x > 0.09 && o.x < 0.11);
        ASSERT_TRUE(o.y > 0.19 && o.y < 0.21);
        ASSERT_TRUE(o.w > 0.29 && o.w < 0.31);
        ASSERT_TRUE(o.h > 0.39 && o.h < 0.41);
    }

    // ENABLED then DETECTED transitions
    ASSERT_TRUE(sink.statuses.size() >= 2);
    ASSERT_EQ(sink.statuses[0], (int) TrackingTarget_STATUS_AI_Recognition_ENABLED);
    ASSERT_EQ(sink.statuses[1], (int) TrackingTarget_STATUS_AI_Recognition_DETECTED);

    // class filter: category 5 not in the allowed set -> no new frame
    backend.loadAllowedClassIndices(Json_de::parse("[2]"));
    ASSERT_TRUE(sendPacket(port, makePacket(0.1, 0.1, 0.2, 0.2, "cat", 5, 0.9f)));
    ASSERT_TRUE(!waitForFrames(sink, 2));

    // allowed class 2 flows again; name from packet wins over class_names
    ASSERT_TRUE(sendPacket(port, makePacket(0.50, 0.50, 0.10, 0.10, "dog", 2, 0.66f)));
    ASSERT_TRUE(waitForFrames(sink, 2));
    ASSERT_EQ(sink.frames[1].obs.size(), (size_t) 1);
    ASSERT_EQ(sink.frames[1].obs[0].cls, std::string("dog"));

    // degenerate box = "nothing seen" marker -> empty frame + LOST
    backend.loadAllowedClassIndices(Json_de::array());
    ASSERT_TRUE(sendPacket(port, makePacket(0.0, 0.0, 0.0, 0.0, "", 0, 0.0f)));
    ASSERT_TRUE(waitForFrames(sink, 3));
    ASSERT_EQ(sink.frames[2].obs.size(), (size_t) 0);
    ASSERT_EQ(sink.statuses.back(), (int) TrackingTarget_STATUS_AI_Recognition_LOST);

    // paused backend drops packets
    backend.pause();
    ASSERT_TRUE(sendPacket(port, makePacket(0.1, 0.1, 0.2, 0.2, "car", 1, 0.9f)));
    ASSERT_TRUE(!waitForFrames(sink, 4));

    backend.stop();
    runner.join();
    backend.uninit();

    std::cout << "passed" << std::endl;
    return true;
}

int main()
{
    bool ok = true;

    ok &= test_parse_packet();
    ok &= test_backend_udp_to_obs();

    if (ok)
    {
        std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
        return 0;
    }

    std::cout << std::endl << "TESTS FAILED" << std::endl;
    return 1;
}
