#ifndef IMX500_UDP_BACKEND_H
#define IMX500_UDP_BACKEND_H

/**
 * @brief de_perceive backend "imx500_udp": detections arrive as UDP datagrams
 * from the IMX500 / rpicam-apps DE postprocessor (or any source speaking the
 * same wire format). No video device, no model - the AI runs on the sensor
 * side; this backend only parses packets into observation frames.
 *
 * One packet = one detection = one observation frame carrying a single obs.
 * A packet whose box is degenerate (w<=0 or h<=0) is the source's
 * "nothing seen" marker and publishes an empty frame so the track stage
 * can age its tracks.
 */

#include <set>
#include <mutex>
#include <atomic>
#include <condition_variable>

#include "../../perceive_backend.hpp"
#include "imx500_udp_receiver.hpp"

namespace de
{
namespace perceive
{
namespace imx500_udp
{

class CImx500UdpBackend : public de::perceive::IPerceiveBackend
{
public:
    static CImx500UdpBackend& getInstance()
    {
        static CImx500UdpBackend instance;
        return instance;
    }

    CImx500UdpBackend(CImx500UdpBackend const&) = delete;
    void operator=(CImx500UdpBackend const&) = delete;

private:
    CImx500UdpBackend() = default;

public:
    // de::perceive::IPerceiveBackend
    std::string name() const override { return "imx500_udp"; }
    bool init(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink) override;
    bool uninit() override;
    int run() override;
    void stop() override;
    void detect() override;
    void pause() override;
    void loadAllowedClassIndices(const Json_de& json_array) override;

    // Port actually bound by the receiver (after init; useful for tests
    // that pass port 0 for an ephemeral port).
    int boundPort() const { return m_receiver.boundPort(); }

    // The packet -> observations path, callable without the socket so tests
    // can feed recorded detections directly.
    void processDetection(const ParsedDetection& detection);

private:
    void clearCameraOverlayShapes();

    // MP-0215: the class filter is written on the bus thread
    // (perceive.configure / perceive.restore) while processDetection reads it
    // on the receiver thread - every access goes through the mutex
    bool classIndexAllowed(const size_t class_index) const
    {
        std::lock_guard<std::mutex> lock(m_allowed_class_indices_mutex);
        return m_allowed_class_indices.empty()
            || m_allowed_class_indices.count(class_index) > 0;
    }

private:
    de::perceive::BackendConfig m_config;
    de::perceive::IObservationSink* m_sink = nullptr;
    CUdpAiReceiver m_receiver;

    std::mutex m_wait_mutex;
    std::condition_variable m_wait_cv;

    bool m_exit_thread = true;
    std::atomic_bool m_is_detection_active {false};
    bool m_object_found = false;
    bool m_de_camera_draw = false;
    bool m_overlay_shapes_drawn = false;
    int m_overlay_frames_between_updates = 5;
    uint64_t m_overlay_send_counter = 0;

    std::vector<std::string> m_class_names;
    std::set<size_t> m_allowed_class_indices;
    mutable std::mutex m_allowed_class_indices_mutex;
};

}
}
}

#endif // IMX500_UDP_BACKEND_H
