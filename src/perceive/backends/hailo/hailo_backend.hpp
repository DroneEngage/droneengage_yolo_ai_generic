#ifndef PERCEIVE_HAILO_BACKEND_H
#define PERCEIVE_HAILO_BACKEND_H

/**
 * @brief de_perceive backend "hailo": frame input (de_capture frame bus, or
 * V4L2 for development) -> HailoRT (HEF model, NMS on chip) ->
 * observations. Ported from droneengage_yolo_ai yolo_ai.cpp.
 *
 * Compiled only when PERCEIVE_BACKEND_HAILO is defined (HailoRT found and
 * TEST_MODE off); on other hosts the backend is not part of the binary.
 * The NMS-output -> observation mapping lives in hailo_nms_obs.hpp which is
 * Hailo-free and unit-tested on x86.
 */

#include <set>
#include <mutex>
#include <atomic>

#include "../../perceive_backend.hpp"
#include "../../video.hpp"   // CA-0087: CFrameBusChannelCapture

namespace de
{
namespace perceive
{
namespace hailo
{

class CHailoBackend : public de::perceive::IPerceiveBackend
{
public:
    static CHailoBackend& getInstance()
    {
        static CHailoBackend instance;
        return instance;
    }

    CHailoBackend(CHailoBackend const&) = delete;
    void operator=(CHailoBackend const&) = delete;

private:
    CHailoBackend() = default;

public:
    // de::perceive::IPerceiveBackend
    std::string name() const override { return "hailo"; }
    bool init(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink) override;
    bool uninit() override;
    int run() override;
    void stop() override;
    void detect() override;
    void pause() override;
    void loadAllowedClassIndices(const Json_de& json_array) override;
    double confidenceFloor() const override { return m_confidence_threshold; }

private:
    void clearCameraOverlayShapes();
    void publishOverlay(Json_de& overlay_list, const int best_overlay_index, const uint64_t frame_counter);

    // MP-0215: the class filter is written on the bus thread
    // (perceive.configure / perceive.restore) while the inference loop reads
    // it - take a mutex-guarded snapshot instead of sharing the set
    std::set<size_t> allowedClassIndices() const
    {
        std::lock_guard<std::mutex> lock(m_allowed_class_indices_mutex);
        return m_allowed_class_indices;
    }

private:
    de::perceive::BackendConfig m_config;
    de::perceive::IObservationSink* m_sink = nullptr;

    std::atomic_bool m_exit_thread {true};
    std::atomic_bool m_is_detection_active {false};
    bool m_object_found = false;
    bool m_de_camera_draw = false;
    bool m_overlay_shapes_drawn = false;
    int m_overlay_frames_between_updates = 5;

    std::string m_source_video_device;
    std::string m_output_video_device;

    // CA-0087: source=framebus - frames come from a de_capture channel
    // socket; no V4L2 input or output device is opened.
    bool m_source_is_frame_bus = false;
    std::string m_frame_bus_socket;
    de::tracker::CFrameBusChannelCapture m_frame_bus_capture;
    std::string m_hef_model_path;
    std::vector<std::string> m_class_names;

    std::set<size_t> m_allowed_class_indices;
    mutable std::mutex m_allowed_class_indices_mutex;

    float m_confidence_threshold = 0.5f;
    float m_nms_iou_threshold = 0.45f;
};

}
}
}

#endif // PERCEIVE_HAILO_BACKEND_H
