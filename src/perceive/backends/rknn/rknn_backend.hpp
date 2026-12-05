#ifndef PERCEIVE_RKNN_BACKEND_H
#define PERCEIVE_RKNN_BACKEND_H

/**
 * @brief de_perceive backend "rknn": de_capture frame-bus channel or V4L2
 * capture -> RKNN runtime (Rockchip NPU, .rknn model) -> observations.
 * Ported from the standalone
 * yolo_generic_rknn app (CA-0007): the output is obs-only — detections go to
 * the sink as ObservationFrame (6546 via the track stage) and overlays to
 * de_camera through the sink; the old onTrack/best-object sends are gone.
 *
 * Compiled only when PERCEIVE_BACKEND_RKNN is defined (RKNN SDK found);
 * on other hosts the backend is not part of the binary.
 */

#include <set>
#include <mutex>
#include <atomic>
#include <vector>
#include <chrono>
#include <opencv2/opencv.hpp>

#include "../../perceive_backend.hpp"
// CA-0086: source=framebus reads a de_capture channel socket through
// CFrameBusChannelCapture (the same client the onnx backend uses).
#include "../../video.hpp"

#include <rknn_api.h>

namespace de
{
namespace perceive
{
namespace rknn
{

class CRknnBackend : public de::perceive::IPerceiveBackend
{
public:
    static CRknnBackend& getInstance()
    {
        static CRknnBackend instance;
        return instance;
    }

    CRknnBackend(CRknnBackend const&) = delete;
    void operator=(CRknnBackend const&) = delete;

private:
    CRknnBackend() = default;
    ~CRknnBackend();

public:
    // de::perceive::IPerceiveBackend
    std::string name() const override { return "rknn"; }
    bool init(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink) override;
    bool uninit() override;
    int run() override;
    void stop() override;
    void detect() override;
    void pause() override;
    void loadAllowedClassIndices(const Json_de& json_array) override;
    // AN-0202: the thermal governor writes the stride while run() reads it
    void setFrameStride(const int frame_stride) override { m_frame_stride = frame_stride <= 0 ? 1 : frame_stride; }
    double confidenceFloor() const override { return m_confidence_threshold; }

    // Model + sink only (no video devices). init() = initModel() + opening
    // the capture/output devices; tests and offline use stop here.
    bool initModel(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink);

    // Run one image through the model and publish exactly one observation
    // frame to the sink (empty when nothing was detected), the same path a
    // captured frame takes. cam_id comes from the BackendConfig.
    bool processImage(const cv::Mat& image);

private:
    bool captureFrame(cv::Mat& frame, uint64_t& tm_capture);
    void processFrame(cv::Mat& frame, uint64_t tm_capture);
    void drawDetections(cv::Mat& frame, const std::vector<Json_de>& detections);
    void publishObservations(const std::vector<Json_de>& detections, int frame_width, int frame_height, uint64_t tm_capture);
    void publishOverlay(const std::vector<Json_de>& detections);
    Json_de buildOverlayDetections(const std::vector<Json_de>& detections) const;
    void clearCameraOverlayShapes();
    std::vector<int> nmsBoxes(const std::vector<cv::Rect>& boxes,
                              const std::vector<float>& scores,
                              float nms_threshold) const;

    bool infer(const cv::Mat& frame, std::vector<Json_de>& detections);
    bool initRKNNRuntime();
    std::vector<Json_de> postprocessOutput(const std::vector<rknn_output>& outputs,
                                           int original_width,
                                           int original_height);

    // MP-0215: the class filter is written on the bus thread
    // (perceive.configure / perceive.restore) while postprocess reads it on
    // the inference thread - every access goes through the mutex
    bool classIndexAllowed(const size_t class_index) const
    {
        std::lock_guard<std::mutex> lock(m_allowed_class_indices_mutex);
        return m_allowed_class_indices.empty()
            || m_allowed_class_indices.count(class_index) > 0;
    }

private:
    bool m_exit_thread = true;
    bool m_is_detection_active = false;
    bool m_object_found = false;

    de::perceive::BackendConfig m_config;
    de::perceive::IObservationSink* m_sink = nullptr;

    std::string m_source_video_device;
    std::string m_output_video_device;
    std::string m_model_path;
    std::vector<std::string> m_class_names;

    std::set<size_t> m_allowed_class_indices;
    mutable std::mutex m_allowed_class_indices_mutex;

    cv::VideoCapture m_video_capture;
    cv::VideoWriter m_video_writer;
    // CA-0086: the de_capture channel source - live frames when
    // m_source_is_frame_bus is set, m_video_capture otherwise.
    de::tracker::CFrameBusChannelCapture m_frame_bus_capture;
    bool m_source_is_frame_bus = false;
    cv::Mat m_rknn_resized_frame;
    cv::Mat m_rknn_rgb_frame;

    std::atomic<int> m_frame_stride{5};
    int m_overlay_frames_between_updates = 5;
    int m_track_process_counter = 0;
    int m_overlay_counter = 0;
    bool m_de_camera_draw = false;
    bool m_overlay_shapes_drawn = false;

    float m_confidence_threshold = 0.5f;
    float m_nms_threshold = 0.4f;
    int m_input_width = 640;
    int m_input_height = 640;
    bool m_benchmark_npu_only = false;
    bool m_benchmark_disable_draw = false;
    bool m_benchmark_disable_callback = false;
    bool m_benchmark_disable_writer = false;

    rknn_context m_rknn_ctx = 0;
    bool m_rknn_ready = false;
    rknn_input_output_num m_io_num = {};
    std::vector<rknn_tensor_attr> m_input_attrs;
    std::vector<rknn_tensor_attr> m_output_attrs;
    std::vector<rknn_output> m_rknn_outputs;
    std::vector<unsigned char> m_model_data;
    bool m_warned_unsupported_layout = false;

    // Inference timing variables
    std::chrono::high_resolution_clock::time_point m_inference_start_time;
    std::chrono::duration<double, std::milli> m_inference_time{0};
    int m_inference_count = 0;
    double m_avg_inference_time = 0.0;
};

}
}
}

#endif // PERCEIVE_RKNN_BACKEND_H
