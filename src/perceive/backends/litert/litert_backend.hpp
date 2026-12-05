#ifndef LITERT_BACKEND_H
#define LITERT_BACKEND_H

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>
#include <set>
#include <mutex>
#include <atomic>
#include <cstdint>

#include "litert_runtime_loader.hpp"

#include "../../perceive_backend.hpp"
#include "../../../helpers/json_nlohmann.hpp"

#ifdef DE_ANDROID
// The frame bus replaces V4L2 on Android (DISC-05 D2): raw frames arrive
// through a shared-memory ring the app camera service owns.
#include "../../../de_common/de_framebus/frame_bus_client.hpp"
#else
// CA-0066: on Linux the frame-bus source is a de_capture channel socket
// (group B) - CFrameBusChannelCapture lives in perceive/video.hpp.
#include "../../video.hpp"
#endif

using Json_de = nlohmann::json;

namespace de
{
namespace perceive
{
namespace litert
{

// DE-0257 test hook: make the next `count` runs fail as a lost GPU
// context would; the backend then takes the GPU -> CPU fallback path.
void testForceRunFailures(int count);

// DE-0260 test hook: make the next `count` compileModel() calls fail.
void testForceCompileFailures(int count);

/**
 * @brief The "litert" perceive backend: TFLite models through the LiteRT
 *        C API (AN-0203, DISC-05 D3 phase 2).
 *
 * Model compilation first requests the GPU accelerator
 * (kLiteRtHwAcceleratorGpu -> libLiteRtClGlAccelerator.so, OpenCL/GL on
 * the phone); when that fails the model is recompiled for
 * kLiteRtHwAcceleratorCpu (XNNPACK, statically linked into libLiteRt)
 * and the fallback is logged.
 *
 * The capture/publish scaffolding mirrors the onnx backend: V4L2 in /
 * v4l2loopback out on Linux, the frame bus in on Android, one
 * observation frame per processed frame. libLiteRt is dlopen'd at run
 * time - init fails cleanly on hosts without it.
 */
class CLitertBackend : public de::perceive::IPerceiveBackend
{
public:
    static CLitertBackend& getInstance()
    {
        static CLitertBackend instance;
        return instance;
    }

    CLitertBackend(CLitertBackend const&) = delete;
    void operator=(CLitertBackend const&) = delete;

private:
    CLitertBackend() = default;

public:
    ~CLitertBackend()
    {
        if (!m_exit_thread)
        {
            uninit();
        }
    }

    // de::perceive::IPerceiveBackend
    std::string name() const override { return "litert"; }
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

    // "gpu" | "cpu" once the model compiled, "" before init.
    const std::string& activeAccelerator() const { return m_active_accelerator; }

private:
    bool captureFrame(cv::Mat& frame, uint64_t& tm_capture);
#ifdef DE_ANDROID
    cv::Mat busFrameToMat(const de::framebus::FrameView& view);
#endif

    bool initLiteRT();
    void cleanupLiteRT();
    bool compileModel(LiteRtHwAcceleratorSet accelerators, const char* accelerator_name);
    bool createIoBuffers();
    void destroyIoBuffers();
    void logCompiledModelErrors();
    void switchToCpu();   // DE-0257: run-time GPU -> CPU fallback

    bool infer(const cv::Mat& frame, std::vector<Json_de>& detections);
    cv::Mat preprocessFrame(const cv::Mat& frame);
    std::vector<Json_de> postprocessOutput(const float* output_data,
                                           const LiteRtLayout& output_layout,
                                           int original_width, int original_height);
    std::vector<int> nmsBoxes(const std::vector<cv::Rect>& boxes, const std::vector<float>& scores, float nms_threshold);

    void processFrame(cv::Mat& frame, uint64_t tm_capture);
    void drawDetections(cv::Mat& frame, const std::vector<Json_de>& detections);
    void publishObservations(const std::vector<Json_de>& detections, int frame_width, int frame_height, uint64_t tm_capture);
    void publishOverlay(const std::vector<Json_de>& detections);
    Json_de buildOverlayDetections(const std::vector<Json_de>& detections) const;
    void clearCameraOverlayShapes();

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

#ifndef DE_ANDROID
    cv::VideoCapture m_video_capture;
    cv::VideoWriter m_video_writer;
    // CA-0066: the de_capture channel source - live frames when
    // m_source_is_frame_bus is set, m_video_capture otherwise.
    de::tracker::CFrameBusChannelCapture m_frame_bus_capture;
#else
    de::framebus::CFrameBusClient m_frame_bus_client;
    uint64_t m_frame_bus_seq = 0;
#endif
    // CA-0066: true when live frames arrive on the frame bus - always on
    // Android, on Linux only when source=framebus fills
    // BackendConfig.frame_bus_socket.
    bool m_source_is_frame_bus = false;

    std::atomic<int> m_frame_stride{5};
    int m_overlay_frames_between_updates = 5;
    int m_track_process_counter = 0;
    int m_overlay_counter = 0;
    bool m_de_camera_draw = false;
    bool m_overlay_shapes_drawn = false;

    // LiteRT session. All owned handles released in cleanupLiteRT().
    LiteRtEnvironment  m_environment = nullptr;
    LiteRtModel        m_model = nullptr;
    LiteRtOptions      m_compile_options = nullptr;
    LiteRtCompiledModel m_compiled_model = nullptr;
    LiteRtTensorBuffer m_input_buffer = nullptr;
    LiteRtTensorBuffer m_output_buffer = nullptr;
    size_t             m_output_buffer_floats = 0;

    // model tensor layout (the yolo11n package ships NCHW float32,
    // identical to the onnx graph)
    int m_input_width = 640;
    int m_input_height = 640;
    LiteRtLayout m_output_layout = {};

    std::string m_active_accelerator;

    // YOLO postprocess parameters (same thresholds as the onnx backend)
    float m_confidence_threshold = 0.5f;
    float m_nms_threshold = 0.4f;
};

}
}
}

#endif
