#ifndef YOLO_GENERIC_RKNN_DETECTOR_H
#define YOLO_GENERIC_RKNN_DETECTOR_H

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>
#include <set>
#include <map>
#include "yolo_generic_rknn_callback.hpp"
#include "../helpers/json_nlohmann.hpp"

#ifdef RKNN_RUNTIME_AVAILABLE
#include <rknn_api.h>
#endif

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic_rknn
{

class CYOLOGenericRKNNDetector
{
public:
    static CYOLOGenericRKNNDetector& getInstance()
    {
        static CYOLOGenericRKNNDetector instance;
        return instance;
    }

    CYOLOGenericRKNNDetector(CYOLOGenericRKNNDetector const&) = delete;
    void operator=(CYOLOGenericRKNNDetector const&) = delete;

private:
    CYOLOGenericRKNNDetector() = default;

public:
    ~CYOLOGenericRKNNDetector();

    bool init(const std::string& cam_path,
              const std::string& model_path,
              const std::string& virtual_device_path,
              std::vector<std::string>& classNames,
              CCallBack_YOLOGenericRKNN* callback);

    bool uninit();
    int run();

    void detect();
    void pause();
    void stop();

    void loadAllowedClassIndices(const Json_de& json_array);
    void setAdvancedTrackingParameters(const int frames_to_skip_between_messages,
                                       const int frame_to_skip_between_track_process);
    void setCameraDraw(const bool de_camera_draw);

private:
    void processFrame(cv::Mat& frame);
    void drawDetections(cv::Mat& frame, const std::vector<Json_de>& detections);
    void sendDetectionsCallback(const std::vector<Json_de>& detections);
    Json_de buildOverlayDetections(const std::vector<Json_de>& detections) const;
    void clearCameraOverlayShapes();
    std::vector<int> nmsBoxes(const std::vector<cv::Rect>& boxes,
                              const std::vector<float>& scores,
                              float nms_threshold) const;

#ifdef RKNN_RUNTIME_AVAILABLE
    bool initRKNNRuntime();
    std::vector<Json_de> postprocessOutput(const std::vector<rknn_output>& outputs,
                                           int original_width,
                                           int original_height);
#endif

private:
    bool m_exit_thread = true;
    bool m_is_detection_active = false;
    bool m_object_found = false;

    std::string m_source_video_device;
    std::string m_output_video_device;
    std::string m_model_path;
    std::vector<std::string> m_class_names;
    std::set<size_t> m_allowed_class_indices;

    CCallBack_YOLOGenericRKNN* m_callback = nullptr;

    cv::VideoCapture m_video_capture;
    cv::VideoWriter m_video_writer;
    cv::Mat m_rknn_resized_frame;
    cv::Mat m_rknn_rgb_frame;

    int m_frames_to_skip_between_messages = 15;
    int m_frame_to_skip_between_track_process = 1;
    int m_track_process_counter = 0;
    int m_message_counter = 0;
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

#ifdef RKNN_RUNTIME_AVAILABLE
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
#endif
};

}
}

#endif
