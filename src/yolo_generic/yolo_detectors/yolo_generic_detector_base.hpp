#ifndef YOLO_GENERIC_DETECTOR_BASE_H
#define YOLO_GENERIC_DETECTOR_BASE_H

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>
#include <set>
#include <memory>

#ifdef ONNX_RUNTIME_AVAILABLE
#include <onnxruntime_c_api.h>
#endif

#include "../yolo_generic_callback.hpp"
#include "../stability_detector.hpp"
#include "../../helpers/json_nlohmann.hpp"
#include <map>

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic
{

class CYOLOGenericDetectorBase
{
public:
    virtual ~CYOLOGenericDetectorBase() = default;

    // Common public interface
    bool init(const std::string& cam_path, const std::string& onnx_model_path, 
              const std::string& virtual_device_path, std::vector<std::string>& classNames, 
              CCallBack_YOLOGeneric* callback);
    bool uninit();
    
    int run();
    
    void detect();
    void pause();
    void stop();
    
    void loadAllowedClassIndices(const Json_de& json_array);
    void setAdvancedTrackingParameters(const int frames_to_skip_between_messages,
                                       const int frame_to_skip_between_track_process);
    void setCameraDraw(const bool de_camera_draw);

protected:
    // Protected constructor for derived classes
    CYOLOGenericDetectorBase();

    // Pure virtual methods for model-specific behavior
    virtual std::vector<Json_de> postprocessOutput(OrtValue** outputs, int output_count, 
                                                   int original_width, int original_height) = 0;
    virtual std::vector<int64_t> getOutputShape() const = 0;
    virtual std::string getModelName() const = 0;

    // Common protected methods
    void processFrame(cv::Mat& frame);
    void drawDetections(cv::Mat& frame, const std::vector<Json_de>& detections);
    void sendDetectionsCallback(const std::vector<Json_de>& detections);
    Json_de buildOverlayDetections(const std::vector<Json_de>& detections) const;
    void clearCameraOverlayShapes();
    void updateDetectionCandidates(const std::vector<Json_de>& detections);
    Json_de getBestStableCandidate() const;
    void initializeHeatMap(int frame_width, int frame_height);
    void updateHeatMap(const std::vector<Json_de>& detections);
    float calculatePositionScore(const cv::Rect& bbox) const;

#ifdef ONNX_RUNTIME_AVAILABLE
    bool initONNXRuntime();
    void cleanupONNXRuntime();
    cv::Mat preprocessFrame(const cv::Mat& frame);
    std::vector<int> nmsBoxes(const std::vector<cv::Rect>& boxes, const std::vector<float>& scores, float nms_threshold);
#endif

protected:
    // Common member variables
    bool m_exit_thread = true;
    bool m_is_detection_active = false;
    bool m_object_found = false;

    std::string m_source_video_device;
    std::string m_output_video_device;
    std::string m_onnx_model_path;
    std::vector<std::string> m_class_names;
    Json_de m_prev_best_object_json;
    
    std::set<size_t> m_allowed_class_indices;
    
    CCallBack_YOLOGeneric* m_callback = nullptr;
    
    cv::VideoCapture m_video_capture;
    cv::VideoWriter m_video_writer;
    int m_video_fd = -1;
    bool m_virtual_device_opened = false;

    int m_frames_to_skip_between_messages = 15;
    int m_frame_to_skip_between_track_process = 5;
    int m_track_process_counter = 0;
    int m_message_counter = 0;
    bool m_de_camera_draw = false;
    bool m_overlay_shapes_drawn = false;

    CStabilityDetector m_stability_detector;
    
    struct DetectionCandidate {
        std::string class_name;
        int class_id;
        float sum_confidence;
        int consecutive_frames;
        cv::Rect last_bbox;
        int frames_since_last_seen;
        float stability_score;
    };
    
    std::map<int, DetectionCandidate> m_detection_candidates;
    int m_stability_window = 5;
    float m_position_tolerance = 50.0f;
    int m_max_frames_without_detection = 30;
    
    // Frame dimensions for coordinate normalization
    int m_frame_width = 640;
    int m_frame_height = 480;

    struct HeatMapCell {
        float heat_value = 0.0f;
        int frame_count = 0;
        cv::Point2f last_position;
    };

    cv::Mat m_heat_map;
    std::vector<std::vector<HeatMapCell>> m_heat_grid;
    int m_heat_grid_size = 20;  // 20x20 grid
    float m_center_preference_weight = 0.3f;  // Weight for center preference
    float m_heat_decay_rate = 0.95f;  // Heat decay per frame
    cv::Rect m_center_region;  // Define center region

#ifdef ONNX_RUNTIME_AVAILABLE
    // ONNX Runtime components
    OrtEnv* m_ort_env = nullptr;
    OrtSession* m_ort_session = nullptr;
    OrtSessionOptions* m_session_options = nullptr;
    std::vector<const char*> m_input_names;
    std::vector<const char*> m_output_names;
    std::vector<std::vector<int64_t>> m_input_shapes;
    std::vector<std::vector<int64_t>> m_output_shapes;
    
    // YOLO specific parameters
    float m_confidence_threshold = 0.5f;
    float m_nms_threshold = 0.4f;
    int m_input_width = 640;
    int m_input_height = 640;
#endif
};

}
}

#endif
