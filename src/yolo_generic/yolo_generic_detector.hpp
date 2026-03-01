#ifndef YOLO_GENERIC_DETECTOR_H
#define YOLO_GENERIC_DETECTOR_H

#include <opencv2/opencv.hpp>
#include <onnxruntime_cxx_api.h>
#include <string>
#include <vector>
#include <set>
#include <memory>

#include "yolo_generic_callback.hpp"
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic
{

class CYOLOGenericDetector
{
public:
    static CYOLOGenericDetector& getInstance()
    {
        static CYOLOGenericDetector instance;
        return instance;
    }

    CYOLOGenericDetector(CYOLOGenericDetector const&) = delete;
    void operator=(CYOLOGenericDetector const&) = delete;

private:
    CYOLOGenericDetector() {}

public:
    ~CYOLOGenericDetector()
    {
        if (!m_exit_thread)
        {
            uninit();
        }
    }

public:
    bool init(const std::string& cam_path, const std::string& onnx_model_path, 
              const std::string& virtual_device_path, std::vector<std::string>& classNames, 
              CCallBack_YOLOGeneric* callback);
    bool uninit();
    
    int run();
    
    void detect();
    void pause();
    void stop();
    
    void loadAllowedClassIndices(const Json_de& json_array);

private:
    void processFrame(cv::Mat& frame);
    void preprocessFrame(const cv::Mat& frame, std::vector<float>& input_tensor_values);
    void postprocessOutput(float* output_raw, const std::vector<int64_t>& shape, 
                          cv::Mat& frame, const cv::Size& original_size);
    void drawDetections(cv::Mat& frame, const std::vector<cv::Rect>& boxes,
                       const std::vector<float>& confidences, const std::vector<int>& class_ids,
                       const std::vector<int>& indices);
    void drawCornerTriangles(cv::Mat& frame, const cv::Rect& box, const cv::Scalar& color);
    void sendDetectionResults(const std::vector<cv::Rect>& boxes,
                             const std::vector<float>& confidences, 
                             const std::vector<int>& class_ids,
                             const std::vector<int>& indices,
                             const cv::Size& frame_size);

private:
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
    
    std::unique_ptr<Ort::Env> m_ort_env;
    std::unique_ptr<Ort::Session> m_ort_session;
    std::unique_ptr<Ort::SessionOptions> m_session_options;
    
    cv::VideoCapture m_video_capture;
    cv::VideoWriter m_video_writer;
    int m_video_fd = -1;
    bool m_virtual_device_opened = false;
    
    const int INPUT_WIDTH = 640;
    const int INPUT_HEIGHT = 640;
    const float CONF_THRESHOLD = 0.5f;
    const float NMS_THRESHOLD = 0.4f;
    const int NUM_CLASSES = 80;
};

}
}

#endif
