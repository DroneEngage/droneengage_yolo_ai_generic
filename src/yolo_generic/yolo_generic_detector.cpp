#include <iostream>
#include <algorithm>
#include <thread>
#include <chrono>
#include <sstream>
#include "../helpers/colors.hpp"
#include "../helpers/helpers.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "yolo_generic_detector.hpp"

using namespace de::yolo_generic;

bool CYOLOGenericDetector::init(const std::string& cam_path, const std::string& onnx_model_path,
                                const std::string& virtual_device_path, std::vector<std::string>& classNames,
                                CCallBack_YOLOGeneric* callback)
{
    m_source_video_device = cam_path;
    m_onnx_model_path = onnx_model_path;
    m_output_video_device = virtual_device_path;
    m_class_names = classNames;
    m_callback = callback;
    m_exit_thread = false;

    try
    {
        m_ort_env = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "YOLO_Generic");
        m_session_options = std::make_unique<Ort::SessionOptions>();
        m_session_options->SetIntraOpNumThreads(1);
        m_session_options->SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Loading ONNX model: " << _INFO_CONSOLE_TEXT 
                  << m_onnx_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;

        m_ort_session = std::make_unique<Ort::Session>(*m_ort_env, m_onnx_model_path.c_str(), *m_session_options);

        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "ONNX model loaded successfully" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    catch (const Ort::Exception& e)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "ONNX Runtime error: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    // Try opening camera via V4L2 backend first, then fallback to index
    std::cout << _INFO_CONSOLE_TEXT << "Opening source video device: " << _LOG_CONSOLE_BOLD_TEXT 
              << m_source_video_device << _NORMAL_CONSOLE_TEXT_ << std::endl;
    m_video_capture.open(m_source_video_device, cv::CAP_V4L2);
    if (!m_video_capture.isOpened())
    {
        // Fallback: parse numeric index from /dev/videoN
        int cam_index = -1;
        if (m_source_video_device.rfind("/dev/video", 0) == 0)
        {
            try
            {
                cam_index = std::stoi(m_source_video_device.substr(std::string("/dev/video").size()));
            }
            catch (...) {}
        }

        if (cam_index >= 0)
        {
            std::cout << _LOG_CONSOLE_BOLD_TEXT << "Retry opening camera via index: " << cam_index << _NORMAL_CONSOLE_TEXT_ << std::endl;
            m_video_capture.open(cam_index, cv::CAP_V4L2);
        }

        if (!m_video_capture.isOpened())
        {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to open video device: " << m_source_video_device 
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return false;
        }
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Video capture initialized: " << _INFO_CONSOLE_TEXT 
              << m_source_video_device << _NORMAL_CONSOLE_TEXT_ << std::endl;

    // Initialize video writer for output device
    // Read one frame to stabilize capture properties in case camera doesn't expose caps yet
    {
        cv::Mat warmup;
        m_video_capture.read(warmup);
    }

    int width = static_cast<int>(m_video_capture.get(cv::CAP_PROP_FRAME_WIDTH));
    int height = static_cast<int>(m_video_capture.get(cv::CAP_PROP_FRAME_HEIGHT));
    double fps = m_video_capture.get(cv::CAP_PROP_FPS);
    if (width <= 0 || height <= 0)
    {
        width = 640; height = 480;
    }
    if (fps <= 0) fps = 30.0; // Default FPS if not available

    std::cout << _INFO_CONSOLE_TEXT << "Video properties: " << width << "x" << height 
              << " @ " << fps << " FPS" << _NORMAL_CONSOLE_TEXT_ << std::endl;

    // Use GStreamer pipeline for v4l2loopback output when writing to /dev/videoX
    bool writer_ok = false;
    if (m_output_video_device.rfind("/dev/video", 0) == 0)
    {
        std::ostringstream pipeline;
        pipeline << "appsrc ! videoconvert ! video/x-raw,format=BGR,width=" << width \
                 << ",height=" << height << ",framerate=" << static_cast<int>(fps) << "/1 ! " \
                 << "v4l2sink device=" << m_output_video_device << " sync=false";

        std::string pipe_str = pipeline.str();
        std::cout << _INFO_CONSOLE_TEXT << "Opening GStreamer pipeline writer: " << _LOG_CONSOLE_BOLD_TEXT 
                  << pipe_str << _NORMAL_CONSOLE_TEXT_ << std::endl;
        writer_ok = m_video_writer.open(pipe_str, cv::CAP_GSTREAMER, 0, fps, cv::Size(width, height), true);
    }

    if (!writer_ok)
    {
        // Fallback: try direct device or file writer (may not work with v4l2loopback)
        m_video_writer.open(m_output_video_device, cv::VideoWriter::fourcc('M','J','P','G'), 
                            fps, cv::Size(width, height));
        writer_ok = m_video_writer.isOpened();
    }

    if (!writer_ok)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to open video writer: " << m_output_video_device 
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Video writer initialized: " << _INFO_CONSOLE_TEXT 
              << m_output_video_device << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return true;
}

bool CYOLOGenericDetector::uninit()
{
    m_exit_thread = true;
    m_is_detection_active = false;

    if (m_video_capture.isOpened())
    {
        m_video_capture.release();
    }

    if (m_video_writer.isOpened())
    {
        m_video_writer.release();
    }

    m_ort_session.reset();
    m_session_options.reset();
    m_ort_env.reset();

    return true;
}

int CYOLOGenericDetector::run()
{
    cv::Mat frame;

    while (!m_exit_thread)
    {
        if (!m_video_capture.read(frame))
        {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to read frame" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        if (frame.empty())
        {
            continue;
        }

        if (m_is_detection_active)
        {
            processFrame(frame);
        }
        else
        {
            // Passthrough: write raw frame to output device so preview is available
            if (m_video_writer.isOpened())
            {
                m_video_writer.write(frame);
            }
        }
    }

    return 0;
}

void CYOLOGenericDetector::processFrame(cv::Mat& frame)
{
    try
    {
        cv::Size original_size = frame.size();
        std::vector<float> input_tensor_values(1 * 3 * INPUT_WIDTH * INPUT_HEIGHT);

        preprocessFrame(frame, input_tensor_values);

        auto memory_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        std::vector<int64_t> input_shape = {1, 3, INPUT_WIDTH, INPUT_HEIGHT};

        Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
            memory_info, input_tensor_values.data(), input_tensor_values.size(),
            input_shape.data(), input_shape.size());

        const char* input_names[] = {"images"};
        const char* output_names[] = {"output0"};

        auto output_tensors = m_ort_session->Run(Ort::RunOptions{nullptr}, input_names, &input_tensor, 1, output_names, 1);

        float* output_raw = output_tensors[0].GetTensorMutableData<float>();
        auto shape = output_tensors[0].GetTensorTypeAndShapeInfo().GetShape();

        postprocessOutput(output_raw, shape, frame, original_size);
        
        // Write processed frame to output device
        if (m_video_writer.isOpened())
        {
            m_video_writer.write(frame);
        }
    }
    catch (const Ort::Exception& e)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Inference error: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}

void CYOLOGenericDetector::preprocessFrame(const cv::Mat& frame, std::vector<float>& input_tensor_values)
{
    cv::Mat resized, float_img;
    cv::resize(frame, resized, cv::Size(INPUT_WIDTH, INPUT_HEIGHT));
    cv::cvtColor(resized, resized, cv::COLOR_BGR2RGB);
    resized.convertTo(float_img, CV_32FC3, 1.0 / 255.0);

    std::vector<cv::Mat> channels(3);
    for (int i = 0; i < 3; ++i)
    {
        channels[i] = cv::Mat(INPUT_HEIGHT, INPUT_WIDTH, CV_32FC1, input_tensor_values.data() + (i * INPUT_WIDTH * INPUT_HEIGHT));
    }
    cv::split(float_img, channels);
}

void CYOLOGenericDetector::postprocessOutput(float* output_raw, const std::vector<int64_t>& shape,
                                             cv::Mat& frame, const cv::Size& original_size)
{
    cv::Mat output_mat(shape[1], shape[2], CV_32FC1, output_raw);
    cv::Mat output_transposed = output_mat.t();

    std::vector<cv::Rect> boxes;
    std::vector<float> confidences;
    std::vector<int> class_ids;

    for (int i = 0; i < output_transposed.rows; ++i)
    {
        cv::Mat classes_scores = output_transposed.row(i).colRange(4, shape[1]);
        cv::Point class_id_point;
        double score;
        cv::minMaxLoc(classes_scores, nullptr, &score, nullptr, &class_id_point);

        if (score > CONF_THRESHOLD)
        {
            if (!m_allowed_class_indices.empty() && 
                m_allowed_class_indices.find(class_id_point.x) == m_allowed_class_indices.end())
            {
                continue;
            }

            float cx = output_transposed.at<float>(i, 0);
            float cy = output_transposed.at<float>(i, 1);
            float w = output_transposed.at<float>(i, 2);
            float h = output_transposed.at<float>(i, 3);

            int x = static_cast<int>((cx - 0.5 * w) * original_size.width / INPUT_WIDTH);
            int y = static_cast<int>((cy - 0.5 * h) * original_size.height / INPUT_HEIGHT);
            int width = static_cast<int>(w * original_size.width / INPUT_WIDTH);
            int height = static_cast<int>(h * original_size.height / INPUT_HEIGHT);

            boxes.push_back(cv::Rect(x, y, width, height));
            confidences.push_back(static_cast<float>(score));
            class_ids.push_back(class_id_point.x);
        }
    }

    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, confidences, CONF_THRESHOLD, NMS_THRESHOLD, indices);

    drawDetections(frame, boxes, confidences, class_ids, indices);
    sendDetectionResults(boxes, confidences, class_ids, indices, original_size);
}

void CYOLOGenericDetector::drawDetections(cv::Mat& frame, const std::vector<cv::Rect>& boxes,
                                         const std::vector<float>& confidences, const std::vector<int>& class_ids,
                                         const std::vector<int>& indices)
{
    for (int idx : indices)
    {
        cv::rectangle(frame, boxes[idx], cv::Scalar(0, 255, 0), 2);
        drawCornerTriangles(frame, boxes[idx], cv::Scalar(0, 255, 0));
        
        std::string label;
        if (class_ids[idx] < static_cast<int>(m_class_names.size()))
        {
            label = m_class_names[class_ids[idx]] + " " + std::to_string(static_cast<int>(confidences[idx] * 100)) + "%";
        }
        else
        {
            label = "ID:" + std::to_string(class_ids[idx]) + " " + std::to_string(static_cast<int>(confidences[idx] * 100)) + "%";
        }
        
        cv::putText(frame, label, cv::Point(boxes[idx].x, boxes[idx].y - 5), 
                   cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);
    }
}

void CYOLOGenericDetector::drawCornerTriangles(cv::Mat& frame, const cv::Rect& box, const cv::Scalar& color)
{
    // Triangle size relative to box size with sensible bounds
    const int s = std::max(6, std::min(std::min(box.width, box.height) / 8, 40));

    // Top-left
    std::vector<cv::Point> tl = {
        cv::Point(box.x, box.y),
        cv::Point(box.x + s, box.y),
        cv::Point(box.x, box.y + s)
    };
    cv::fillConvexPoly(frame, tl, color, cv::LINE_AA);

    // Top-right
    std::vector<cv::Point> tr = {
        cv::Point(box.x + box.width, box.y),
        cv::Point(box.x + box.width - s, box.y),
        cv::Point(box.x + box.width, box.y + s)
    };
    cv::fillConvexPoly(frame, tr, color, cv::LINE_AA);

    // Bottom-left
    std::vector<cv::Point> bl = {
        cv::Point(box.x, box.y + box.height),
        cv::Point(box.x + s, box.y + box.height),
        cv::Point(box.x, box.y + box.height - s)
    };
    cv::fillConvexPoly(frame, bl, color, cv::LINE_AA);

    // Bottom-right
    std::vector<cv::Point> br = {
        cv::Point(box.x + box.width, box.y + box.height),
        cv::Point(box.x + box.width - s, box.y + box.height),
        cv::Point(box.x + box.width, box.y + box.height - s)
    };
    cv::fillConvexPoly(frame, br, color, cv::LINE_AA);
}

void CYOLOGenericDetector::sendDetectionResults(const std::vector<cv::Rect>& boxes,
                                                const std::vector<float>& confidences,
                                                const std::vector<int>& class_ids,
                                                const std::vector<int>& indices,
                                                const cv::Size& frame_size)
{
    if (m_callback == nullptr || indices.empty())
    {
        return;
    }

    Json_de all_targets = Json_de::array();
    Json_de best_target = Json_de::object();
    float best_confidence = 0.0f;

    for (int idx : indices)
    {
        const cv::Rect& box = boxes[idx];
        float x = static_cast<float>(box.x + box.width / 2) / frame_size.width - 0.5f;
        float y = static_cast<float>(box.y + box.height / 2) / frame_size.height - 0.5f;
        float w = static_cast<float>(box.width) / frame_size.width;
        float h = static_cast<float>(box.height) / frame_size.height;

        Json_de target = Json_de::object();
        target["x"] = roundToPrecision(x, 3);
        target["y"] = roundToPrecision(y, 3);
        target["w"] = roundToPrecision(w, 3);
        target["h"] = roundToPrecision(h, 3);
        target["c"] = class_ids[idx];

        all_targets.push_back(target);

        if (confidences[idx] > best_confidence)
        {
            best_confidence = confidences[idx];
            best_target = Json_de::object();
            best_target["x"] = roundToPrecision(x, 3);
            best_target["y"] = roundToPrecision(y, 3);
            best_target["w"] = roundToPrecision(w, 3);
            best_target["h"] = roundToPrecision(h, 3);
        }
    }

    if (!all_targets.empty())
    {
        m_callback->onTrack(all_targets);
    }

    if (!best_target.empty())
    {
        m_callback->onBestObject(best_target);
    }
}

void CYOLOGenericDetector::detect()
{
    m_is_detection_active = true;
    
    if (m_callback != nullptr)
    {
        m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_DETECTED);
    }
}

void CYOLOGenericDetector::pause()
{
    m_is_detection_active = false;
    
    if (m_callback != nullptr)
    {
        m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_ENABLED);
    }
}

void CYOLOGenericDetector::stop()
{
    m_is_detection_active = false;
    m_exit_thread = true;
}

void CYOLOGenericDetector::loadAllowedClassIndices(const Json_de& json_array)
{
    m_allowed_class_indices.clear();

    if (!json_array.is_array())
    {
        return;
    }

    for (const auto& element : json_array)
    {
        if (element.is_number_integer())
        {
            m_allowed_class_indices.insert(element.get<size_t>());
        }
    }

    #ifdef DEBUG
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "Loaded " << m_allowed_class_indices.size() 
              << " allowed class indices" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}
