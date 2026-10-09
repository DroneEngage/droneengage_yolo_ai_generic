#include <iostream>
#include <algorithm>
#include <thread>
#include <chrono>
#include <sstream>
#include <numeric>
#include <fstream>
#include <vector>
#include <string>
#include "../../helpers/colors.hpp"
#include "../../helpers/helpers.hpp"
#include "../../de_common/de_databus/messages.hpp"
#include "yolo_generic_detector_base.hpp"
#include "../stability_detector.hpp"

using namespace de::yolo_generic;

CYOLOGenericDetectorBase::CYOLOGenericDetectorBase()
{
}

bool CYOLOGenericDetectorBase::init(const std::string& cam_path, const std::string& onnx_model_path,
                                    const std::string& virtual_device_path, std::vector<std::string>& classNames,
                                    CCallBack_YOLOGeneric* callback)
{
    m_source_video_device = cam_path;
    m_onnx_model_path = onnx_model_path;
    m_output_video_device = virtual_device_path;
    m_class_names = classNames;
    m_callback = callback;
    m_exit_thread = false;
    
    m_max_frames_without_detection = m_frames_to_skip_between_messages * 2;
    m_stability_window = std::max(5, m_frames_to_skip_between_messages / 10);

    // Initialize per-instance stability detector with default frame size.
    m_stability_detector.initializeHeatMap(640, 480);
    m_stability_detector.setFrameDimensions(640, 480);

#ifdef ONNX_RUNTIME_AVAILABLE
    std::cout << _INFO_CONSOLE_TEXT << "Initializing ONNX Runtime support for " << getModelName() << "... " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    if (!initONNXRuntime()) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize ONNX Runtime. YOLO detection will be disabled." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "ONNX Runtime initialized successfully for " << getModelName() << ". " << _NORMAL_CONSOLE_TEXT_ << std::endl;
#else
    std::cout << _INFO_CONSOLE_TEXT << "ONNX Runtime support not available. " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _INFO_CONSOLE_TEXT << "YOLO detection functionality is disabled. " << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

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

    // Configure camera for optimal performance: 640x480 @ 30 FPS
    m_video_capture.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M','J','P','G'));
    m_video_capture.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    m_video_capture.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    m_video_capture.set(cv::CAP_PROP_FPS, 30);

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

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Camera configured: " << _INFO_CONSOLE_TEXT 
              << width << "x" << height << " @ " << fps << " FPS" << _NORMAL_CONSOLE_TEXT_ << std::endl;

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

bool CYOLOGenericDetectorBase::uninit()
{
    m_exit_thread = true;
    m_is_detection_active = false;

#ifdef ONNX_RUNTIME_AVAILABLE
    cleanupONNXRuntime();
#endif

    if (m_video_capture.isOpened())
    {
        m_video_capture.release();
    }

    if (m_video_writer.isOpened())
    {
        m_video_writer.release();
    }

    return true;
}

int CYOLOGenericDetectorBase::run()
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
            m_track_process_counter++;
            if (m_track_process_counter >= m_frame_to_skip_between_track_process)
            {
                m_track_process_counter = 0;
                processFrame(frame);
            }
            else
            {
                if (m_video_writer.isOpened())
                {
                    m_video_writer.write(frame);
                }
            }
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

void CYOLOGenericDetectorBase::detect()
{
    m_is_detection_active = true;
    m_track_process_counter = 0;
    m_message_counter = 0;
    
    if (m_callback != nullptr)
    {
        m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_ENABLED);
    }
}

void CYOLOGenericDetectorBase::pause()
{
    std::cout << "pause" <<std::endl;
    m_is_detection_active = false;
    m_track_process_counter = 0;
    m_message_counter = 0;
    clearCameraOverlayShapes();

    if (m_callback != nullptr)
    {
        m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_DISABLED);
    }
}

void CYOLOGenericDetectorBase::stop()
{
    m_is_detection_active = false;
    m_exit_thread = true;
    clearCameraOverlayShapes();
}

void CYOLOGenericDetectorBase::setCameraDraw(const bool de_camera_draw)
{
    if (!de_camera_draw)
    {
        clearCameraOverlayShapes();
    }
    m_de_camera_draw = de_camera_draw;
}

void CYOLOGenericDetectorBase::clearCameraOverlayShapes()
{
    if (m_overlay_shapes_drawn && m_callback != nullptr)
    {
        m_callback->onCameraOverlayRemove();
    }
    m_overlay_shapes_drawn = false;
}

/**
 * Maps raw detections to the overlay payload consumed by the facade:
 * {x,y,w,h normalized [0..1], label, best}. The best entry is the highest
 * confidence detection, matching drawDetections().
 */
Json_de CYOLOGenericDetectorBase::buildOverlayDetections(const std::vector<Json_de>& detections) const
{
    Json_de overlay_detections = Json_de::array();

    const Json_de* best_detection = nullptr;
    float best_confidence = -1.0f;
    for (const auto& detection : detections)
    {
        if (detection.contains("confidence"))
        {
            const float conf = detection["confidence"].get<float>();
            if (conf > best_confidence)
            {
                best_confidence = conf;
                best_detection = &detection;
            }
        }
    }

    for (const auto& detection : detections)
    {
        if (!(detection.contains("x") && detection.contains("y") &&
              detection.contains("w") && detection.contains("h")))
        {
            continue;
        }

        Json_de overlay_detection = {
            {"x", detection["x"]},
            {"y", detection["y"]},
            {"w", detection["w"]},
            {"h", detection["h"]},
            {"best", (best_detection != nullptr && &detection == best_detection)}
        };

        if (detection.contains("class_name") && detection.contains("confidence"))
        {
            const std::string label = detection["class_name"].get<std::string>();
            const float confidence = detection["confidence"].get<float>();
            overlay_detection["label"] = label + " " + std::to_string(confidence).substr(0, 4);
        }

        overlay_detections.push_back(overlay_detection);
    }

    return overlay_detections;
}

void CYOLOGenericDetectorBase::loadAllowedClassIndices(const Json_de& json_array)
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

    m_stability_detector.loadAllowedClassIndices(json_array);
}

void CYOLOGenericDetectorBase::setAdvancedTrackingParameters(const int frames_to_skip_between_messages,
                                                             const int frame_to_skip_between_track_process)
{
    m_frames_to_skip_between_messages = frames_to_skip_between_messages <= 0 ? 1 : frames_to_skip_between_messages;
    m_frame_to_skip_between_track_process = frame_to_skip_between_track_process <= 0 ? 1 : frame_to_skip_between_track_process;
    
    m_stability_detector.setAdvancedTrackingParameters(
        m_frames_to_skip_between_messages,
        m_frame_to_skip_between_track_process);

    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "frames_to_skip_between_messages: " <<  _INFO_CONSOLE_TEXT << m_frames_to_skip_between_messages
              << _LOG_CONSOLE_BOLD_TEXT << ", frame_to_skip_between_track_process: " << _INFO_CONSOLE_TEXT
              << m_frame_to_skip_between_track_process << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void CYOLOGenericDetectorBase::processFrame(cv::Mat& frame)
{
    try
    {
        // Update stability detector frame dimensions when needed.
        if (m_frame_width != frame.cols || m_frame_height != frame.rows) {
            m_stability_detector.initializeHeatMap(frame.cols, frame.rows);
            m_frame_width = frame.cols;
            m_frame_height = frame.rows;
            m_stability_detector.setFrameDimensions(frame.cols, frame.rows);
        }

#ifdef ONNX_RUNTIME_AVAILABLE
        std::vector<Json_de> detections;
#endif
#ifdef ONNX_RUNTIME_AVAILABLE
        if (m_ort_session != nullptr)
        {
            // Preprocess frame for YOLO
            cv::Mat processed_frame = preprocessFrame(frame);

            cv::Mat float_img;
            processed_frame.convertTo(float_img, CV_32FC3, 1.0 / 255.0);

            std::vector<float> input_tensor_values(1 * 3 * m_input_height * m_input_width);
            std::vector<cv::Mat> channels(3);
            for (int i = 0; i < 3; ++i) {
                channels[i] = cv::Mat(m_input_height, m_input_width, CV_32FC1,
                                      input_tensor_values.data() + (i * m_input_height * m_input_width));
            }
            cv::split(float_img, channels);

            // Run inference (simplified version)
            const OrtApi* ort_api = OrtGetApiBase()->GetApi(ORT_API_VERSION);
            if (ort_api == nullptr) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to get ONNX Runtime API" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                return;
            }
            
            OrtMemoryInfo* memory_info;
            OrtStatus* status = ort_api->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &memory_info);
            if (status != nullptr) {
                ort_api->ReleaseStatus(status);
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create memory info" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                return;
            }
            
            OrtValue* input_tensor = nullptr;
            std::vector<int64_t> input_shape = {1, 3, m_input_height, m_input_width};
            status = ort_api->CreateTensorWithDataAsOrtValue(memory_info, input_tensor_values.data(), 
                                                         input_tensor_values.size() * sizeof(float), 
                                                         input_shape.data(), input_shape.size(), 
                                                         ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &input_tensor);
            
            ort_api->ReleaseMemoryInfo(memory_info);
            
            if (status != nullptr || input_tensor == nullptr) {
                ort_api->ReleaseStatus(status);
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create input tensor" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                return;
            }
            
            // Run inference
            OrtValue* output_tensors[1] = {nullptr};
            status = ort_api->Run(m_ort_session, nullptr, m_input_names.data(), &input_tensor, 1, 
                                  m_output_names.data(), 1, output_tensors);
            
            ort_api->ReleaseValue(input_tensor);
            
            if (status != nullptr) {
                ort_api->ReleaseStatus(status);
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to run inference" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                return;
            }
            
            // Post-process results using derived class implementation
            detections = postprocessOutput(output_tensors, 1, frame.cols, frame.rows);
            
            // Cleanup
            for (int i = 0; i < 1; ++i) {
                if (output_tensors[i] != nullptr) {
                    ort_api->ReleaseValue(output_tensors[i]);
                }
            }
            
            // Update candidate tracking every frame detection runs
            updateDetectionCandidates(detections);
            
            // Send detections via callback and draw on frame
            sendDetectionsCallback(detections);
            if (!m_de_camera_draw)
            {
                drawDetections(frame, detections);
            }
        }
        else
#endif
        {
            // No ONNX Runtime available - just pass through
        }
        
        // Write processed frame to output device
        if (m_video_writer.isOpened())
        {
            m_video_writer.write(frame);
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Frame processing error: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}

void CYOLOGenericDetectorBase::drawDetections(cv::Mat& frame, const std::vector<Json_de>& detections)
{
    const Json_de* best_detection = nullptr;
    float best_confidence = -1.0f;
    
    for (const auto& detection : detections) {
        if (detection.contains("confidence")) {
            float conf = detection["confidence"].get<float>();
            if (conf > best_confidence) {
                best_confidence = conf;
                best_detection = &detection;
            }
        }
    }
    
    for (const auto& detection : detections) {
        if (detection.contains("x") && detection.contains("y") && 
            detection.contains("w") && detection.contains("h")) {
            int x = 0;
            int y = 0;
            int w = 0;
            int h = 0;

            if (detection.contains("px") && detection.contains("py") &&
                detection.contains("pw") && detection.contains("ph"))
            {
                x = detection["px"].get<int>();
                y = detection["py"].get<int>();
                w = detection["pw"].get<int>();
                h = detection["ph"].get<int>();
            }
            else
            {
                const float nx = detection["x"].get<float>();
                const float ny = detection["y"].get<float>();
                const float nw = detection["w"].get<float>();
                const float nh = detection["h"].get<float>();

                x = static_cast<int>(nx * static_cast<float>(frame.cols));
                y = static_cast<int>(ny * static_cast<float>(frame.rows));
                w = static_cast<int>(nw * static_cast<float>(frame.cols));
                h = static_cast<int>(nh * static_cast<float>(frame.rows));
            }
            
            bool is_best = (best_detection != nullptr && &detection == best_detection);
            cv::Scalar color = is_best ? cv::Scalar(255, 255, 0) : cv::Scalar(0, 255, 0);
            int thickness = is_best ? 3 : 2;
            
            cv::rectangle(frame, cv::Point(x, y), cv::Point(x + w, y + h), color, thickness);
            
            if (detection.contains("class_name")) {
                std::string label = detection["class_name"];
                float confidence = detection["confidence"];
                std::string text = label + " " + std::to_string(confidence).substr(0, 4);
                cv::putText(frame, text, cv::Point(x, y - 10), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
            }
        }
    }
}

void CYOLOGenericDetectorBase::updateDetectionCandidates(const std::vector<Json_de>& detections)
{
    m_stability_detector.updateDetectionCandidates(detections);
}

Json_de CYOLOGenericDetectorBase::getBestStableCandidate() const
{
    return m_stability_detector.getBestStableCandidate();
}

void CYOLOGenericDetectorBase::sendDetectionsCallback(const std::vector<Json_de>& detections)
{
    if (m_callback != nullptr) {
        m_message_counter++;
        if (m_message_counter >= m_frames_to_skip_between_messages)
        {
            m_message_counter = 0;
            const bool object_found = !detections.empty();
            if (object_found) {
                m_callback->onTrack(detections);
            }

            if (object_found) {
                    m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_DETECTED);
#ifdef DDEBUG
                    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Object Detected." << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
                } else {
                    m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_LOST);
#ifdef DDEBUG
                    std::cout << _INFO_CONSOLE_BOLD_TEXT << "No Object Found." << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
                }
                m_object_found = object_found;
            
            Json_de best_stable = getBestStableCandidate();
            if (!best_stable.empty())
            {
                m_callback->onBestObject(best_stable);
            }

            if (m_de_camera_draw)
            {
                // Detection boxes are drawn by de_camera's overlay library on
                // the streamed frame instead of painting them on the output
                // frame. Sent on the messaging cadence; every update is a
                // full SET_SHAPE batch so de_camera recovers the shapes after
                // a restart or a CLEAR.
                if (object_found)
                {
                    m_callback->onCameraOverlayDetections(buildOverlayDetections(detections));
                    m_overlay_shapes_drawn = true;
                }
                else
                {
                    clearCameraOverlayShapes();
                }
            }
        }
    }
}

#ifdef ONNX_RUNTIME_AVAILABLE
bool CYOLOGenericDetectorBase::initONNXRuntime()
{
    std::cout << _INFO_CONSOLE_TEXT << "Getting ONNX Runtime API..." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    // Get the API
    const OrtApi* ort_api = OrtGetApiBase()->GetApi(ORT_API_VERSION);
    if (ort_api == nullptr) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to get ONNX Runtime API" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    
    // Add this (requires #include <vector> <string>)
    char** providers = nullptr;
    int num_providers = 0;
    OrtStatus* provider_status = ort_api->GetAvailableProviders(&providers, &num_providers);
    if (!provider_status && providers != nullptr) {
        std::cout << "Available providers: ";
        for (int i = 0; i < num_providers; ++i) {
            std::cout << providers[i] << " ";
        }
        std::cout << std::endl;
        // Don't forget to free the memory
        ort_api->ReleaseAvailableProviders(providers, num_providers);
    }
    
    std::cout << _INFO_CONSOLE_TEXT << "Creating ONNX environment..." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    OrtStatus* status = ort_api->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "YOLO_Generic", &m_ort_env);
    if (status != nullptr) {
        ort_api->ReleaseStatus(status);
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create ONNX Runtime environment" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    
    std::cout << _INFO_CONSOLE_TEXT << "Creating session options..." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    status = ort_api->CreateSessionOptions(&m_session_options);
    if (status != nullptr) {
        ort_api->ReleaseStatus(status);
        ort_api->ReleaseEnv(m_ort_env);
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create session options" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    
    // Set session options
    status = ort_api->SetSessionGraphOptimizationLevel(m_session_options, ORT_ENABLE_BASIC);
    if (status != nullptr) {
        ort_api->ReleaseStatus(status);
        ort_api->ReleaseSessionOptions(m_session_options);
        ort_api->ReleaseEnv(m_ort_env);
        return false;
    }
    
    // Try to enable CUDA Execution Provider
#ifdef USE_ONNX_GPU
    OrtCUDAProviderOptions cuda_options = {};
    cuda_options.device_id = 0;  // Use primary NVIDIA GPU (change if multi-GPU).
    cuda_options.cudnn_conv_algo_search = OrtCudnnConvAlgoSearchExhaustive;  // Optional: Exhaustive search for fastest conv algo on NVIDIA hardware.
    // cuda_options.gpu_mem_limit = SIZE_MAX;  // Optional: Use all available GPU memory for large models/batches.
    // cuda_options.arena_extend_strategy = 0;  // Optional: Conservative memory growth for stability.

    status = ort_api->SessionOptionsAppendExecutionProvider_CUDA(m_session_options, &cuda_options);
    if (status != nullptr) {
        const char* msg = ort_api->GetErrorMessage(status);
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to enable CUDA provider: " << msg << _NORMAL_CONSOLE_TEXT_ << std::endl;
        ort_api->ReleaseStatus(status);
        std::cout << _INFO_CONSOLE_TEXT << "Falling back to CPU" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    } else {
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "CUDA Execution Provider enabled for NVIDIA efficiency" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
#else
    std::cout << _INFO_CONSOLE_TEXT << "Using CPU-only ONNX Runtime (GPU support disabled)" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
    
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Loading model: " <<  _INFO_CONSOLE_TEXT << m_onnx_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    // Check if model file exists
    std::ifstream model_file(m_onnx_model_path);
    if (!model_file.good()) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Model file not found: " << m_onnx_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    model_file.close();
    
    // Create session
    status = ort_api->CreateSession(m_ort_env, m_onnx_model_path.c_str(), m_session_options, &m_ort_session);
    if (status != nullptr) {
        ort_api->ReleaseStatus(status);
        ort_api->ReleaseSessionOptions(m_session_options);
        ort_api->ReleaseEnv(m_ort_env);
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create ONNX session from model: " << m_onnx_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Model loaded successfully!" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    // Get input/output info
    OrtAllocator* allocator;
    status = ort_api->GetAllocatorWithDefaultOptions(&allocator);
    if (status != nullptr) {
        ort_api->ReleaseStatus(status);
        ort_api->ReleaseSession(m_ort_session);
        ort_api->ReleaseSessionOptions(m_session_options);
        ort_api->ReleaseEnv(m_ort_env);
        return false;
    }

    (void)allocator;

    m_input_names.clear();
    m_output_names.clear();
    m_input_names.push_back("images");
    m_output_names.push_back("output0");

    m_input_shapes.clear();
    m_output_shapes.clear();
    m_input_shapes.push_back({1, 3, m_input_height, m_input_width});
    m_output_shapes.push_back(getOutputShape());

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "ONNX Runtime session created successfully" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Input: images [1x3x" <<  _INFO_CONSOLE_TEXT << m_input_height << "x" << m_input_width << "]" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    auto output_shape = getOutputShape();
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Output: output0 [";
    for (size_t i = 0; i < output_shape.size(); ++i) {
        std::cout << output_shape[i];
        if (i < output_shape.size() - 1) std::cout << "x";
    }
    std::cout << "] (" << getModelName() << " format)" << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return true;
}

void CYOLOGenericDetectorBase::cleanupONNXRuntime()
{
    const OrtApi* ort_api = OrtGetApiBase()->GetApi(ORT_API_VERSION);
    
    if (m_ort_session != nullptr && ort_api != nullptr) {
        ort_api->ReleaseSession(m_ort_session);
        m_ort_session = nullptr;
    }
    
    if (m_session_options != nullptr && ort_api != nullptr) {
        ort_api->ReleaseSessionOptions(m_session_options);
        m_session_options = nullptr;
    }
    
    if (m_ort_env != nullptr && ort_api != nullptr) {
        ort_api->ReleaseEnv(m_ort_env);
        m_ort_env = nullptr;
    }
    
    // Clean up input/output names
    if (ort_api != nullptr) {
        OrtAllocator* allocator;
        if (ort_api->GetAllocatorWithDefaultOptions(&allocator) == nullptr) {
            // Note: Names are allocated with the allocator and should be freed
            // but the Free function might not be available in all versions
            // For now, we'll just clear the vectors without freeing
            m_input_names.clear();
            m_output_names.clear();
        }
    }
    
    m_input_shapes.clear();
    m_output_shapes.clear();
}

cv::Mat CYOLOGenericDetectorBase::preprocessFrame(const cv::Mat& frame)
{
    cv::Mat resized_frame;
    cv::resize(frame, resized_frame, cv::Size(m_input_width, m_input_height));
    
    // Convert BGR to RGB
    cv::Mat rgb_frame;
    cv::cvtColor(resized_frame, rgb_frame, cv::COLOR_BGR2RGB);
    
    return rgb_frame;
}

std::vector<int> CYOLOGenericDetectorBase::nmsBoxes(const std::vector<cv::Rect>& boxes, const std::vector<float>& scores, float nms_threshold)
{
    std::vector<int> indices(boxes.size());
    std::iota(indices.begin(), indices.end(), 0);
    
    // Sort by scores in descending order
    std::sort(indices.begin(), indices.end(), [&scores](int i1, int i2) {
        return scores[i1] > scores[i2];
    });
    
    std::vector<bool> suppressed(boxes.size(), false);
    std::vector<int> keep;
    
    for (size_t i = 0; i < indices.size(); i++) {
        int idx = indices[i];
        if (suppressed[idx]) continue;
        
        keep.push_back(idx);
        
        for (size_t j = i + 1; j < indices.size(); j++) {
            int idx2 = indices[j];
            if (suppressed[idx2]) continue;
            
            // Calculate IoU
            cv::Rect intersection = boxes[idx] & boxes[idx2];
            float intersection_area = intersection.area();
            float union_area = boxes[idx].area() + boxes[idx2].area() - intersection_area;
            
            if (union_area > 0) {
                float iou = intersection_area / union_area;
                if (iou > nms_threshold) {
                    suppressed[idx2] = true;
                }
            }
        }
    }
    
    return keep;
}
#endif

void CYOLOGenericDetectorBase::initializeHeatMap(int frame_width, int frame_height)
{
    // Initialize heat grid
    m_heat_grid.resize(m_heat_grid_size);
    for (int i = 0; i < m_heat_grid_size; i++) {
        m_heat_grid[i].resize(m_heat_grid_size);
    }
    
    // Define center region (central 50% of frame)
    int center_x = frame_width / 4;
    int center_y = frame_height / 4;
    int center_w = frame_width / 2;
    int center_h = frame_height / 2;
    m_center_region = cv::Rect(center_x, center_y, center_w, center_h);
    
    // Initialize heat map visualization
    m_heat_map = cv::Mat::zeros(frame_height, frame_width, CV_32F);
}

void CYOLOGenericDetectorBase::updateHeatMap(const std::vector<Json_de>& detections)
{
    // Decay existing heat
    for (auto& row : m_heat_grid) {
        for (auto& cell : row) {
            cell.heat_value *= m_heat_decay_rate;
        }
    }
    
    // Update heat based on current detections
    for (const auto& detection : detections) {
        if (!detection.contains("x") || !detection.contains("y") || 
            !detection.contains("w") || !detection.contains("h")) continue;
        
        int x = detection["x"].get<int>();
        int y = detection["y"].get<int>();
        int w = detection["w"].get<int>();
        int h = detection["h"].get<int>();
        
        cv::Point center(x + w/2, y + h/2);
        
        // Map to grid coordinates
        int grid_x = (center.x * m_heat_grid_size) / 640;  // Assuming 640x480 base
        int grid_y = (center.y * m_heat_grid_size) / 480;
        
        grid_x = std::max(0, std::min(m_heat_grid_size - 1, grid_x));
        grid_y = std::max(0, std::min(m_heat_grid_size - 1, grid_y));
        
        // Update heat cell
        m_heat_grid[grid_y][grid_x].heat_value += 1.0f;
        m_heat_grid[grid_y][grid_x].frame_count++;
        m_heat_grid[grid_y][grid_x].last_position = cv::Point2f(center.x, center.y);
    }
}

float CYOLOGenericDetectorBase::calculatePositionScore(const cv::Rect& bbox) const
{
    cv::Point center(bbox.x + bbox.width/2, bbox.y + bbox.height/2);
    
    // Check if object is in center region
    bool in_center = m_center_region.contains(center);
    float center_bonus = in_center ? m_center_preference_weight : 0.0f;
    
    // Get heat at this position
    int grid_x = (center.x * m_heat_grid_size) / 640;
    int grid_y = (center.y * m_heat_grid_size) / 480;
    
    grid_x = std::max(0, std::min(m_heat_grid_size - 1, grid_x));
    grid_y = std::max(0, std::min(m_heat_grid_size - 1, grid_y));
    
    float heat_score = m_heat_grid[grid_y][grid_x].heat_value / 10.0f;  // Normalize
    heat_score = std::min(1.0f, heat_score);
    
    return center_bonus + heat_score * 0.2f;  // Heat contributes 20% to position score
}
