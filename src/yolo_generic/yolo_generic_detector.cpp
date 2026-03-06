#include <iostream>
#include <algorithm>
#include <thread>
#include <chrono>
#include <sstream>
#include <numeric>
#include <fstream>
#include <vector>
#include <string>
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

#ifdef ONNX_RUNTIME_AVAILABLE
    std::cout << _INFO_CONSOLE_TEXT << "Initializing ONNX Runtime support... " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    if (!initONNXRuntime()) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize ONNX Runtime. YOLO detection will be disabled." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "ONNX Runtime initialized successfully. " << _NORMAL_CONSOLE_TEXT_ << std::endl;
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

bool CYOLOGenericDetector::uninit()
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

void CYOLOGenericDetector::processFrame(cv::Mat& frame)
{
    try
    {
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
            
            // Post-process results
            detections = postprocessOutput(output_tensors, 1, frame.cols, frame.rows);
            
            // Cleanup
            for (int i = 0; i < 1; ++i) {
                if (output_tensors[i] != nullptr) {
                    ort_api->ReleaseValue(output_tensors[i]);
                }
            }
            
            // Send detections via callback
            if (!detections.empty() && m_callback != nullptr) {
                m_message_counter++;
                if (m_message_counter >= m_frames_to_skip_between_messages)
                {
                    m_message_counter = 0;
                    m_callback->onTrack(detections);
                    const auto best_it = std::max_element(detections.begin(), detections.end(),
                        [](const Json_de& lhs, const Json_de& rhs)
                        {
                            const float lconf = lhs.contains("confidence") ? lhs["confidence"].get<float>() : 0.0f;
                            const float rconf = rhs.contains("confidence") ? rhs["confidence"].get<float>() : 0.0f;
                            return lconf < rconf;
                        });

                    if (best_it != detections.end())
                    {
                        m_callback->onBestObject(*best_it);
                    }
                }
            }
            
            // Draw detections on frame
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
                    
                    cv::rectangle(frame, cv::Point(x, y), cv::Point(x + w, y + h), cv::Scalar(0, 255, 0), 2);
                    
                    if (detection.contains("class_name")) {
                        std::string label = detection["class_name"];
                        float confidence = detection["confidence"];
                        std::string text = label + " " + std::to_string(confidence).substr(0, 4);
                        cv::putText(frame, text, cv::Point(x, y - 10), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
                    }
                }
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






void CYOLOGenericDetector::detect()
{
    m_is_detection_active = true;
    m_track_process_counter = 0;
    m_message_counter = 0;
    
    if (m_callback != nullptr)
    {
        m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_DETECTED);
    }
}

void CYOLOGenericDetector::pause()
{
    m_is_detection_active = false;
    m_track_process_counter = 0;
    m_message_counter = 0;
    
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

void CYOLOGenericDetector::setAdvancedTrackingParameters(const int frames_to_skip_between_messages,
                                                         const int frame_to_skip_between_track_process)
{
    m_frames_to_skip_between_messages = frames_to_skip_between_messages <= 0 ? 1 : frames_to_skip_between_messages;
    m_frame_to_skip_between_track_process = frame_to_skip_between_track_process <= 0 ? 1 : frame_to_skip_between_track_process;

    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "frames_to_skip_between_messages: " <<  _INFO_CONSOLE_TEXT << m_frames_to_skip_between_messages
              << _LOG_CONSOLE_BOLD_TEXT << ", frame_to_skip_between_track_process: " << _INFO_CONSOLE_TEXT
              << m_frame_to_skip_between_track_process << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

#ifdef ONNX_RUNTIME_AVAILABLE
bool CYOLOGenericDetector::initONNXRuntime()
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
    m_output_shapes.push_back({1, 84, 8400});

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "ONNX Runtime session created successfully" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Input: images [1x3x" <<  _INFO_CONSOLE_TEXT << m_input_height << "x" << m_input_width << "]" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Output: output0 [1x84x8400]" << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return true;
}

void CYOLOGenericDetector::cleanupONNXRuntime()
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

cv::Mat CYOLOGenericDetector::preprocessFrame(const cv::Mat& frame)
{
    cv::Mat resized_frame;
    cv::resize(frame, resized_frame, cv::Size(m_input_width, m_input_height));
    
    // Convert BGR to RGB
    cv::Mat rgb_frame;
    cv::cvtColor(resized_frame, rgb_frame, cv::COLOR_BGR2RGB);
    
    return rgb_frame;
}

std::vector<Json_de> CYOLOGenericDetector::postprocessOutput(OrtValue** outputs, int output_count, int original_width, int original_height)
{
    std::vector<Json_de> detections;
    
    const OrtApi* ort_api = OrtGetApiBase()->GetApi(ORT_API_VERSION);
    if (ort_api == nullptr) {
        return detections;
    }
    
    if (output_count == 0 || outputs[0] == nullptr) {
        return detections;
    }
    
    // Get output data
    float* output_data = nullptr;
    OrtStatus* status = ort_api->GetTensorMutableData(outputs[0], (void**)&output_data);
    if (status != nullptr || output_data == nullptr) {
        ort_api->ReleaseStatus(status);
        return detections;
    }
    
    // Get output shape
    OrtTensorTypeAndShapeInfo* tensor_info;
    status = ort_api->GetTensorTypeAndShape(outputs[0], &tensor_info);
    if (status != nullptr) {
        ort_api->ReleaseStatus(status);
        return detections;
    }
    
    size_t num_dims;
    status = ort_api->GetDimensionsCount(tensor_info, &num_dims);
    if (status != nullptr) {
        ort_api->ReleaseTensorTypeAndShapeInfo(tensor_info);
        ort_api->ReleaseStatus(status);
        return detections;
    }
    
    std::vector<int64_t> output_shape(num_dims);
    status = ort_api->GetDimensions(tensor_info, output_shape.data(), num_dims);
    if (status != nullptr) {
        ort_api->ReleaseTensorTypeAndShapeInfo(tensor_info);
        ort_api->ReleaseStatus(status);
        return detections;
    }
    
    ort_api->ReleaseTensorTypeAndShapeInfo(tensor_info);
    
    // Parse YOLO output (expected YOLOv8 format: [1, 84, 8400])
    if (output_shape.size() >= 3) {
        const int rows = static_cast<int>(output_shape[1]);
        const int cols = static_cast<int>(output_shape[2]);
        if (rows < 5 || cols <= 0) {
            return detections;
        }

        cv::Mat output_mat(rows, cols, CV_32FC1, output_data);
        cv::Mat output_transposed = output_mat.t();

        std::vector<cv::Rect> boxes;
        std::vector<float> scores;
        std::vector<int> class_ids;

        for (int i = 0; i < output_transposed.rows; ++i) {
            cv::Mat classes_scores = output_transposed.row(i).colRange(4, rows);
            cv::Point class_id_point;
            double score;
            cv::minMaxLoc(classes_scores, nullptr, &score, nullptr, &class_id_point);

            if (score < m_confidence_threshold) continue;
            const int best_class = class_id_point.x;
            if (!m_allowed_class_indices.empty() && (m_allowed_class_indices.count(best_class) == 0)) continue;

            const float cx = output_transposed.at<float>(i, 0);
            const float cy = output_transposed.at<float>(i, 1);
            const float w  = output_transposed.at<float>(i, 2);
            const float h  = output_transposed.at<float>(i, 3);

            int x = static_cast<int>((cx - 0.5f * w) * original_width / static_cast<float>(m_input_width));
            int y = static_cast<int>((cy - 0.5f * h) * original_height / static_cast<float>(m_input_height));
            int width = static_cast<int>(w * original_width / static_cast<float>(m_input_width));
            int height = static_cast<int>(h * original_height / static_cast<float>(m_input_height));

            x = std::max(0, std::min(x, original_width - 1));
            y = std::max(0, std::min(y, original_height - 1));
            if (x + width >= original_width) width = original_width - x - 1;
            if (y + height >= original_height) height = original_height - y - 1;
            if (width <= 1 || height <= 1) continue;

            boxes.push_back(cv::Rect(x, y, width, height));
            scores.push_back(static_cast<float>(score));
            class_ids.push_back(best_class);
        }
        
        // Apply Non-Maximum Suppression
        std::vector<int> indices = nmsBoxes(boxes, scores, m_nms_threshold);
        
        // Create detection JSON objects
        for (int idx : indices) {
            Json_de detection;
            const float nx = static_cast<float>(boxes[idx].x) / static_cast<float>(original_width);
            const float ny = static_cast<float>(boxes[idx].y) / static_cast<float>(original_height);
            const float nw = static_cast<float>(boxes[idx].width) / static_cast<float>(original_width);
            const float nh = static_cast<float>(boxes[idx].height) / static_cast<float>(original_height);

            detection["x"] = nx;
            detection["y"] = ny;
            detection["w"] = nw;
            detection["h"] = nh;
            detection["px"] = boxes[idx].x;
            detection["py"] = boxes[idx].y;
            detection["pw"] = boxes[idx].width;
            detection["ph"] = boxes[idx].height;
            detection["confidence"] = scores[idx];
            detection["class_id"] = class_ids[idx];
            
            if (static_cast<size_t>(class_ids[idx]) < m_class_names.size()) {
                detection["class_name"] = m_class_names[class_ids[idx]];
            } else {
                detection["class_name"] = "unknown";
            }
            
            detections.push_back(detection);
        }
    }
    
    return detections;
}

std::vector<int> CYOLOGenericDetector::nmsBoxes(const std::vector<cv::Rect>& boxes, const std::vector<float>& scores, float nms_threshold)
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
