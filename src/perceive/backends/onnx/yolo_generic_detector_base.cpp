#include <iostream>
#include <algorithm>
#include <thread>
#include <chrono>
#include <sstream>
#include <numeric>
#include <fstream>
#include <vector>
#include <string>
#include "../../../helpers/colors.hpp"
#include "../../../de_common/helpers/helpers.hpp"
#include "../../../de_common/de_databus/messages.hpp"
#include "yolo_generic_detector_base.hpp"
#include "onnx_runtime_loader.hpp"

using namespace de::yolo_generic;

CYOLOGenericDetectorBase::CYOLOGenericDetectorBase()
{
}

bool CYOLOGenericDetectorBase::initModel(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink)
{
    m_config = config;
    m_sink = sink;
    m_source_video_device = config.source_video_device;
    m_onnx_model_path = config.model_path;
    m_output_video_device = config.output_video_device;
    m_class_names = config.class_names;
    m_frame_stride = config.frame_stride <= 0 ? 1 : config.frame_stride;
    m_overlay_frames_between_updates = config.overlay_frames_between_updates <= 0 ? 1 : config.overlay_frames_between_updates;
    m_de_camera_draw = config.de_camera_draw;
    m_source_is_frame_bus = !config.frame_bus_socket.empty();
    m_exit_thread = false;
    m_is_detection_active = false;
    m_object_found = false;
    m_overlay_shapes_drawn = false;
    m_track_process_counter = 0;
    m_overlay_counter = 0;

    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "frame_to_skip_between_track_process: " << _INFO_CONSOLE_TEXT << m_frame_stride
              << _LOG_CONSOLE_BOLD_TEXT << ", overlay_frames_between_updates: " << _INFO_CONSOLE_TEXT
              << m_overlay_frames_between_updates << _NORMAL_CONSOLE_TEXT_ << std::endl;

#ifdef ONNX_RUNTIME_AVAILABLE
    cleanupONNXRuntime();   // re-init releases a previous session
    std::cout << _INFO_CONSOLE_TEXT << "Initializing ONNX Runtime support for " << getModelName() << "... " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    if (!initONNXRuntime()) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize ONNX Runtime. YOLO detection will be disabled." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "ONNX Runtime initialized successfully for " << getModelName() << ". " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true;
#else
    std::cout << _INFO_CONSOLE_TEXT << "ONNX Runtime support not available. " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _INFO_CONSOLE_TEXT << "YOLO detection functionality is disabled. " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return false;
#endif
}

bool CYOLOGenericDetectorBase::init(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink)
{
    if (!initModel(config, sink))
    {
        return false;
    }

#ifdef DE_ANDROID
    // The frame bus replaces V4L2 on Android: the app camera service owns a
    // shared-memory ring behind a Unix socket. A failed connect is not fatal
    // - the bus comes up with the unit and ordering is not guaranteed, so
    // the capture loop keeps retrying, the same way a late v4l2loopback
    // device would be picked up by the read retry on Linux.
    std::cout << _INFO_CONSOLE_TEXT << "Connecting to frame bus: " << _LOG_CONSOLE_BOLD_TEXT
              << config.frame_bus_socket << _NORMAL_CONSOLE_TEXT_ << std::endl;
    if (!m_frame_bus_client.connect(config.frame_bus_socket))
    {
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "frame bus not reachable yet - capture loop will retry"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    else
    {
        m_frame_bus_seq = 0;
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "frame bus connected: " << _INFO_CONSOLE_TEXT
                  << config.frame_bus_socket << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    // No output device exists on Android: the passthrough/annotated preview
    // has no v4l2loopback sink, so the writer stays closed and run() keeps
    // only the observation path.
    return true;
#else
    if (m_source_is_frame_bus)
    {
        // CA-0066: a de_capture channel socket replaces V4L2 - the same
        // contract Android gets: a failed connect is not fatal, the bus
        // may come up after the module and read() reconnects. The
        // annotated/passthrough writer stays closed on the bus path.
        std::cout << _INFO_CONSOLE_TEXT << "Connecting to frame bus channel: " << _LOG_CONSOLE_BOLD_TEXT
                  << config.frame_bus_socket << _NORMAL_CONSOLE_TEXT_ << std::endl;
        if (!m_frame_bus_capture.open(config.frame_bus_socket, 0, 0))
        {
            std::cout << _LOG_CONSOLE_BOLD_TEXT << "frame bus not reachable yet - capture loop will retry"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
        return true;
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
#endif
}

bool CYOLOGenericDetectorBase::uninit()
{
    m_exit_thread = true;
    m_is_detection_active = false;

#ifdef ONNX_RUNTIME_AVAILABLE
    cleanupONNXRuntime();
#endif

#ifdef DE_ANDROID
    m_frame_bus_client.close();
#else
    m_frame_bus_capture.close();
    if (m_video_capture.isOpened())
    {
        m_video_capture.release();
    }

    if (m_video_writer.isOpened())
    {
        m_video_writer.release();
    }
#endif

    return true;
}

int CYOLOGenericDetectorBase::run()
{
    cv::Mat frame;

    while (!m_exit_thread)
    {
        uint64_t tm_capture = 0;
        if (!captureFrame(frame, tm_capture))
        {
            continue;
        }

        if (m_is_detection_active)
        {
            m_track_process_counter++;
            if (m_track_process_counter >= m_frame_stride)
            {
                m_track_process_counter = 0;
                processFrame(frame, tm_capture);
            }
            else
            {
#ifndef DE_ANDROID
                if (m_video_writer.isOpened())
                {
                    m_video_writer.write(frame);
                }
#endif
            }
        }
        else
        {
            // Passthrough: write raw frame to output device so preview is
            // available. Android has no output device - nothing to do.
#ifndef DE_ANDROID
            if (m_video_writer.isOpened())
            {
                m_video_writer.write(frame);
            }
#endif
        }
    }

    return 0;
}

#ifdef DE_ANDROID
/**
 * Android frame input: the newest slot of the frame-bus ring instead of a
 * V4L2 read. Mirrors the Linux read semantics for the caller: one fresh
 * frame per true, a slept false otherwise. The client is polled, never
 * blocked on, so stop() exits promptly. A producer that went away leaves
 * the client closed; the next call reconnects, like a re-created loopback
 * device.
 */
bool CYOLOGenericDetectorBase::captureFrame(cv::Mat& frame, uint64_t& tm_capture)
{
    if (!m_frame_bus_client.connected())
    {
        if (!m_frame_bus_client.reconnect())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            return false;
        }
        m_frame_bus_seq = 0;
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "frame bus connected"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    de::framebus::FrameView view;
    if (!m_frame_bus_client.latest(view))
    {
        if (m_frame_bus_client.producerGone())
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "frame bus producer gone - reconnecting"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            m_frame_bus_client.close();
            return false;
        }
        // no committed frame yet, or a slot stayed torn past the retry budget
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
        return false;
    }

    if (view.seq == m_frame_bus_seq || view.payload_len == 0)
    {
        // same slot still newest, or an over-capacity frame the producer
        // committed empty (the seq gap already counts it as dropped)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        return false;
    }
    m_frame_bus_seq = view.seq;

    frame = busFrameToMat(view);
    if (frame.empty())
    {
        return false;
    }

    tm_capture = view.tm_capture != 0
               ? view.tm_capture
               : get_time_usec_monotonic();
    return true;
}

/** Ring-slot payload -> BGR frame for the shared inference path. */
cv::Mat CYOLOGenericDetectorBase::busFrameToMat(const de::framebus::FrameView& view)
{
    if (view.header == nullptr || view.payload == nullptr)
    {
        return cv::Mat();
    }

    const int width  = static_cast<int>(view.header->width);
    const int height = static_cast<int>(view.header->height);
    const int stride = static_cast<int>(view.header->stride);
    if (width <= 0 || height <= 0 || stride < width)
    {
        return cv::Mat();
    }

    switch (view.header->format)
    {
        case de::framebus::FRAME_FORMAT_NV21:
        {
            // Y plane (stride x height) then interleaved VU (stride x height/2)
            const cv::Mat yuv(height + height / 2, stride, CV_8UC1,
                              const_cast<uint8_t*>(view.payload));
            cv::Mat bgr;
            cv::cvtColor(yuv, bgr, cv::COLOR_YUV2BGR_NV21);
            return stride == width
                   ? bgr
                   : bgr(cv::Rect(0, 0, width, height)).clone();
        }
        case de::framebus::FRAME_FORMAT_YV12:
        {
            const cv::Mat yuv(height + height / 2, stride, CV_8UC1,
                              const_cast<uint8_t*>(view.payload));
            cv::Mat bgr;
            cv::cvtColor(yuv, bgr, cv::COLOR_YUV2BGR_YV12);
            return stride == width
                   ? bgr
                   : bgr(cv::Rect(0, 0, width, height)).clone();
        }
        case de::framebus::FRAME_FORMAT_GRAY8:
        {
            const cv::Mat gray(height, stride, CV_8UC1,
                               const_cast<uint8_t*>(view.payload));
            cv::Mat bgr;
            cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
            return stride == width
                   ? bgr
                   : bgr(cv::Rect(0, 0, width, height)).clone();
        }
        case de::framebus::FRAME_FORMAT_RGBA8888:
        {
            const cv::Mat rgba(height, stride / 4, CV_8UC4,
                               const_cast<uint8_t*>(view.payload));
            cv::Mat bgr;
            cv::cvtColor(rgba, bgr, cv::COLOR_RGBA2BGR);
            return bgr;
        }
        default:
            return cv::Mat();
    }
}
#else
/** Linux frame input: a de_capture channel read when source=framebus,
 *  a V4L2 read otherwise. */
bool CYOLOGenericDetectorBase::captureFrame(cv::Mat& frame, uint64_t& tm_capture)
{
    if (m_source_is_frame_bus)
    {
        // read() waits on the ring's write_seq futex word and reconnects
        // when the manager closes the socket - false is one failed
        // read, the same shape an empty V4L2 read gives the loop.
        return m_frame_bus_capture.read(frame, tm_capture);
    }

    if (!m_video_capture.read(frame))
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to read frame" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return false;
    }

    if (frame.empty())
    {
        return false;
    }

    tm_capture = get_time_usec_monotonic();
    return true;
}
#endif

void CYOLOGenericDetectorBase::detect()
{
    m_is_detection_active = true;
    m_track_process_counter = 0;
    m_overlay_counter = 0;
    
    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_ENABLED);
    }
}

void CYOLOGenericDetectorBase::pause()
{
    std::cout << "pause" <<std::endl;
    m_is_detection_active = false;
    m_track_process_counter = 0;
    m_overlay_counter = 0;
    m_object_found = false;
    clearCameraOverlayShapes();

    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_DISABLED);
    }
}

void CYOLOGenericDetectorBase::stop()
{
    m_is_detection_active = false;
    m_exit_thread = true;
    clearCameraOverlayShapes();
}

void CYOLOGenericDetectorBase::clearCameraOverlayShapes()
{
    if (m_overlay_shapes_drawn && m_sink != nullptr)
    {
        m_sink->onOverlayRemove();
    }
    m_overlay_shapes_drawn = false;
}

/**
 * Maps raw detections to the overlay payload consumed by the facade:
 * {x,y,w,h normalized [0..1], label}.
 */
Json_de CYOLOGenericDetectorBase::buildOverlayDetections(const std::vector<Json_de>& detections) const
{
    Json_de overlay_detections = Json_de::array();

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
            {"h", detection["h"]}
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
    std::set<size_t> allowed_class_indices;

    if (json_array.is_array())
    {
        for (const auto& element : json_array)
        {
            if (element.is_number_integer())
            {
                allowed_class_indices.insert(element.get<size_t>());
            }
        }
    }

    {
        std::lock_guard<std::mutex> lock(m_allowed_class_indices_mutex);
        m_allowed_class_indices = allowed_class_indices;
    }

    #ifdef DEBUG
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "Loaded " << allowed_class_indices.size()
              << " allowed class indices" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}

#ifdef ONNX_RUNTIME_AVAILABLE
/**
 * Runs the model on one frame and returns every detection above the
 * confidence threshold after NMS. Returns false when inference could not run.
 */
bool CYOLOGenericDetectorBase::infer(const cv::Mat& frame, std::vector<Json_de>& detections)
{
    if (m_ort_session == nullptr)
    {
        return false;
    }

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
        const OrtApi* ort_api = de::perceive::onnx::runtimeApi();
        if (ort_api == nullptr) {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to get ONNX Runtime API" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return false;
        }

        OrtMemoryInfo* memory_info;
        OrtStatus* status = ort_api->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &memory_info);
        if (status != nullptr) {
            ort_api->ReleaseStatus(status);
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create memory info" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return false;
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
            return false;
        }
        
        // Run inference
        OrtValue* output_tensors[1] = {nullptr};
        status = ort_api->Run(m_ort_session, nullptr, m_input_names.data(), &input_tensor, 1, 
                              m_output_names.data(), 1, output_tensors);
        
        ort_api->ReleaseValue(input_tensor);
        
        if (status != nullptr) {
            ort_api->ReleaseStatus(status);
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to run inference" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return false;
        }
        
        // Post-process results using derived class implementation
        detections = postprocessOutput(output_tensors, 1, frame.cols, frame.rows);
        
        // Cleanup
        for (int i = 0; i < 1; ++i) {
            if (output_tensors[i] != nullptr) {
                ort_api->ReleaseValue(output_tensors[i]);
            }
        }

    return true;
}
#endif

bool CYOLOGenericDetectorBase::processImage(const cv::Mat& image)
{
#ifdef ONNX_RUNTIME_AVAILABLE
    if (image.empty())
    {
        return false;
    }

    std::vector<Json_de> detections;
    if (!infer(image, detections))
    {
        return false;
    }

    publishObservations(detections, image.cols, image.rows, get_time_usec_monotonic());
    return true;
#else
    (void)image;
    return false;
#endif
}

void CYOLOGenericDetectorBase::processFrame(cv::Mat& frame, uint64_t tm_capture)
{
    try
    {
#ifdef ONNX_RUNTIME_AVAILABLE
        std::vector<Json_de> detections;
        if (infer(frame, detections))
        {
            publishObservations(detections, frame.cols, frame.rows, tm_capture);
            publishOverlay(detections);
            if (!m_de_camera_draw)
            {
                drawDetections(frame, detections);
            }
        }
#endif

        // Write processed frame to output device (no output device exists
        // on Android - the writer member is not even compiled in there)
#ifndef DE_ANDROID
        if (m_video_writer.isOpened())
        {
            m_video_writer.write(frame);
        }
#endif
    }
    catch (const std::exception& e)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Frame processing error: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}

void CYOLOGenericDetectorBase::drawDetections(cv::Mat& frame, const std::vector<Json_de>& detections)
{
    const cv::Scalar color(0, 255, 0);
    const int thickness = 2;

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

/**
 * Publishes ONE observation frame for the processed frame: every detection,
 * unselected and unsmoothed. Boxes are normalized to the (unrotated) sensor
 * frame, top-left origin. A frame with no detections is still published
 * (empty list) so consumers can age their tracks.
 */
void CYOLOGenericDetectorBase::publishObservations(const std::vector<Json_de>& detections, int frame_width, int frame_height, uint64_t tm_capture)
{
    if (m_sink == nullptr || frame_width <= 0 || frame_height <= 0) return;

    de::ai::ObservationFrame frame;
    frame.cam_id = m_config.cam_id;
    frame.tm_capture = static_cast<int64_t>(tm_capture);

    for (const auto& detection : detections)
    {
        if (!(detection.contains("px") && detection.contains("py") &&
              detection.contains("pw") && detection.contains("ph") &&
              detection.contains("confidence") && detection.contains("class_id")))
        {
            continue;
        }

        de::ai::Observation o;
        o.x = detection["px"].get<double>() / static_cast<double>(frame_width);
        o.y = detection["py"].get<double>() / static_cast<double>(frame_height);
        o.w = detection["pw"].get<double>() / static_cast<double>(frame_width);
        o.h = detection["ph"].get<double>() / static_cast<double>(frame_height);

        // keep the box inside [0..1] against rounding at the frame border
        o.x = std::max(0.0, std::min(1.0, o.x));
        o.y = std::max(0.0, std::min(1.0, o.y));
        o.w = std::min(o.w, 1.0 - o.x);
        o.h = std::min(o.h, 1.0 - o.y);
        if (o.w <= 0.0 || o.h <= 0.0) continue;

        o.conf = std::max(0.0, std::min(1.0, detection["confidence"].get<double>()));

        o.has_cls_id = true;
        o.cls_id = detection["class_id"].get<int>();
        o.cls = (o.cls_id >= 0 && static_cast<size_t>(o.cls_id) < m_class_names.size())
                    ? m_class_names[o.cls_id] : std::string("unknown");

        frame.obs.push_back(o);
    }

    m_sink->onObservations(frame);

    const bool object_found = !frame.obs.empty();
    if (object_found != m_object_found)
    {
        m_object_found = object_found;
        m_sink->onDetectionStatus(object_found ? TrackingTarget_STATUS_AI_Recognition_DETECTED
                                               : TrackingTarget_STATUS_AI_Recognition_LOST);
    }
}

/**
 * Detection boxes are drawn by de_camera's overlay library on the streamed
 * frame instead of painting them on the output frame. Sent on a slower
 * cadence than the observations; every update is a full SET_SHAPE batch so
 * de_camera recovers the shapes after a restart or a CLEAR.
 */
void CYOLOGenericDetectorBase::publishOverlay(const std::vector<Json_de>& detections)
{
    if (!m_de_camera_draw || m_sink == nullptr) return;

    m_overlay_counter++;
    if (m_overlay_counter < m_overlay_frames_between_updates) return;
    m_overlay_counter = 0;

    if (!detections.empty())
    {
        m_sink->onOverlayDetections(buildOverlayDetections(detections));
        m_overlay_shapes_drawn = true;
    }
    else
    {
        clearCameraOverlayShapes();
    }
}

#ifdef ONNX_RUNTIME_AVAILABLE
bool CYOLOGenericDetectorBase::initONNXRuntime()
{
    std::cout << _INFO_CONSOLE_TEXT << "Getting ONNX Runtime API..." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    // Get the API
    const OrtApi* ort_api = de::perceive::onnx::runtimeApi();
    if (ort_api == nullptr) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to get ONNX Runtime API - "
                  << "libonnxruntime is not installed or not on the loader path "
                  << "(DE_ONNXRUNTIME_LIB sets an explicit path)"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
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

#ifdef DE_ANDROID
    // Phase-1 detector runtime on Android is ONNX Runtime Mobile with the
    // XNNPACK CPU EP (DISC-05 D3), bundled in the official AAR. A refusal
    // falls back to the default CPU EP - never fatal.
    {
        OrtStatus* ep_status = ort_api->SessionOptionsAppendExecutionProvider(
                m_session_options, "XNNPACK", nullptr, nullptr, 0);
        if (ep_status != nullptr) {
            std::cout << _INFO_CONSOLE_TEXT << "XNNPACK EP not appended ("
                      << ort_api->GetErrorMessage(ep_status)
                      << ") - using the default CPU EP" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            ort_api->ReleaseStatus(ep_status);
        } else {
            std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "XNNPACK Execution Provider enabled"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }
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
    const OrtApi* ort_api = de::perceive::onnx::runtimeApi();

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
