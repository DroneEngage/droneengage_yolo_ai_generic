#include <iostream>
#include <algorithm>
#include <thread>
#include <chrono>
#include <sstream>
#include <numeric>
#include <fstream>
#include <vector>
#include <string>
#include <cstring>
#include <cstdlib>
#include "../../../helpers/colors.hpp"
#include "../../../de_common/helpers/helpers.hpp"
#include "../../../de_common/de_databus/messages.hpp"
#include "litert_backend.hpp"

using namespace de::perceive::litert;

// DE-0257: run-time GPU -> CPU fallback. After this many consecutive failed
// runs on the GPU the model is recompiled for the CPU (XNNPACK).
static const int kGpuRunFailuresBeforeCpu = 3;

// The backend is a singleton, so plain file-static state is enough.
static int  g_consecutive_run_failures = 0;
static bool g_cpu_fallback_tried = false;
// Test hook: the next N runs fail as if the GPU lost its context. While it
// is set, the fallback logic treats the backend as running on the GPU.
static int  g_forced_run_failures = 0;
static bool g_simulate_gpu = false;
// Test hook: the next N compileModel() calls fail (DE-0260).
static int  g_forced_compile_failures = 0;

namespace de { namespace perceive { namespace litert {
void testForceRunFailures(const int count)
{
    g_forced_run_failures = count;
    g_simulate_gpu = count > 0;
    g_consecutive_run_failures = 0;
    g_cpu_fallback_tried = false;
}
void testForceCompileFailures(const int count)
{
    g_forced_compile_failures = count;
}
}}}

bool CLitertBackend::initModel(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink)
{
    m_config = config;
    m_sink = sink;
    m_source_video_device = config.source_video_device;
    m_model_path = config.model_path;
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

    cleanupLiteRT();   // re-init releases a previous compiled model
    std::cout << _INFO_CONSOLE_TEXT << "Initializing LiteRT (tflite) backend... " << _NORMAL_CONSOLE_TEXT_ << std::endl;

    if (!initLiteRT()) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize LiteRT. YOLO detection will be disabled." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "LiteRT initialized successfully (accelerator: "
              << _INFO_CONSOLE_TEXT << m_active_accelerator << _SUCCESS_CONSOLE_BOLD_TEXT_ << "). "
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true;
}

bool CLitertBackend::init(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink)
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

bool CLitertBackend::uninit()
{
    m_exit_thread = true;
    m_is_detection_active = false;

    cleanupLiteRT();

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

int CLitertBackend::run()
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
bool CLitertBackend::captureFrame(cv::Mat& frame, uint64_t& tm_capture)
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
cv::Mat CLitertBackend::busFrameToMat(const de::framebus::FrameView& view)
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
bool CLitertBackend::captureFrame(cv::Mat& frame, uint64_t& tm_capture)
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

void CLitertBackend::detect()
{
    m_is_detection_active = true;
    m_track_process_counter = 0;
    m_overlay_counter = 0;

    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_ENABLED);
    }
}

void CLitertBackend::pause()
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

void CLitertBackend::stop()
{
    m_is_detection_active = false;
    m_exit_thread = true;
    clearCameraOverlayShapes();
}

void CLitertBackend::clearCameraOverlayShapes()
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
Json_de CLitertBackend::buildOverlayDetections(const std::vector<Json_de>& detections) const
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

void CLitertBackend::loadAllowedClassIndices(const Json_de& json_array)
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

/**
 * DE-0257: the GPU run failed several times in a row (for example after a
 * lost GPU context). Recompile the model for the CPU (XNNPACK) and go on.
 * One attempt only. DE-0260: the CPU model compiles FIRST - a failed
 * recompile keeps the old model and its buffers, so the backend still has
 * a usable state and infer() reports failure on it instead of running
 * against nothing.
 */
void CLitertBackend::switchToCpu()
{
    g_cpu_fallback_tried = true;
    g_simulate_gpu = false;
    const LiteRtApi* api = de::perceive::litert::api();

    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "LiteRT GPU inference failed "
              << kGpuRunFailuresBeforeCpu << " times in a row - switching to the CPU (XNNPACK) accelerator"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    const LiteRtCompiledModel previous_model = m_compiled_model;
    if (!compileModel(kLiteRtHwAcceleratorCpu, "cpu"))
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_
                  << "LiteRT CPU fallback failed - keeping the previous model; inference reports failure"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        g_consecutive_run_failures = 0;
        return;
    }

    destroyIoBuffers();
    if (previous_model != nullptr)
    {
        api->DestroyCompiledModel(previous_model);
    }
    if (!createIoBuffers())
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_
                  << "LiteRT CPU fallback failed - io buffers unusable; inference reports failure"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    g_consecutive_run_failures = 0;
}

/**
 * Runs the model on one frame and returns every detection above the
 * confidence threshold after NMS. Returns false when inference could not run.
 */
bool CLitertBackend::infer(const cv::Mat& frame, std::vector<Json_de>& detections)
{
    const LiteRtApi* api = de::perceive::litert::api();
    if (api == nullptr || m_compiled_model == nullptr || m_input_buffer == nullptr || m_output_buffer == nullptr)
    {
        return false;
    }

    // Preprocess frame for YOLO: resize to the model input, BGR -> RGB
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

    // Copy the NCHW input into the locked input tensor buffer
    void* input_addr = nullptr;
    if (api->LockTensorBuffer(m_input_buffer, &input_addr, kLiteRtTensorBufferLockModeWrite) != kLiteRtStatusOk
        || input_addr == nullptr)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to lock LiteRT input buffer" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    std::memcpy(input_addr, input_tensor_values.data(), input_tensor_values.size() * sizeof(float));
    api->UnlockTensorBuffer(m_input_buffer);

    LiteRtTensorBuffer inputs[1]  = { m_input_buffer };
    LiteRtTensorBuffer outputs[1] = { m_output_buffer };
    bool run_ok = false;
    if (g_forced_run_failures > 0)
    {
        --g_forced_run_failures;   // simulated run-time failure (test hook)
    }
    else
    {
        run_ok = (api->RunCompiledModel(m_compiled_model, 0, 1, inputs, 1, outputs) == kLiteRtStatusOk);
    }
    if (!run_ok)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "LiteRT inference failed" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        logCompiledModelErrors();

        if ((m_active_accelerator == "gpu" || g_simulate_gpu) && !g_cpu_fallback_tried
            && ++g_consecutive_run_failures >= kGpuRunFailuresBeforeCpu)
        {
            switchToCpu();
        }
        return false;
    }
    g_consecutive_run_failures = 0;

    void* output_addr = nullptr;
    if (api->LockTensorBuffer(m_output_buffer, &output_addr, kLiteRtTensorBufferLockModeRead) != kLiteRtStatusOk
        || output_addr == nullptr)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to lock LiteRT output buffer" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    detections = postprocessOutput(static_cast<const float*>(output_addr),
                                   m_output_layout, frame.cols, frame.rows);

    api->UnlockTensorBuffer(m_output_buffer);

    return true;
}

bool CLitertBackend::processImage(const cv::Mat& image)
{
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
}

void CLitertBackend::processFrame(cv::Mat& frame, uint64_t tm_capture)
{
    try
    {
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

void CLitertBackend::drawDetections(cv::Mat& frame, const std::vector<Json_de>& detections)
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
void CLitertBackend::publishObservations(const std::vector<Json_de>& detections, int frame_width, int frame_height, uint64_t tm_capture)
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
void CLitertBackend::publishOverlay(const std::vector<Json_de>& detections)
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

/**
 * Compiled-model creation for one accelerator set. On a GPU request the
 * runtime looks for libLiteRtClGlAccelerator.so (packaged in the APK);
 * on CPU the statically linked XNNPACK accelerator answers.
 */
bool CLitertBackend::compileModel(LiteRtHwAcceleratorSet accelerators, const char* accelerator_name)
{
    const LiteRtApi* api = de::perceive::litert::api();

    if (g_forced_compile_failures > 0)
    {
        --g_forced_compile_failures;   // simulated compile failure (test hook)
        std::cout << _INFO_CONSOLE_TEXT << "LiteRT compile for accelerator '"
                  << accelerator_name << "' failed (simulated)" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    if (m_compile_options == nullptr)
    {
        if (api->CreateOptions(&m_compile_options) != kLiteRtStatusOk)
        {
            return false;
        }
    }

    if (api->SetOptionsHardwareAccelerators(m_compile_options, accelerators) != kLiteRtStatusOk)
    {
        return false;
    }

    LiteRtCompiledModel compiled_model = nullptr;
    const LiteRtStatus status = api->CreateCompiledModel(m_environment, m_model, m_compile_options, &compiled_model);
    if (status != kLiteRtStatusOk || compiled_model == nullptr)
    {
        std::cout << _INFO_CONSOLE_TEXT << "LiteRT compile for accelerator '"
                  << accelerator_name << "' failed (status " << static_cast<int>(status)
                  << ")" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    m_compiled_model = compiled_model;
    m_active_accelerator = accelerator_name;

    bool fully_accelerated = false;
    api->CompiledModelIsNonCpuFullyAccelerated(m_compiled_model, &fully_accelerated);
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "LiteRT model compiled for accelerator '"
              << _INFO_CONSOLE_TEXT << accelerator_name
              << _SUCCESS_CONSOLE_BOLD_TEXT_ << "' (non-CPU fully accelerated: "
              << _INFO_CONSOLE_TEXT << (fully_accelerated ? "yes" : "no")
              << _SUCCESS_CONSOLE_BOLD_TEXT_ << ")" << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return true;
}

bool CLitertBackend::initLiteRT()
{
    const LiteRtApi* api = de::perceive::litert::api();
    if (api == nullptr) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to load libLiteRt.so - "
                  << "LiteRT is not installed or not on the loader path "
                  << "(DE_LITERT_LIB sets an explicit path)"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::ifstream model_file(m_model_path);
    if (!model_file.good()) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Model file not found: " << m_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    model_file.close();

    if (api->CreateEnvironment(0, nullptr, &m_environment) != kLiteRtStatusOk
        || m_environment == nullptr)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create the LiteRT environment" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Loading tflite model: " << _INFO_CONSOLE_TEXT << m_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
    if (api->CreateModelFromFile(m_environment, m_model_path.c_str(), &m_model) != kLiteRtStatusOk
        || m_model == nullptr)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to load tflite model: " << m_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    // Phase-2 detector runtime (DISC-05 D3): the GPU accelerator first;
    // a CPU (XNNPACK) compile stands behind it. The fallback is logged,
    // never fatal.
    bool compiled = false;
    if (m_config.use_gpu)
    {
        compiled = compileModel(kLiteRtHwAcceleratorGpu, "gpu");
        if (!compiled)
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "GPU delegate unavailable - "
                      << "falling back to the CPU (XNNPACK) accelerator"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }
    if (!compiled)
    {
        if (!compileModel(kLiteRtHwAcceleratorCpu, "cpu"))
        {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to compile the model for any accelerator"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return false;
        }
    }

    if (!createIoBuffers())
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create LiteRT tensor buffers"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Input: images [1x3x" << _INFO_CONSOLE_TEXT
              << m_input_height << "x" << m_input_width << _LOG_CONSOLE_BOLD_TEXT << "]"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Output: output0 [";
    for (unsigned i = 0; i < m_output_layout.rank; ++i) {
        std::cout << m_output_layout.dimensions[i];
        if (i + 1 < m_output_layout.rank) std::cout << "x";
    }
    std::cout << "]" << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return true;
}

bool CLitertBackend::createIoBuffers()
{
    const LiteRtApi* api = de::perceive::litert::api();

    // Signature 0, single input single output (the yolo11n export)
    LiteRtSignature signature = nullptr;
    if (api->GetModelSignature(m_model, 0, &signature) != kLiteRtStatusOk || signature == nullptr)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "tflite model has no signature 0" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    LiteRtTensor input_tensor = nullptr;
    if (api->GetSignatureInputTensorByIndex(signature, 0, &input_tensor) != kLiteRtStatusOk
        || input_tensor == nullptr)
    {
        return false;
    }

    LiteRtRankedTensorType input_type;
    if (api->GetRankedTensorType(input_tensor, &input_type) != kLiteRtStatusOk)
    {
        return false;
    }
    if (input_type.element_type != kLiteRtElementTypeFloat32
        || input_type.layout.rank != 4
        || input_type.layout.dimensions[0] != 1
        || input_type.layout.dimensions[1] != 3)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_
                  << "unsupported tflite input tensor (want NCHW float32 [1,3,H,W])"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    m_input_height = input_type.layout.dimensions[2];
    m_input_width  = input_type.layout.dimensions[3];

    LiteRtTensor output_tensor = nullptr;
    if (api->GetSignatureOutputTensorByIndex(signature, 0, &output_tensor) != kLiteRtStatusOk
        || output_tensor == nullptr)
    {
        return false;
    }
    LiteRtRankedTensorType output_type;
    if (api->GetRankedTensorType(output_tensor, &output_type) != kLiteRtStatusOk)
    {
        return false;
    }
    if (output_type.element_type != kLiteRtElementTypeFloat32)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_
                  << "unsupported tflite output element type (want float32)"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    m_output_layout = output_type.layout;

    // Host-memory buffers matching the compiled model's requirements
    LiteRtTensorBufferRequirements in_req = nullptr;
    if (api->GetInputBufferRequirements(m_compiled_model, 0, 0, &in_req) != kLiteRtStatusOk
        || in_req == nullptr)
    {
        return false;
    }
    if (api->CreateManagedTensorBufferFromRequirements(m_environment, &input_type, in_req, &m_input_buffer) != kLiteRtStatusOk
        || m_input_buffer == nullptr)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create the LiteRT input tensor buffer"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    LiteRtTensorBufferRequirements out_req = nullptr;
    if (api->GetOutputBufferRequirements(m_compiled_model, 0, 0, &out_req) != kLiteRtStatusOk
        || out_req == nullptr)
    {
        return false;
    }
    if (api->CreateManagedTensorBufferFromRequirements(m_environment, &output_type, out_req, &m_output_buffer) != kLiteRtStatusOk
        || m_output_buffer == nullptr)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create the LiteRT output tensor buffer"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    size_t out_bytes = 0;
    api->GetRequirementsBufferSize(out_req, &out_bytes);
    m_output_buffer_floats = out_bytes / sizeof(float);

    return true;
}

void CLitertBackend::destroyIoBuffers()
{
    const LiteRtApi* api = de::perceive::litert::api();
    if (api == nullptr) return;

    if (m_input_buffer != nullptr)
    {
        api->DestroyTensorBuffer(m_input_buffer);
        m_input_buffer = nullptr;
    }
    if (m_output_buffer != nullptr)
    {
        api->DestroyTensorBuffer(m_output_buffer);
        m_output_buffer = nullptr;
    }
    m_output_buffer_floats = 0;
}

void CLitertBackend::logCompiledModelErrors()
{
    const LiteRtApi* api = de::perceive::litert::api();
    if (api == nullptr || m_compiled_model == nullptr) return;

    char* messages = nullptr;
    if (api->CompiledModelGetErrorMessages(m_compiled_model, &messages) == kLiteRtStatusOk
        && messages != nullptr)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "LiteRT: " << messages << _NORMAL_CONSOLE_TEXT_ << std::endl;
        std::free(messages);
    }
}

void CLitertBackend::cleanupLiteRT()
{
    const LiteRtApi* api = de::perceive::litert::api();

    destroyIoBuffers();

    if (api != nullptr)
    {
        if (m_compiled_model != nullptr)
        {
            api->DestroyCompiledModel(m_compiled_model);
        }
        if (m_compile_options != nullptr)
        {
            api->DestroyOptions(m_compile_options);
        }
        if (m_model != nullptr)
        {
            api->DestroyModel(m_model);
        }
        if (m_environment != nullptr)
        {
            api->DestroyEnvironment(m_environment);
        }
    }

    m_compiled_model = nullptr;
    m_compile_options = nullptr;
    m_model = nullptr;
    m_environment = nullptr;
    m_active_accelerator.clear();
}

cv::Mat CLitertBackend::preprocessFrame(const cv::Mat& frame)
{
    cv::Mat resized_frame;
    cv::resize(frame, resized_frame, cv::Size(m_input_width, m_input_height));

    // Convert BGR to RGB
    cv::Mat rgb_frame;
    cv::cvtColor(resized_frame, rgb_frame, cv::COLOR_BGR2RGB);

    return rgb_frame;
}

/**
 * YOLO11 output layout ([1, 84, 8400]: cx,cy,w,h + per-class scores for
 * each anchor) - the same decode the onnx backend applies, so the two
 * runtimes produce the same detections on the same frame.
 */
std::vector<Json_de> CLitertBackend::postprocessOutput(const float* output_data,
                                                       const LiteRtLayout& output_layout,
                                                       int original_width, int original_height)
{
    std::vector<Json_de> detections;

    if (output_data == nullptr || output_layout.rank < 3) {
        return detections;
    }

    const int rows = output_layout.dimensions[1];
    const int cols = output_layout.dimensions[2];
    if (rows < 5 || cols <= 0) {
        return detections;
    }

    cv::Mat output_mat(rows, cols, CV_32FC1, const_cast<float*>(output_data));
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
        const int class_idx = class_id_point.x;
        if (!classIndexAllowed(static_cast<size_t>(class_idx))) continue;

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
        class_ids.push_back(class_idx);
    }

    // Apply Non-Maximum Suppression
    std::vector<int> indices = nmsBoxes(boxes, scores, m_nms_threshold);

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

    return detections;
}

std::vector<int> CLitertBackend::nmsBoxes(const std::vector<cv::Rect>& boxes, const std::vector<float>& scores, float nms_threshold)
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
