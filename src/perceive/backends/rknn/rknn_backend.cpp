/***************************************************************************************
 *
 * de_perceive backend "rknn" (CA-0007): ported from the standalone
 * yolo_generic_rknn app (src/yolo_generic_rknn/yolo_generic_rknn_detector.cpp).
 *
 * Compiled only when PERCEIVE_BACKEND_RKNN is defined (RKNN SDK present).
 * Difference from the original: instead of the onTrack/best-object facade
 * sends this backend publishes EVERY detection of the frame as an
 * ObservationFrame to the sink (obs contract); the track stage downstream
 * confirms tracks and stamps "trk".
 *
 ***************************************************************************************/

#ifdef PERCEIVE_BACKEND_RKNN

#include <iostream>
#include <sstream>
#include <algorithm>
#include <fstream>
#include <numeric>
#include <cstring>
#include <cstdlib>
#include <thread>
#include <chrono>
#include <cmath>
#include "../../../helpers/colors.hpp"
#include "../../../de_common/helpers/helpers.hpp"
#include "../../../de_common/de_databus/messages.hpp"
#include "rknn_backend.hpp"

using namespace de::perceive::rknn;

CRknnBackend::~CRknnBackend()
{
    if (!m_exit_thread)
    {
        uninit();
    }
}

bool CRknnBackend::initModel(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink)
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
    {
        std::lock_guard<std::mutex> lock(m_allowed_class_indices_mutex);
        m_allowed_class_indices.clear();
    }

    auto read_env_flag = [](const char* env_name) -> bool
    {
        const char* value = std::getenv(env_name);
        if (value == nullptr)
        {
            return false;
        }

        if (std::strcmp(value, "1") == 0 ||
            std::strcmp(value, "true") == 0 ||
            std::strcmp(value, "TRUE") == 0 ||
            std::strcmp(value, "yes") == 0 ||
            std::strcmp(value, "YES") == 0 ||
            std::strcmp(value, "on") == 0 ||
            std::strcmp(value, "ON") == 0)
        {
            return true;
        }

        return false;
    };

    m_benchmark_npu_only = read_env_flag("DE_YOLO_BENCHMARK_NPU_ONLY");
    m_benchmark_disable_draw = read_env_flag("DE_YOLO_BENCHMARK_DISABLE_DRAW");
    m_benchmark_disable_callback = read_env_flag("DE_YOLO_BENCHMARK_DISABLE_CALLBACK");
    m_benchmark_disable_writer = read_env_flag("DE_YOLO_BENCHMARK_DISABLE_WRITER");

    if (m_benchmark_npu_only)
    {
        m_benchmark_disable_draw = true;
        m_benchmark_disable_callback = true;
    }

    std::cout << _INFO_CONSOLE_TEXT
              << "Benchmark flags: npu_only=" << (m_benchmark_npu_only ? "1" : "0")
              << " draw_off=" << (m_benchmark_disable_draw ? "1" : "0")
              << " callback_off=" << (m_benchmark_disable_callback ? "1" : "0")
              << " writer_off=" << (m_benchmark_disable_writer ? "1" : "0")
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    m_rknn_ready = false;
    m_rknn_ctx = 0;
    m_rknn_outputs.clear();
    m_warned_unsupported_layout = false;

    std::cout << _INFO_CONSOLE_TEXT << "Initializing RKNN detector with model: "
              << _LOG_CONSOLE_BOLD_TEXT << m_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;

    if (!initRKNNRuntime())
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize RKNN runtime from model: "
                  << m_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "RKNN runtime initialized." << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return true;
}

bool CRknnBackend::init(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink)
{
    if (!initModel(config, sink))
    {
        return false;
    }

    if (m_source_is_frame_bus)
    {
        // CA-0086: a de_capture channel socket replaces V4L2 - the same
        // contract the onnx backend gets: a failed connect is not fatal,
        // the bus may come up after the module and read() reconnects. The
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

    m_video_capture.open(m_source_video_device, cv::CAP_V4L2);
    if (!m_video_capture.isOpened())
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to open video device: " << m_source_video_device
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    m_video_capture.set(cv::CAP_PROP_BUFFERSIZE, 1);
    bool using_yuyv_capture = m_video_capture.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('Y','U','Y','V'));
    if (!using_yuyv_capture)
    {
        m_video_capture.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M','J','P','G'));
    }
    m_video_capture.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    m_video_capture.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    m_video_capture.set(cv::CAP_PROP_FPS, 30);

    cv::Mat warmup;
    m_video_capture.read(warmup);

    int width = static_cast<int>(m_video_capture.get(cv::CAP_PROP_FRAME_WIDTH));
    int height = static_cast<int>(m_video_capture.get(cv::CAP_PROP_FRAME_HEIGHT));
    double fps = m_video_capture.get(cv::CAP_PROP_FPS);
    if (width <= 0 || height <= 0)
    {
        width = 640;
        height = 480;
    }
    if (fps <= 0)
    {
        fps = 30.0;
    }

    bool writer_ok = false;
    if (m_output_video_device.rfind("/dev/video", 0) == 0)
    {
        std::ostringstream pipeline;
        pipeline << "appsrc ! videoconvert ! video/x-raw,format=BGR,width=" << width
                 << ",height=" << height << ",framerate=" << static_cast<int>(fps) << "/1 ! "
                 << "v4l2sink device=" << m_output_video_device << " sync=false";
        writer_ok = m_video_writer.open(pipeline.str(), cv::CAP_GSTREAMER, 0, fps, cv::Size(width, height), true);
    }

    if (!writer_ok)
    {
        m_video_writer.open(m_output_video_device, cv::VideoWriter::fourcc('M','J','P','G'), fps, cv::Size(width, height));
        writer_ok = m_video_writer.isOpened();
    }

    if (!writer_ok)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to open video writer: " << m_output_video_device
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    return true;
}

bool CRknnBackend::uninit()
{
    m_exit_thread = true;
    m_is_detection_active = false;

    if (m_rknn_ctx != 0)
    {
        rknn_destroy(m_rknn_ctx);
        m_rknn_ctx = 0;
        m_rknn_ready = false;
    }
    m_rknn_outputs.clear();
    m_warned_unsupported_layout = false;

    m_frame_bus_capture.close();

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

int CRknnBackend::run()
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
            else if (!m_benchmark_disable_writer && m_video_writer.isOpened())
            {
                m_video_writer.write(frame);
            }
        }
        else if (!m_benchmark_disable_writer && m_video_writer.isOpened())
        {
            m_video_writer.write(frame);
        }
    }

    return 0;
}

/**
 * Frame input: a de_capture channel read when source=framebus, a V4L2
 * read otherwise. read() waits on the ring's write_seq futex word and
 * reconnects when the manager closes the socket - false is one failed
 * read, the same shape an empty V4L2 read gives the loop.
 */
bool CRknnBackend::captureFrame(cv::Mat& frame, uint64_t& tm_capture)
{
    if (m_source_is_frame_bus)
    {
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

void CRknnBackend::detect()
{
    m_is_detection_active = true;
    m_track_process_counter = 0;
    m_overlay_counter = 0;

    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_ENABLED);
    }
}

void CRknnBackend::pause()
{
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

void CRknnBackend::stop()
{
    m_is_detection_active = false;
    m_exit_thread = true;
    clearCameraOverlayShapes();
}

void CRknnBackend::clearCameraOverlayShapes()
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
Json_de CRknnBackend::buildOverlayDetections(const std::vector<Json_de>& detections) const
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

void CRknnBackend::loadAllowedClassIndices(const Json_de& json_array)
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

    std::lock_guard<std::mutex> lock(m_allowed_class_indices_mutex);
    m_allowed_class_indices = std::move(allowed_class_indices);
}

/**
 * Runs the model on one frame and returns every detection above the
 * confidence threshold after NMS. Returns false when inference could not run.
 */
bool CRknnBackend::infer(const cv::Mat& frame, std::vector<Json_de>& detections)
{
    if (!m_rknn_ready)
    {
        return false;
    }

    const cv::Mat* input_bgr = &frame;
    if (frame.cols != m_input_width || frame.rows != m_input_height)
    {
        cv::resize(frame, m_rknn_resized_frame, cv::Size(m_input_width, m_input_height), 0.0, 0.0, cv::INTER_LINEAR);
        input_bgr = &m_rknn_resized_frame;
    }

    cv::cvtColor(*input_bgr, m_rknn_rgb_frame, cv::COLOR_BGR2RGB);

    rknn_input input = {};
    input.index = 0;
    input.type = RKNN_TENSOR_UINT8;
    input.size = static_cast<uint32_t>(m_rknn_rgb_frame.total() * m_rknn_rgb_frame.elemSize());
    input.fmt = RKNN_TENSOR_NHWC;
    input.pass_through = 0;
    input.buf = m_rknn_rgb_frame.data;

    int ret = rknn_inputs_set(m_rknn_ctx, 1, &input);
    if (ret < 0)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "rknn_inputs_set failed: " << ret << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    // Start inference timing
    m_inference_start_time = std::chrono::high_resolution_clock::now();

    ret = rknn_run(m_rknn_ctx, nullptr);
    if (ret < 0)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "rknn_run failed: " << ret << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    // End inference timing and calculate duration
    auto inference_end_time = std::chrono::high_resolution_clock::now();
    m_inference_time = inference_end_time - m_inference_start_time;
    m_inference_count++;
    m_avg_inference_time = (m_avg_inference_time * (m_inference_count - 1) + m_inference_time.count()) / m_inference_count;

    // Output inference time
    #ifdef DDEBUG
    std::cout << _INFO_CONSOLE_TEXT << "NN Inference Time: "
              << _LOG_CONSOLE_BOLD_TEXT << m_inference_time.count() << " ms"
              << _NORMAL_CONSOLE_TEXT_ << " | Average: "
              << _LOG_CONSOLE_BOLD_TEXT << m_avg_inference_time << " ms"
              << _NORMAL_CONSOLE_TEXT_ << " | Count: "
              << _LOG_CONSOLE_BOLD_TEXT << m_inference_count
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    ret = rknn_outputs_get(m_rknn_ctx, m_io_num.n_output, m_rknn_outputs.data(), nullptr);
    if (ret < 0)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "rknn_outputs_get failed: " << ret << _NORMAL_CONSOLE_TEXT_ << std::endl;
        rknn_outputs_release(m_rknn_ctx, m_io_num.n_output, m_rknn_outputs.data());
        return false;
    }

    detections = postprocessOutput(m_rknn_outputs, frame.cols, frame.rows);

    rknn_outputs_release(m_rknn_ctx, m_io_num.n_output, m_rknn_outputs.data());

    return true;
}

bool CRknnBackend::processImage(const cv::Mat& image)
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

void CRknnBackend::processFrame(cv::Mat& frame, uint64_t tm_capture)
{
    try
    {
        std::vector<Json_de> detections;
        if (infer(frame, detections) && !m_benchmark_npu_only)
        {
            publishObservations(detections, frame.cols, frame.rows, tm_capture);
            publishOverlay(detections);

            if (!m_benchmark_disable_draw && !m_de_camera_draw)
            {
                drawDetections(frame, detections);
            }
        }

        if (!m_benchmark_disable_writer && m_video_writer.isOpened())
        {
            m_video_writer.write(frame);
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Frame processing error: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}

void CRknnBackend::drawDetections(cv::Mat& frame, const std::vector<Json_de>& detections)
{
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
        if (!(detection.contains("px") && detection.contains("py") &&
              detection.contains("pw") && detection.contains("ph")))
        {
            continue;
        }

        const int x = detection["px"].get<int>();
        const int y = detection["py"].get<int>();
        const int w = detection["pw"].get<int>();
        const int h = detection["ph"].get<int>();

        const bool is_best = (best_detection != nullptr && &detection == best_detection);
        const cv::Scalar color = is_best ? cv::Scalar(255, 255, 0) : cv::Scalar(0, 255, 0);
        const int thickness = is_best ? 3 : 2;

        cv::rectangle(frame, cv::Point(x, y), cv::Point(x + w, y + h), color, thickness);

        if (detection.contains("class_name") && detection.contains("confidence"))
        {
            const std::string label = detection["class_name"].get<std::string>();
            const float confidence = detection["confidence"].get<float>();
            const std::string text = label + " " + std::to_string(confidence).substr(0, 4);
            cv::putText(frame, text, cv::Point(x, std::max(0, y - 10)), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
        }
    }
}

/**
 * Publishes ONE observation frame for the processed frame: every detection,
 * unselected and unsmoothed. Boxes are normalized to the (unrotated) sensor
 * frame, top-left origin. A frame with no detections is still published
 * (empty list) so consumers can age their tracks.
 */
void CRknnBackend::publishObservations(const std::vector<Json_de>& detections, int frame_width, int frame_height, uint64_t tm_capture)
{
    if (m_sink == nullptr || m_benchmark_disable_callback || frame_width <= 0 || frame_height <= 0) return;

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
void CRknnBackend::publishOverlay(const std::vector<Json_de>& detections)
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

std::vector<int> CRknnBackend::nmsBoxes(const std::vector<cv::Rect>& boxes,
                                        const std::vector<float>& scores,
                                        float nms_threshold) const
{
    std::vector<int> indices(boxes.size());
    std::iota(indices.begin(), indices.end(), 0);

    std::sort(indices.begin(), indices.end(), [&scores](int i1, int i2)
    {
        return scores[i1] > scores[i2];
    });

    std::vector<bool> suppressed(boxes.size(), false);
    std::vector<int> keep;

    for (size_t i = 0; i < indices.size(); i++)
    {
        const int idx = indices[i];
        if (suppressed[idx])
        {
            continue;
        }

        keep.push_back(idx);

        for (size_t j = i + 1; j < indices.size(); j++)
        {
            const int idx2 = indices[j];
            if (suppressed[idx2])
            {
                continue;
            }

            const cv::Rect intersection = boxes[idx] & boxes[idx2];
            const float intersection_area = static_cast<float>(intersection.area());
            const float union_area = static_cast<float>(boxes[idx].area() + boxes[idx2].area()) - intersection_area;

            if (union_area > 0.0f)
            {
                const float iou = intersection_area / union_area;
                if (iou > nms_threshold)
                {
                    suppressed[idx2] = true;
                }
            }
        }
    }

    return keep;
}

bool CRknnBackend::initRKNNRuntime()
{
    std::ifstream model_file(m_model_path, std::ios::binary | std::ios::ate);
    if (!model_file.is_open())
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Unable to open RKNN model file: " << m_model_path
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    const std::streamsize model_size = model_file.tellg();
    if (model_size <= 0)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Invalid RKNN model size: " << m_model_path
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    model_file.seekg(0, std::ios::beg);
    m_model_data.resize(static_cast<size_t>(model_size));
    if (!model_file.read(reinterpret_cast<char*>(m_model_data.data()), model_size))
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed reading RKNN model file: " << m_model_path
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    int ret = rknn_init(&m_rknn_ctx, m_model_data.data(), static_cast<uint32_t>(m_model_data.size()), 0, nullptr);
    if (ret < 0)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "rknn_init failed: " << ret << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

// Force the NPU to use all 3 cores on the RK3588 (Core 0, 1, and 2)
    // The enum value for RKNN_NPU_CORE_0_1_2 is typically 3 or 7 depending on the SDK version,
    // but RKNN_NPU_CORE_ALL (0xFFFF) is the safest brute-force method.
    ret = rknn_set_core_mask(m_rknn_ctx, RKNN_NPU_CORE_ALL);
    if (ret < 0)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Warning: rknn_set_core_mask failed: " << ret
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    else
    {
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Success: rknn_set_core_mask applied across all cores!"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    std::memset(&m_io_num, 0, sizeof(m_io_num));
    ret = rknn_query(m_rknn_ctx, RKNN_QUERY_IN_OUT_NUM, &m_io_num, sizeof(m_io_num));
    if (ret < 0)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "rknn_query RKNN_QUERY_IN_OUT_NUM failed: " << ret
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    m_input_attrs.resize(m_io_num.n_input);
    for (uint32_t i = 0; i < m_io_num.n_input; ++i)
    {
        rknn_tensor_attr attr = {};
        attr.index = i;
        ret = rknn_query(m_rknn_ctx, RKNN_QUERY_INPUT_ATTR, &attr, sizeof(attr));
        if (ret < 0)
        {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "rknn_query RKNN_QUERY_INPUT_ATTR failed: " << ret
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return false;
        }
        m_input_attrs[i] = attr;
    }

    m_output_attrs.resize(m_io_num.n_output);
    m_rknn_outputs.resize(m_io_num.n_output);
    for (uint32_t i = 0; i < m_io_num.n_output; ++i)
    {
        rknn_tensor_attr attr = {};
        attr.index = i;
        ret = rknn_query(m_rknn_ctx, RKNN_QUERY_OUTPUT_ATTR, &attr, sizeof(attr));
        if (ret < 0)
        {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "rknn_query RKNN_QUERY_OUTPUT_ATTR failed: " << ret
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return false;
        }
        m_output_attrs[i] = attr;

        // Log tensor format for debugging
        std::cout << _INFO_CONSOLE_TEXT << "Output tensor " << i
                  << ": dims=" << attr.n_dims;
        for (uint32_t d = 0; d < attr.n_dims; ++d)
        {
            std::cout << "[" << attr.dims[d] << "]";
        }
        std::cout << " type=" << attr.type << " n_elems=" << attr.n_elems
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;

        rknn_output& out = m_rknn_outputs[i];
        std::memset(&out, 0, sizeof(out));
        out.want_float = (attr.type == RKNN_TENSOR_INT8 || attr.type == RKNN_TENSOR_UINT8) ? 0 : 1;
        out.is_prealloc = 0;
        out.index = i;
    }

    if (!m_input_attrs.empty())
    {
        const auto& input0 = m_input_attrs[0];
        if (input0.n_dims >= 4)
        {
            if (input0.fmt == RKNN_TENSOR_NCHW)
            {
                m_input_height = static_cast<int>(input0.dims[2]);
                m_input_width = static_cast<int>(input0.dims[3]);
            }
            else
            {
                m_input_height = static_cast<int>(input0.dims[1]);
                m_input_width = static_cast<int>(input0.dims[2]);
            }
        }
    }

    m_rknn_ready = true;
    return true;
}

std::vector<Json_de> CRknnBackend::postprocessOutput(const std::vector<rknn_output>& outputs,
                                                     int original_width,
                                                     int original_height)
{
    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    std::vector<int> class_ids;

    for (size_t out_idx = 0; out_idx < outputs.size() && out_idx < m_output_attrs.size(); ++out_idx)
    {
        const auto& attr = m_output_attrs[out_idx];
        const void* data = outputs[out_idx].buf;
        if (data == nullptr)
        {
            continue;
        }

        if (attr.n_dims < 2)
        {
            continue;
        }

        // Detect YOLOv5 from model name or output characteristics
        bool is_yolov5 = false;
        if (m_model_path.find("yolo5") != std::string::npos ||
            m_model_path.find("yolov5") != std::string::npos)
        {
            is_yolov5 = true;
            #ifdef DDEBUG
            std::cout << _INFO_CONSOLE_TEXT << "Detected YOLOv5 model from name: " << m_model_path
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            #endif
        }
        else if (attr.n_dims == 2 && attr.dims[0] == 1 && attr.dims[1] == 25200)
        {
            is_yolov5 = true;
            #ifdef DDEBUG
            std::cout << _INFO_CONSOLE_TEXT << "Detected YOLOv5 model from output shape [1,25200]"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            #endif
        }

        const float scale = attr.scale;
        const int32_t zero_point = attr.zp;
        const bool is_forced_float_output = (outputs[out_idx].want_float != 0);
        const bool is_float_output = is_forced_float_output || (attr.type == RKNN_TENSOR_FLOAT32);
        const bool is_int8_output = (attr.type == RKNN_TENSOR_INT8);
        const bool is_uint8_output = (attr.type == RKNN_TENSOR_UINT8);

        if (!is_float_output && !is_int8_output && !is_uint8_output)
        {
            continue;
        }

        auto value_at_linear = [&](int index) -> float
        {
            if (is_float_output)
            {
                const float* f = reinterpret_cast<const float*>(data);
                return f[index];
            }

            if (is_int8_output)
            {
                const int8_t* q = reinterpret_cast<const int8_t*>(data);
                return (static_cast<float>(q[index]) - static_cast<float>(zero_point)) * scale;
            }

            const uint8_t* q = reinterpret_cast<const uint8_t*>(data);
            return (static_cast<float>(q[index]) - static_cast<float>(zero_point)) * scale;
        };

        int channels = 0;
        int num_boxes = 0;
        bool channel_first = false;

        if (attr.n_dims == 4 && is_yolov5 && attr.dims[1] == 255)
        {
            // YOLOv5 multi-scale output: [1][255][H][W] where 255 = 3 anchors * 85 values
            const int grid_h = static_cast<int>(attr.dims[2]);
            const int grid_w = static_cast<int>(attr.dims[3]);
            const int num_anchors = 3;
            const int values_per_anchor = 85; // 4 bbox + 1 obj + 80 classes
            const float stride_x = static_cast<float>(m_input_width) / static_cast<float>(grid_w);
            const float stride_y = static_cast<float>(m_input_height) / static_cast<float>(grid_h);

            // Standard YOLOv5 anchors for 640 input, selected by stride.
            static const float yolo5_anchors[3][3][2] =
            {
                {{10.0f, 13.0f}, {16.0f, 30.0f}, {33.0f, 23.0f}},
                {{30.0f, 61.0f}, {62.0f, 45.0f}, {59.0f, 119.0f}},
                {{116.0f, 90.0f}, {156.0f, 198.0f}, {373.0f, 326.0f}}
            };

            int anchor_set_idx = 0;
            if (stride_x >= 24.0f || stride_y >= 24.0f)
            {
                anchor_set_idx = 2;
            }
            else if (stride_x >= 12.0f || stride_y >= 12.0f)
            {
                anchor_set_idx = 1;
            }

            auto sigmoid = [](float x) -> float
            {
                return 1.0f / (1.0f + std::exp(-x));
            };

            auto maybe_sigmoid = [&](float x) -> float
            {
                // Some RKNN YOLOv5 exports already output [0..1] probabilities.
                // Apply sigmoid only for logit-like values.
                return (x < 0.0f || x > 1.0f) ? sigmoid(x) : x;
            };

            auto value_at_grid = [&](int anchor, int item, int gy, int gx) -> float
            {
                const int channel = anchor * values_per_anchor + item;
                const int index = (channel * grid_h + gy) * grid_w + gx;
                return value_at_linear(index);
            };

            [[maybe_unused]] int accepted_from_tensor = 0;

            #ifdef DDEBUG
            std::cout << _INFO_CONSOLE_TEXT << "Processing YOLOv5 grid [" << grid_h << "x" << grid_w
                      << "] with " << num_anchors << " anchors"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            #endif

            for (int anchor = 0; anchor < num_anchors; ++anchor)
            {
                for (int gy = 0; gy < grid_h; ++gy)
                {
                    for (int gx = 0; gx < grid_w; ++gx)
                    {
                        // Extract raw prediction values from NCHW tensor layout.
                        const float raw_x = value_at_grid(anchor, 0, gy, gx);
                        const float raw_y = value_at_grid(anchor, 1, gy, gx);
                        const float raw_w = value_at_grid(anchor, 2, gy, gx);
                        const float raw_h = value_at_grid(anchor, 3, gy, gx);
                        const float raw_obj = value_at_grid(anchor, 4, gy, gx);

                        const float objectness = maybe_sigmoid(raw_obj);
                        if (objectness < m_confidence_threshold)
                        {
                            continue;
                        }

                        // Find best class
                        int best_class = -1;
                        float best_class_score = 0.0f;
                        for (int c = 0; c < 80; ++c)
                        {
                            const float cls_score = maybe_sigmoid(value_at_grid(anchor, 5 + c, gy, gx));
                            if (cls_score > best_class_score)
                            {
                                best_class_score = cls_score;
                                best_class = c;
                            }
                        }

                        const float confidence = objectness * best_class_score;
                        if (confidence < m_confidence_threshold)
                        {
                            continue;
                        }

                        if (!classIndexAllowed(static_cast<size_t>(best_class)))
                        {
                            continue;
                        }

                        // YOLOv5 decode with anchors and strides.
                        const float sx = maybe_sigmoid(raw_x);
                        const float sy = maybe_sigmoid(raw_y);
                        const float sw = maybe_sigmoid(raw_w);
                        const float sh = maybe_sigmoid(raw_h);

                        const float anchor_w = yolo5_anchors[anchor_set_idx][anchor][0];
                        const float anchor_h = yolo5_anchors[anchor_set_idx][anchor][1];

                        const float cx_pixel = ((sx * 2.0f) - 0.5f + static_cast<float>(gx)) * stride_x;
                        const float cy_pixel = ((sy * 2.0f) - 0.5f + static_cast<float>(gy)) * stride_y;
                        const float w_pixel = (sw * 2.0f) * (sw * 2.0f) * anchor_w;
                        const float h_pixel = (sh * 2.0f) * (sh * 2.0f) * anchor_h;

                        // Sample-style scaling (input/original ratios).
                        const float scale_w = static_cast<float>(m_input_width) / static_cast<float>(std::max(1, original_width));
                        const float scale_h = static_cast<float>(m_input_height) / static_cast<float>(std::max(1, original_height));

                        int x = static_cast<int>((cx_pixel - (w_pixel * 0.5f)) / scale_w);
                        int y = static_cast<int>((cy_pixel - (h_pixel * 0.5f)) / scale_h);
                        int bw = static_cast<int>(w_pixel / scale_w);
                        int bh = static_cast<int>(h_pixel / scale_h);

                        x = std::max(0, std::min(x, original_width - 1));
                        y = std::max(0, std::min(y, original_height - 1));
                        bw = std::max(1, std::min(bw, original_width - x));
                        bh = std::max(1, std::min(bh, original_height - y));

                        ++accepted_from_tensor;

                        boxes.emplace_back(x, y, bw, bh);
                        scores.push_back(confidence);
                        class_ids.push_back(best_class);
                    }
                }
            }

            #ifdef DDEBUG
            std::cout << _INFO_CONSOLE_TEXT
                      << "YOLOv5 grid [" << grid_h << "x" << grid_w << "] accepted boxes=" << accepted_from_tensor
                      << " stride=(" << stride_x << "," << stride_y << ")"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            #endif
            continue;
        }
        else if (attr.n_dims == 3)
        {
            const int d1 = static_cast<int>(attr.dims[1]);
            const int d2 = static_cast<int>(attr.dims[2]);

            if (d1 == 300 && d2 == 6)
            {
                for (int i = 0; i < 300; ++i)
                {
                    const float x1 = value_at_linear(i * 6 + 0);
                    const float y1 = value_at_linear(i * 6 + 1);
                    const float x2 = value_at_linear(i * 6 + 2);
                    const float y2 = value_at_linear(i * 6 + 3);
                    const float confidence = value_at_linear(i * 6 + 4);
                    const int class_id = static_cast<int>(value_at_linear(i * 6 + 5));

                    if (confidence < m_confidence_threshold)
                    {
                        continue;
                    }

                    if (!classIndexAllowed(static_cast<size_t>(class_id)))
                    {
                        continue;
                    }

                    const float scale_x = static_cast<float>(original_width) / static_cast<float>(m_input_width);
                    const float scale_y = static_cast<float>(original_height) / static_cast<float>(m_input_height);

                    int x = static_cast<int>(x1 * scale_x);
                    int y = static_cast<int>(y1 * scale_y);
                    int bw = static_cast<int>((x2 - x1) * scale_x);
                    int bh = static_cast<int>((y2 - y1) * scale_y);

                    x = std::max(0, std::min(x, original_width - 1));
                    y = std::max(0, std::min(y, original_height - 1));
                    bw = std::max(1, std::min(bw, original_width - x));
                    bh = std::max(1, std::min(bh, original_height - y));

                    boxes.emplace_back(x, y, bw, bh);
                    scores.push_back(confidence);
                    class_ids.push_back(class_id);
                }
                continue;
            }
            else if (d1 >= 5 && d2 > 5)
            {
                channels = d1;
                num_boxes = d2;
                channel_first = true;
            }
            else if (d2 >= 5 && d1 > 5)
            {
                channels = d2;
                num_boxes = d1;
                channel_first = false;
            }
            else
            {
                // Neither axis can carry box + class channels (e.g.
                // [1,4,8400] = boxes only, class scores cut off) — the
                // model is a truncated export and can never produce a
                // detection.
                if (!m_warned_unsupported_layout)
                {
                    std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                              << "Truncated RKNN export: output has fewer than 5 channels "
                                 "(missing box or class data). Re-export the model with "
                                 "the full detection head."
                              << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    m_warned_unsupported_layout = true;
                }
                continue;
            }
        }
        else if (is_yolov5 && attr.n_dims == 2 && attr.dims[0] == 1 &&
                 (attr.dims[1] == 25200 || attr.dims[1] >= 2100000))
        {
            // YOLOv5 format: [1, 25200] with 85 channels per detection (normalized coordinates)
            // Or flattened: [1, 2142000] where 25200 * 85 = 2142000
            const int num_detections = (attr.dims[1] == 25200) ? 25200 : (attr.dims[1] / 85);
            #ifdef DDEBUG
            std::cout << _INFO_CONSOLE_TEXT << "Processing YOLOv5 with " << num_detections << " detections"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            #endif
            const int attr_total_values = static_cast<int>(attr.n_elems);
            const int element_size = is_float_output ? static_cast<int>(sizeof(float)) : static_cast<int>(sizeof(uint8_t));
            const int buffer_total_values = element_size > 0
                                                ? static_cast<int>(outputs[out_idx].size / static_cast<uint32_t>(element_size))
                                                : 0;
            const int total_values = (buffer_total_values > 0) ? buffer_total_values : attr_total_values;

            if (total_values <= 0)
            {
                continue;
            }

            // For YOLOv5, expect either:
            // - Packed format: [1, 25200, 85] -> total_values = 25200 * 85 = 2142000
            // - Flattened format: [1, 2142000] -> total_values = 2142000
            const int expected_total = num_detections * 85;
            if (total_values < expected_total)
            {
                if (!m_warned_unsupported_layout)
                {
                    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "YOLOv5: Insufficient data. Got "
                              << total_values << ", expected " << expected_total << " (25200 * 85)"
                              << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    m_warned_unsupported_layout = true;
                }
                continue;
            }

            const int channels_per_detection = total_values / num_detections;
            #ifdef DDEBUG
            std::cout << _INFO_CONSOLE_TEXT << "YOLOv5: " << num_detections << " detections, "
                      << channels_per_detection << " channels per detection"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            #endif

            auto sigmoid_flat = [](float x) -> float
            {
                return 1.0f / (1.0f + std::exp(-x));
            };

            auto maybe_sigmoid_flat = [&](float x) -> float
            {
                return (x < 0.0f || x > 1.0f) ? sigmoid_flat(x) : x;
            };

            [[maybe_unused]] int accepted_flat = 0;

            // YOLOv5: 4(bbox) + 1(objectness) + 80(classes) = 85
            for (int i = 0; i < num_detections; ++i)
            {
                const int base_offset = i * channels_per_detection;
                if ((base_offset + channels_per_detection) > total_values)
                {
                    break;
                }

                const float cx_raw = value_at_linear(base_offset + 0);
                const float cy_raw = value_at_linear(base_offset + 1);
                const float w_raw = value_at_linear(base_offset + 2);
                const float h_raw = value_at_linear(base_offset + 3);
                const float obj_raw = value_at_linear(base_offset + 4);

                // Handle both logits and already-sigmoid outputs.
                const float objectness = maybe_sigmoid_flat(obj_raw);

                // Find best class score
                int best_class = -1;
                float best_class_score = 0.0f;
                for (int c = 0; c < 80; ++c)
                {
                    const float cls_raw = value_at_linear(base_offset + 5 + c);
                    const float cls_score = maybe_sigmoid_flat(cls_raw);
                    if (cls_score > best_class_score)
                    {
                        best_class_score = cls_score;
                        best_class = c;
                    }
                }

                if (best_class < 0)
                {
                    continue;
                }

                const float confidence = objectness * best_class_score;
                if (confidence < m_confidence_threshold)
                {
                    continue;
                }

                if (!classIndexAllowed(static_cast<size_t>(best_class)))
                {
                    continue;
                }

                // Adaptive coordinate interpretation for flattened YOLOv5 exports:
                // - normalized [0..1]
                // - direct pixel values in model input space
                const bool normalized_coords =
                    (cx_raw >= 0.0f && cx_raw <= 1.0f) &&
                    (cy_raw >= 0.0f && cy_raw <= 1.0f) &&
                    (w_raw >= 0.0f && w_raw <= 1.5f) &&
                    (h_raw >= 0.0f && h_raw <= 1.5f);

                const float cx_pixel = normalized_coords ? (cx_raw * static_cast<float>(m_input_width)) : cx_raw;
                const float cy_pixel = normalized_coords ? (cy_raw * static_cast<float>(m_input_height)) : cy_raw;
                const float w_pixel = normalized_coords ? (w_raw * static_cast<float>(m_input_width)) : w_raw;
                const float h_pixel = normalized_coords ? (h_raw * static_cast<float>(m_input_height)) : h_raw;

                // Sample-style scaling (input/original ratios).
                const float scale_w = static_cast<float>(m_input_width) / static_cast<float>(std::max(1, original_width));
                const float scale_h = static_cast<float>(m_input_height) / static_cast<float>(std::max(1, original_height));

                int x = static_cast<int>((cx_pixel - (w_pixel * 0.5f)) / scale_w);
                int y = static_cast<int>((cy_pixel - (h_pixel * 0.5f)) / scale_h);
                int bw = static_cast<int>(w_pixel / scale_w);
                int bh = static_cast<int>(h_pixel / scale_h);

                x = std::max(0, std::min(x, original_width - 1));
                y = std::max(0, std::min(y, original_height - 1));
                bw = std::max(1, std::min(bw, original_width - x));
                bh = std::max(1, std::min(bh, original_height - y));

                ++accepted_flat;

                boxes.emplace_back(x, y, bw, bh);
                scores.push_back(confidence);
                class_ids.push_back(best_class);
            }

            #ifdef DDEBUG
            std::cout << _INFO_CONSOLE_TEXT << "YOLOv5 flattened accepted boxes=" << accepted_flat
                      << " out_of=" << num_detections
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            #endif
            continue;
        }
        else if (attr.n_dims == 2 && attr.dims[0] == 1 && attr.dims[1] == 8400)
        {
            // YOLO11/YOLO26 format: [1, 8400] with channels packed per detection (pixel coordinates)
            const int num_detections = 8400;
            const int attr_total_values = static_cast<int>(attr.n_elems);
            const int element_size = is_float_output ? static_cast<int>(sizeof(float)) : static_cast<int>(sizeof(uint8_t));
            const int buffer_total_values = element_size > 0
                                                ? static_cast<int>(outputs[out_idx].size / static_cast<uint32_t>(element_size))
                                                : 0;
            const int total_values = (buffer_total_values > 0) ? buffer_total_values : attr_total_values;

            if (total_values <= 0)
            {
                continue;
            }

            if (total_values < (num_detections * 6) || (total_values % num_detections) != 0)
            {
                if (!m_warned_unsupported_layout)
                {
                    if (total_values == num_detections)
                    {
                        // [1, 8400] single-channel: the export kept only one
                        // value per anchor (e.g. a ReduceMax of class scores).
                        // There are no box/class channels to decode - the model
                        // was exported with truncated output nodes; re-export
                        // with the detection head intact.
                        std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                                  << "Truncated RKNN export: output has only one value per anchor "
                                     "(no box/class channels). Re-export the model with the full "
                                     "detection head."
                                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    }
                    else
                    {
                        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Unsupported flattened output layout. n_elems="
                                  << total_values << ", attr_n_elems=" << attr_total_values
                                  << ", buffer_values=" << buffer_total_values
                                  << ", expected multiple of " << num_detections
                                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    }
                    m_warned_unsupported_layout = true;
                }
                continue;
            }

            const int channels_per_detection = total_values / num_detections;
            const bool has_objectness_flat = ((channels_per_detection - 5) == static_cast<int>(m_class_names.size()));
            const int class_offset_flat = has_objectness_flat ? 5 : 4;
            const int class_count_flat = channels_per_detection - class_offset_flat;
            if (class_count_flat <= 0)
            {
                continue;
            }

            // Flattened YOLO11/YOLO26 format: [1, 8400] with channels packed per detection (pixel coordinates)
            for (int i = 0; i < num_detections; ++i)
            {
                const int base_offset = i * channels_per_detection;
                if ((base_offset + channels_per_detection) > total_values)
                {
                    break;
                }

                // Extract center-based box coordinates (already in pixels)
                const float cx = value_at_linear(base_offset + 0);
                const float cy = value_at_linear(base_offset + 1);
                const float w = value_at_linear(base_offset + 2);
                const float h = value_at_linear(base_offset + 3);

                const float objectness = has_objectness_flat ? value_at_linear(base_offset + 4) : 1.0f;

                // Find best class score
                int best_class = -1;
                float best_class_score = 0.0f;
                for (int c = 0; c < class_count_flat; ++c)
                {
                    const float cls_score = value_at_linear(base_offset + class_offset_flat + c);
                    if (cls_score > best_class_score)
                    {
                        best_class_score = cls_score;
                        best_class = c;
                    }
                }

                if (best_class < 0)
                {
                    continue;
                }

                const float confidence = objectness * best_class_score;
                if (confidence < m_confidence_threshold)
                {
                    continue;
                }

                if (!classIndexAllowed(static_cast<size_t>(best_class)))
                {
                    continue;
                }

                const float scale_x = static_cast<float>(original_width) / static_cast<float>(m_input_width);
                const float scale_y = static_cast<float>(original_height) / static_cast<float>(m_input_height);

                int x = static_cast<int>((cx - (w * 0.5f)) * scale_x);
                int y = static_cast<int>((cy - (h * 0.5f)) * scale_y);
                int bw = static_cast<int>(w * scale_x);
                int bh = static_cast<int>(h * scale_y);

                x = std::max(0, std::min(x, original_width - 1));
                y = std::max(0, std::min(y, original_height - 1));
                bw = std::max(1, std::min(bw, original_width - x));
                bh = std::max(1, std::min(bh, original_height - y));

                boxes.emplace_back(x, y, bw, bh);
                scores.push_back(confidence);
                class_ids.push_back(best_class);
            }
            continue;
        }
        else
        {
            const int d_last = static_cast<int>(attr.dims[attr.n_dims - 1]);
            const int d_prev = static_cast<int>(attr.dims[attr.n_dims - 2]);
            channels = d_last;
            num_boxes = d_prev;
            channel_first = false;
        }

        if (channels < 6)
        {
            continue;
        }

        const bool has_objectness = ((channels - 5) == static_cast<int>(m_class_names.size()));
        const int class_offset = has_objectness ? 5 : 4;
        const int class_count = channels - class_offset;
        if (class_count <= 0)
        {
            continue;
        }

        auto value_at = [&](int box_index, int channel_index) -> float
        {
            if (channel_first)
            {
                return value_at_linear(channel_index * num_boxes + box_index);
            }
            return value_at_linear(box_index * channels + channel_index);
        };

        for (int i = 0; i < num_boxes; ++i)
        {
            const float cx = value_at(i, 0);
            const float cy = value_at(i, 1);
            const float w = value_at(i, 2);
            const float h = value_at(i, 3);

            const float objectness = has_objectness ? value_at(i, 4) : 1.0f;

            int best_class = -1;
            float best_class_score = 0.0f;
            for (int c = 0; c < class_count; ++c)
            {
                const float cls_score = value_at(i, class_offset + c);
                if (cls_score > best_class_score)
                {
                    best_class_score = cls_score;
                    best_class = c;
                }
            }

            if (best_class < 0)
            {
                continue;
            }

            const float confidence = objectness * best_class_score;
            if (confidence < m_confidence_threshold)
            {
                continue;
            }

            if (!classIndexAllowed(static_cast<size_t>(best_class)))
            {
                continue;
            }

            const float scale_x = static_cast<float>(original_width) / static_cast<float>(m_input_width);
            const float scale_y = static_cast<float>(original_height) / static_cast<float>(m_input_height);

            int x = static_cast<int>((cx - (w * 0.5f)) * scale_x);
            int y = static_cast<int>((cy - (h * 0.5f)) * scale_y);
            int bw = static_cast<int>(w * scale_x);
            int bh = static_cast<int>(h * scale_y);

            x = std::max(0, std::min(x, original_width - 1));
            y = std::max(0, std::min(y, original_height - 1));
            bw = std::max(1, std::min(bw, original_width - x));
            bh = std::max(1, std::min(bh, original_height - y));

            boxes.emplace_back(x, y, bw, bh);
            scores.push_back(confidence);
            class_ids.push_back(best_class);
        }
    }

    const std::vector<int> keep = nmsBoxes(boxes, scores, m_nms_threshold);
    std::vector<Json_de> detections;
    detections.reserve(keep.size());

    for (const int idx : keep)
    {
        const cv::Rect& b = boxes[idx];
        const int cls = class_ids[idx];
        const std::string class_name =
            (cls >= 0 && cls < static_cast<int>(m_class_names.size())) ? m_class_names[cls] : std::string("unknown");

        Json_de det;
        det["class_id"] = cls;
        det["class_name"] = class_name;
        det["confidence"] = scores[idx];

        det["px"] = b.x;
        det["py"] = b.y;
        det["pw"] = b.width;
        det["ph"] = b.height;

        det["x"] = static_cast<float>(b.x) / static_cast<float>(std::max(1, original_width));
        det["y"] = static_cast<float>(b.y) / static_cast<float>(std::max(1, original_height));
        det["w"] = static_cast<float>(b.width) / static_cast<float>(std::max(1, original_width));
        det["h"] = static_cast<float>(b.height) / static_cast<float>(std::max(1, original_height));

        detections.push_back(det);
    }

    return detections;
}

#endif // PERCEIVE_BACKEND_RKNN
