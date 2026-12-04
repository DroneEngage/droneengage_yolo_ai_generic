/***************************************************************************************
 *
 * Ported from droneengage_yolo_ai (yolo_ai.cpp), itself inspired by
 * [hailo-rpi5-yolov8] (https://github.com/bmharper/hailo-rpi5-yolov8).
 *
 * Compiled only when PERCEIVE_BACKEND_HAILO is defined (HailoRT present).
 * Difference from the original: instead of the best-box pick this backend
 * publishes EVERY detection of the frame as an observation (obs contract);
 * the NMS buffer -> obs mapping is the pure hailo_nms_obs.hpp helpers.
 *
 ***************************************************************************************/

#ifdef PERCEIVE_BACKEND_HAILO

#include <chrono>
#include <iostream>
#include <vector>
#include <string>
#include <algorithm>
#include <memory>
#include <cmath>
#include <opencv2/opencv.hpp>
#include "../../../helpers/colors.hpp"
#include "../../../de_common/helpers/helpers.hpp"
#include "../../../defines.hpp"

#include <hailo/hailort.hpp>
#include <hailo/hailort_common.hpp>
#include <hailo/vdevice.hpp>
#include <hailo/infer_model.hpp>

#include "../../../de_common/de_databus/messages.hpp"

// Headers for V4L2
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>

#include "../../video.hpp"
#include "hailo_nms_obs.hpp"
#include "hailo_backend.hpp"

using namespace de::perceive::hailo;
using hailort::VDevice;
using hailort::InferModel;
using hailort::ConfiguredInferModel;
using hailort::MemoryView;
using hailort::AsyncInferCompletionInfo;
using hailort::AsyncInferJob;

// Bookkeeping for one bound output tensor (ported from output_tensor.hpp).
struct OutTensor {
    uint8_t*               data;
    std::string            name;
    hailo_quant_info_t     quant_info;
    hailo_3d_image_shape_t shape;
    hailo_format_t         format;

    OutTensor(uint8_t* data, const std::string& name, const hailo_quant_info_t& quant_info,
              const hailo_3d_image_shape_t& shape, hailo_format_t format)
        : data(data), name(name), quant_info(quant_info), shape(shape), format(format) {
    }
};

bool CHailoBackend::init(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink)
{
    // CA-0087: source=framebus reads a de_capture channel socket (the same
    // CFrameBusChannelCapture the onnx backend uses). V4L2 stays for
    // development only.
    m_source_is_frame_bus = !config.frame_bus_socket.empty();
    m_frame_bus_socket = config.frame_bus_socket;

    m_config = config;
    m_sink = sink;
    m_class_names = config.class_names;
    m_source_video_device = config.source_video_device;
    m_output_video_device = config.output_video_device;
    m_hef_model_path = config.model_path;
    m_de_camera_draw = config.de_camera_draw;
    m_overlay_frames_between_updates = config.overlay_frames_between_updates <= 0 ? 1 : config.overlay_frames_between_updates;
    m_exit_thread = true;
    m_is_detection_active = false;
    m_object_found = false;
    m_overlay_shapes_drawn = false;
    {
        std::lock_guard<std::mutex> lock(m_allowed_class_indices_mutex);
        m_allowed_class_indices.clear();
    }

    return true;
}

bool CHailoBackend::uninit()
{
    stop();
    return true;
}

void CHailoBackend::detect()
{
    m_is_detection_active = true;

    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_ENABLED);
    }
}

void CHailoBackend::pause()
{
    std::cout << "pause" << std::endl;
    m_is_detection_active = false;
    clearCameraOverlayShapes();

    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_DISABLED);
    }
}

void CHailoBackend::stop()
{
    if (m_exit_thread) return;
    m_exit_thread = true;
    m_is_detection_active = false;
    clearCameraOverlayShapes();

    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_DISABLED);
    }
}

void CHailoBackend::clearCameraOverlayShapes()
{
    if (m_overlay_shapes_drawn && m_sink != nullptr)
    {
        m_sink->onOverlayRemove();
    }
    m_overlay_shapes_drawn = false;
}

void CHailoBackend::loadAllowedClassIndices(const Json_de& json_array)
{
    std::set<size_t> allowed_class_indices;
    if (json_array.is_array()) {
        for (const auto& item : json_array) {
            if (item.is_number_integer()) {
                allowed_class_indices.insert(item.get<size_t>());
            } else {
                std::cerr << "Warning: Non-integer value found in class index list. Skipping." << std::endl;
            }
        }
    } else {
        std::cerr << "Error: Provided JSON for class indices is not an array." << std::endl;
    }

    std::lock_guard<std::mutex> lock(m_allowed_class_indices_mutex);
    m_allowed_class_indices = std::move(allowed_class_indices);
}

void CHailoBackend::publishOverlay(Json_de& overlay_list, const int best_overlay_index, const uint64_t frame_counter)
{
    // Detection boxes are drawn by de_camera's overlay library on
    // the streamed frame instead of painting them on the output
    // frame. Sent on the messaging cadence; every update is a
    // full SET_SHAPE batch so de_camera recovers the shapes after
    // a restart or a CLEAR.
    const bool should_skip_overlay = (frame_counter % (uint64_t) m_overlay_frames_between_updates) != 0;
    if (should_skip_overlay || m_sink == nullptr) return;

    if (!overlay_list.empty()) {
        if (best_overlay_index >= 0) {
            overlay_list[best_overlay_index]["best"] = true;
        }
        m_sink->onOverlayDetections(overlay_list);
        m_overlay_shapes_drawn = true;
    } else {
        clearCameraOverlayShapes();
    }
}

int CHailoBackend::run()
{
    using namespace std::literals::chrono_literals;

    m_exit_thread = false;

    // --- HailoRT Initialization ---
    auto vdevice_exp = VDevice::create();
    if (!vdevice_exp) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to create vdevice: " << vdevice_exp.status() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return vdevice_exp.status();
    }
    std::unique_ptr<VDevice> vdevice = vdevice_exp.release();

    auto infer_model_exp = vdevice->create_infer_model(m_hef_model_path);
    if (!infer_model_exp) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to create infer model from HEF " << m_hef_model_path << ": " << infer_model_exp.status() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return infer_model_exp.status();
    }
    std::shared_ptr<InferModel> infer_model = infer_model_exp.release();

    infer_model->set_hw_latency_measurement_flags(HAILO_LATENCY_MEASURE);
    infer_model->output()->set_nms_score_threshold(m_confidence_threshold);
    infer_model->output()->set_nms_iou_threshold(m_nms_iou_threshold);

    if (infer_model->inputs().empty()) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Model has no input layers." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return HAILO_UNINITIALIZED;
    }
    const auto& input_layer_shape = infer_model->inputs()[0].shape();
    int nnWidth = input_layer_shape.width;
    int nnHeight = input_layer_shape.height;

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Network Input Resolution: " << _INFO_CONSOLE_TEXT << nnWidth << "x" << nnHeight << _NORMAL_CONSOLE_TEXT_ << std::endl;

    auto configured_infer_model_exp = infer_model->configure();
    if (!configured_infer_model_exp) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to configure infer model: " << configured_infer_model_exp.status() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return configured_infer_model_exp.status();
    }
    std::shared_ptr<ConfiguredInferModel> configured_infer_model =
        std::make_shared<ConfiguredInferModel>(configured_infer_model_exp.release());

    auto bindings_exp = configured_infer_model->create_bindings();
    if (!bindings_exp) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to create bindings: " << bindings_exp.status() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return bindings_exp.status();
    }
    ConfiguredInferModel::Bindings bindings = bindings_exp.release();

    const std::string& input_name = infer_model->get_input_names()[0];
    size_t input_frame_size = infer_model->input(input_name)->get_frame_size();
    fprintf(stderr, "Input tensor name: %s, frame size: %zu bytes (for %dx%d input)\n", input_name.c_str(), input_frame_size, nnWidth, nnHeight);

    // --- Frame input ---
    cv::VideoCapture video_capture;
    int original_frame_width = 0;
    int original_frame_height = 0;
    int video_fd = -1;
    cv::Mat yuv_output_frame;
    size_t output_yuv_frame_size = 0;

    if (m_source_is_frame_bus) {
        // CA-0087: a de_capture channel socket replaces V4L2. A failed
        // connect is not fatal - the bus may come up after the module and
        // read() reconnects. No V4L2 output device either: boxes reach
        // de_camera through the overlay (de_camera_draw). The frame size
        // is known only per frame, so the box scale is taken per frame.
        std::cout << _INFO_CONSOLE_TEXT << "Connecting to frame bus channel: " << _LOG_CONSOLE_BOLD_TEXT
                  << m_frame_bus_socket << _NORMAL_CONSOLE_TEXT_ << std::endl;
        if (!m_frame_bus_capture.open(m_frame_bus_socket, 0, 0)) {
            std::cout << _LOG_CONSOLE_BOLD_TEXT << "frame bus not reachable yet - capture loop will retry"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    } else {
    // --- OpenCV Camera Initialization (development only) ---
    if (!video_capture.open(m_source_video_device.c_str(), cv::CAP_V4L2)) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to open camera " << m_source_video_device << " with V4L2 backend" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return 1;
    }

    video_capture.set(cv::CAP_PROP_FPS, 30);
    video_capture.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));

    original_frame_width = static_cast<int>(video_capture.get(cv::CAP_PROP_FRAME_WIDTH));
    original_frame_height = static_cast<int>(video_capture.get(cv::CAP_PROP_FRAME_HEIGHT));
    double actual_fps = video_capture.get(cv::CAP_PROP_FPS);
    UNUSED(actual_fps);
    if (original_frame_width == 0 || original_frame_height == 0) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to get camera resolution from " << m_source_video_device << _NORMAL_CONSOLE_TEXT_ << std::endl;
        video_capture.release();
        return 1;
    }

    if (original_frame_width < nnWidth || original_frame_height < nnHeight) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Info: Original camera resolution (" << _INFO_CONSOLE_BOLD_TEXT << original_frame_width << _LOG_CONSOLE_BOLD_TEXT << "x" << _INFO_CONSOLE_BOLD_TEXT << original_frame_height << _ERROR_CONSOLE_BOLD_TEXT_
            << ") is smaller than AI network input " << _INFO_CONSOLE_BOLD_TEXT << "(" << _INFO_CONSOLE_BOLD_TEXT << nnWidth << _LOG_CONSOLE_BOLD_TEXT << "x" << _INFO_CONSOLE_BOLD_TEXT << nnHeight << "). AI input will be upscaled. " <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
    } else if (original_frame_width != nnWidth || original_frame_height != nnHeight) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Info: Original camera resolution (" << _INFO_CONSOLE_BOLD_TEXT << original_frame_width << _LOG_CONSOLE_BOLD_TEXT << "x" << _INFO_CONSOLE_BOLD_TEXT << original_frame_height << _ERROR_CONSOLE_BOLD_TEXT_
            << ") differs from AI network input (" << _INFO_CONSOLE_BOLD_TEXT << nnWidth << _LOG_CONSOLE_BOLD_TEXT << "x" << _INFO_CONSOLE_BOLD_TEXT << nnHeight << "). Frame will be resized for AI. " <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    // --- V4L2 Output Device Initialization ---
    video_fd = open(m_output_video_device.c_str(), O_WRONLY | O_NONBLOCK);
    if (video_fd < 0) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to open virtual video device " << m_output_video_device << ": " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        video_capture.release();
        return 1;
    }
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_<< "Successfully opened virtual video device: " << _LOG_CONSOLE_BOLD_TEXT << m_output_video_device << _NORMAL_CONSOLE_TEXT_ << std::endl;

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    fmt.fmt.pix.width = static_cast<__u32>(original_frame_width);
    fmt.fmt.pix.height = static_cast<__u32>(original_frame_height);
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;  // YUV420 planar (I420)
    fmt.fmt.pix.field = V4L2_FIELD_NONE;            // Progressive scan
    fmt.fmt.pix.bytesperline = static_cast<__u32>(original_frame_width); // Stride of the Y plane
    fmt.fmt.pix.sizeimage = (static_cast<__u32>(original_frame_width) * static_cast<__u32>(original_frame_height) * 3) / 2;

    if (de::tracker::CVideo::xioctl(video_fd, VIDIOC_S_FMT, &fmt) < 0) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to set video format on " << m_output_video_device << ": " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        close(video_fd);
        video_capture.release();
        return 1;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_<< "Successfully set format for " << m_output_video_device << ":" << _INFO_CONSOLE_BOLD_TEXT << fmt.fmt.pix.width << _LOG_CONSOLE_BOLD_TEXT << "x" << _INFO_CONSOLE_BOLD_TEXT << fmt.fmt.pix.height << _LOG_CONSOLE_BOLD_TEXT << " pixformat YUV420" << _NORMAL_CONSOLE_TEXT_ <<  std::endl;

    yuv_output_frame.create(original_frame_height * 3 / 2, original_frame_width, CV_8UC1); // YUV420 size
    output_yuv_frame_size = (static_cast<size_t>(original_frame_width) * original_frame_height * 3) / 2;
    } // end V4L2 input/output setup

    // Pre-allocate Mats outside the loop to avoid reallocations.
    cv::Mat original_bgr_frame;
    cv::Mat nn_input_rgb_frame(nnHeight, nnWidth, CV_8UC3); // Directly allocate for RGB to avoid an intermediate BGR.

    // Scale factors for converting normalized coordinates; on the frame
    // bus they follow each frame's size (set in the loop).
    float scale_x = static_cast<float>(original_frame_width);
    float scale_y = static_cast<float>(original_frame_height);

    std::vector<std::vector<uint8_t>> pre_allocated_output_buffers;
    pre_allocated_output_buffers.reserve(infer_model->get_output_names().size());
    for (const auto& output_name_str : infer_model->get_output_names()) {
        size_t output_size = infer_model->output(output_name_str)->get_frame_size();
        pre_allocated_output_buffers.emplace_back(output_size);
    }

    std::vector<OutTensor> output_tensors;
    output_tensors.reserve(infer_model->get_output_names().size());

    for (size_t i = 0; i < infer_model->get_output_names().size(); ++i) {
        const auto& output_name_str = infer_model->get_output_names()[i];
        uint8_t* output_buffer_ptr = pre_allocated_output_buffers[i].data();
        size_t output_size = pre_allocated_output_buffers[i].size();
        auto status = bindings.output(output_name_str)->set_buffer(MemoryView(output_buffer_ptr, output_size));
        if (status != HAILO_SUCCESS) {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to set output buffer for " << output_name_str << ": " << status << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return status;
        }
        const auto quant = infer_model->output(output_name_str)->get_quant_infos();
        const auto shape = infer_model->output(output_name_str)->shape();
        const auto format = infer_model->output(output_name_str)->format();
        output_tensors.emplace_back(output_buffer_ptr, output_name_str, quant[0], shape, format);
    }

    uint64_t frame_counter = 0;

    // Main processing loop
    while (!m_exit_thread) {
        auto start_time = std::chrono::high_resolution_clock::now();

        // Capture frame
        uint64_t tm_capture = 0;
        if (m_source_is_frame_bus) {
            // read() waits on the ring's write_seq and reconnects (with
            // its own backoff) when the manager closes the socket - false
            // is one failed read, like an empty V4L2 read.
            if (!m_frame_bus_capture.read(original_bgr_frame, tm_capture) || original_bgr_frame.empty()) {
                continue;
            }
            scale_x = static_cast<float>(original_bgr_frame.cols);
            scale_y = static_cast<float>(original_bgr_frame.rows);
        } else {
            if (!video_capture.read(original_bgr_frame) || original_bgr_frame.empty()) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to capture frame or end of stream." << _NORMAL_CONSOLE_TEXT_ << std::endl;
                continue;
            }
            tm_capture = get_time_usec_monotonic();
        }

        // AI processing (when active)
        if (m_is_detection_active) {
            // Resize for neural network input
            cv::resize(original_bgr_frame, nn_input_rgb_frame, cv::Size(nnWidth, nnHeight));

            // Set input buffer (must be inside loop as input changes per frame)
            auto status = bindings.input(input_name)->set_buffer(MemoryView(nn_input_rgb_frame.data, input_frame_size));
            if (status != HAILO_SUCCESS) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to set input memory buffer: " << status << _NORMAL_CONSOLE_TEXT_ << std::endl;
                break;
            }

            // Run inference
            status = configured_infer_model->wait_for_async_ready(1s);
            if (status != HAILO_SUCCESS) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to wait for async ready - " << status << _NORMAL_CONSOLE_TEXT_ << std::endl;
                break;
            }

            auto job_exp = configured_infer_model->run_async(bindings, [](const AsyncInferCompletionInfo&){});
            if (!job_exp) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to start async job: " << job_exp.status() << _NORMAL_CONSOLE_TEXT_ << std::endl;
                break;
            }
            AsyncInferJob job = job_exp.release();

            status = job.wait(1s);
            if (status != HAILO_SUCCESS) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to wait for job completion: " << status << _NORMAL_CONSOLE_TEXT_ << std::endl;
                break;
            }

            // Post-processing
            const bool nmsOnHailo = !infer_model->outputs().empty() && infer_model->outputs()[0].is_nms();
            if (nmsOnHailo) {
                if (output_tensors.empty()) {
                    std::cerr << "Error: No output tensors received from Hailo." << std::endl;
                    break;
                }

                const OutTensor& out = output_tensors[0];
                size_t nms_output_byte_size = infer_model->output(out.name)->get_frame_size();
                const size_t num_classes = static_cast<size_t>(out.shape.height);

                std::vector<HailoNmsDetection> detections;
                std::string parse_err;
                const std::set<size_t> allowed_class_indices = allowedClassIndices();
                if (!parseHailoNmsOutput(out.data, nms_output_byte_size, num_classes,
                                         allowed_class_indices, m_confidence_threshold,
                                         detections, parse_err)) {
                    std::cerr << "Error: " << parse_err << std::endl;
                    break;
                }

                // Observations out: every detection of the frame
                de::ai::ObservationFrame obs_frame;
                obs_frame.cam_id = m_config.cam_id;
                obs_frame.tm_capture = static_cast<int64_t>(tm_capture);
                hailoNmsToObservations(detections, m_class_names, obs_frame);
                if (m_sink != nullptr) {
                    m_sink->onObservations(obs_frame);
                }

                const bool object_found = !obs_frame.obs.empty();
                if (object_found != m_object_found) {
                    m_object_found = object_found;
                    if (m_sink != nullptr) {
                        m_sink->onDetectionStatus(object_found ? TrackingTarget_STATUS_AI_Recognition_DETECTED
                                                               : TrackingTarget_STATUS_AI_Recognition_LOST);
                    }
                }

                // Overlay batch + optional on-frame drawing
                Json_de overlay_list = Json_de::array();
                int best_overlay_index = -1;
                float best_confidence = -1.0f;

                for (const HailoNmsDetection& detection : detections) {
                    const float xmin_norm = detection.xmin;
                    const float ymin_norm = detection.ymin;
                    const float xmax_norm = detection.xmax;
                    const float ymax_norm = detection.ymax;

                    const int x1 = static_cast<int>(xmin_norm * scale_x);
                    const int y1 = static_cast<int>(ymin_norm * scale_y);
                    const int x2 = static_cast<int>(xmax_norm * scale_x);
                    const int y2 = static_cast<int>(ymax_norm * scale_y);

                    const std::string label_text =
                        (detection.class_index < m_class_names.size()) ?
                            cv::format("%s: %.2f", m_class_names[detection.class_index].c_str(), detection.confidence) :
                            cv::format("Class %zu: %.2f", detection.class_index, detection.confidence);

                    if (!m_de_camera_draw) {
                        int baseline = 0;
                        cv::getTextSize(label_text, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
                        cv::rectangle(original_bgr_frame, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(0, 200, 0), 2);
                        cv::putText(original_bgr_frame, label_text, cv::Point(x1, y1 - 5),
                                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1);
                    }

                    overlay_list.push_back({
                        {"x", roundToPrecision(xmin_norm, 3)},
                        {"y", roundToPrecision(ymin_norm, 3)},
                        {"w", roundToPrecision(xmax_norm - xmin_norm, 3)},
                        {"h", roundToPrecision(ymax_norm - ymin_norm, 3)},
                        {"label", label_text},
                        {"best", false}
                    });
                    if (detection.confidence > best_confidence) {
                        best_confidence = detection.confidence;
                        best_overlay_index = (int) overlay_list.size() - 1;
                    }
                }

                if (m_de_camera_draw) {
                    publishOverlay(overlay_list, best_overlay_index, frame_counter);
                }
            } else {
                std::cout << "Info: NMS on CPU is not implemented or NMS output structure is different." << std::endl;
            }
        } // End of AI processing block

        // Convert to YUV420p and write to virtual device (V4L2 output,
        // development only - the frame bus path has no output device)
        if (video_fd >= 0) {
        cv::cvtColor(original_bgr_frame, yuv_output_frame, cv::COLOR_BGR2YUV_I420);
        if (yuv_output_frame.isContinuous() && yuv_output_frame.total() * yuv_output_frame.elemSize() == output_yuv_frame_size) {
            const ssize_t bytes_written = write(video_fd, yuv_output_frame.data, output_yuv_frame_size);
            if (bytes_written < 0) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: Failed to write frame to V4L2 device " << m_output_video_device << ": " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    std::cerr << _INFO_CONSOLE_TEXT << "Warning: Virtual device " << m_output_video_device << " buffer full? Try reading from it." << _NORMAL_CONSOLE_TEXT_ << std::endl;
                } else {
                    break;
                }
            }
        } else {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: YUV output frame is not continuous or has unexpected size." << _NORMAL_CONSOLE_TEXT_ << std::endl;
            break;
        }
        } // end V4L2 output write

        auto end_time = std::chrono::high_resolution_clock::now();
        auto elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

        #ifdef DDEBUG
        if (frame_counter % 10 == 0) {
            std::cout << _INFO_CONSOLE_BOLD_TEXT << "Elapsed: " << _LOG_CONSOLE_BOLD_TEXT << elapsed_time.count() << "ms" << std::endl;
        }
        #endif
        ++frame_counter;
    } // End of while loop

    // --- Cleanup ---
    #ifdef DDEBUG
    fprintf(stderr, "Exiting application...\n");
    #endif

    if (video_fd >= 0) {
        close(video_fd);
        video_fd = -1;
        #ifdef DDEBUG
        fprintf(stderr, "Closed virtual video device %s\n", m_output_video_device.c_str());
        #endif
    }

    m_frame_bus_capture.close();

    if (video_capture.isOpened()) {
        video_capture.release();
        #ifdef DDEBUG
        fprintf(stderr, "Released OpenCV camera capture %s\n", m_source_video_device.c_str());
        #endif
    }

    return 0;
}

#endif // PERCEIVE_BACKEND_HAILO
