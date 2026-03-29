#include <iostream>
#include <sstream>
#include <algorithm>
#include <fstream>
#include <numeric>
#include <cstring>
#include <thread>
#include <chrono>
#include "../helpers/colors.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "yolo_generic_rknn_detector.hpp"

using namespace de::yolo_generic_rknn;

CYOLOGenericRKNNDetector::~CYOLOGenericRKNNDetector()
{
    if (!m_exit_thread)
    {
        uninit();
    }
}

bool CYOLOGenericRKNNDetector::init(const std::string& cam_path,
                                    const std::string& model_path,
                                    const std::string& virtual_device_path,
                                    std::vector<std::string>& classNames,
                                    CCallBack_YOLOGenericRKNN* callback)
{
    m_source_video_device = cam_path;
    m_model_path = model_path;
    m_output_video_device = virtual_device_path;
    m_class_names = classNames;
    m_callback = callback;
    m_exit_thread = false;

#ifdef RKNN_RUNTIME_AVAILABLE
    m_rknn_ready = false;
    m_rknn_ctx = 0;
    m_rknn_outputs.clear();
    m_warned_unsupported_layout = false;
#endif

    std::cout << _INFO_CONSOLE_TEXT << "Initializing RKNN detector with model: "
              << _LOG_CONSOLE_BOLD_TEXT << m_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;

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

#ifdef RKNN_RUNTIME_AVAILABLE
    if (!initRKNNRuntime())
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize RKNN runtime from model: "
                  << m_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "RKNN runtime support detected at build-time." << _NORMAL_CONSOLE_TEXT_ << std::endl;
#else
    std::cout << _INFO_CONSOLE_TEXT << "RKNN runtime not linked. Running in skeleton passthrough mode." << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

    return true;
}

bool CYOLOGenericRKNNDetector::uninit()
{
    m_exit_thread = true;
    m_is_detection_active = false;

#ifdef RKNN_RUNTIME_AVAILABLE
    if (m_rknn_ctx != 0)
    {
        rknn_destroy(m_rknn_ctx);
        m_rknn_ctx = 0;
        m_rknn_ready = false;
    }
    m_rknn_outputs.clear();
    m_warned_unsupported_layout = false;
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

int CYOLOGenericRKNNDetector::run()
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
            else if (m_video_writer.isOpened())
            {
                m_video_writer.write(frame);
            }
        }
        else if (m_video_writer.isOpened())
        {
            m_video_writer.write(frame);
        }
    }

    return 0;
}

void CYOLOGenericRKNNDetector::detect()
{
    m_is_detection_active = true;
    m_track_process_counter = 0;
    m_message_counter = 0;

    if (m_callback != nullptr)
    {
        m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_ENABLED);
    }
}

void CYOLOGenericRKNNDetector::pause()
{
    m_is_detection_active = false;
    m_track_process_counter = 0;
    m_message_counter = 0;

    if (m_callback != nullptr)
    {
        m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_DISABLED);
    }
}

void CYOLOGenericRKNNDetector::stop()
{
    m_is_detection_active = false;
    m_exit_thread = true;
}

void CYOLOGenericRKNNDetector::loadAllowedClassIndices(const Json_de& json_array)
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
}

void CYOLOGenericRKNNDetector::setAdvancedTrackingParameters(const int frames_to_skip_between_messages,
                                                             const int frame_to_skip_between_track_process)
{
    m_frames_to_skip_between_messages = std::max(1, frames_to_skip_between_messages);
    m_frame_to_skip_between_track_process = std::max(1, frame_to_skip_between_track_process);
}

void CYOLOGenericRKNNDetector::processFrame(cv::Mat& frame)
{
    std::vector<Json_de> detections;

#ifdef RKNN_RUNTIME_AVAILABLE
    if (m_rknn_ready)
    {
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
        }
        else
        {
            ret = rknn_run(m_rknn_ctx, nullptr);
            if (ret < 0)
            {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "rknn_run failed: " << ret << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
            else
            {
                ret = rknn_outputs_get(m_rknn_ctx, m_io_num.n_output, m_rknn_outputs.data(), nullptr);
                if (ret < 0)
                {
                    std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "rknn_outputs_get failed: " << ret << _NORMAL_CONSOLE_TEXT_ << std::endl;
                }
                else
                {
                    detections = postprocessOutput(m_rknn_outputs, frame.cols, frame.rows);
                    drawDetections(frame, detections);
                    sendDetectionsCallback(detections);
                }

                rknn_outputs_release(m_rknn_ctx, m_io_num.n_output, m_rknn_outputs.data());
            }
        }
    }
#else
    (void)detections;
#endif

    if (m_video_writer.isOpened())
    {
        m_video_writer.write(frame);
    }
}

void CYOLOGenericRKNNDetector::drawDetections(cv::Mat& frame, const std::vector<Json_de>& detections)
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

void CYOLOGenericRKNNDetector::sendDetectionsCallback(const std::vector<Json_de>& detections)
{
    if (detections.empty())
    {
        if (m_object_found)
        {
            m_object_found = false;
            if (m_callback) m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_LOST);
        }
        return;
    }

    if (!m_object_found)
    {
        m_object_found = true;
        if (m_callback) m_callback->onTrackStatusChanged(TrackingTarget_STATUS_AI_Recognition_DETECTED  );
    }

#ifdef DDEBUG
    std::cout << _INFO_CONSOLE_TEXT << "Objects detected: ";
    for (size_t i = 0; i < detections.size(); ++i)
    {
        const auto& det = detections[i];
        std::string class_name = (det.contains("class_name")) ? det["class_name"].get<std::string>() : "unknown";
        std::cout << _LOG_CONSOLE_BOLD_TEXT << class_name << _NORMAL_CONSOLE_TEXT_;
        if (i < detections.size() - 1) std::cout << ", ";
    }
    std::cout << std::endl;
#endif

    if (m_callback)
    {
        m_callback->onTrack(detections);
        
        const auto best_it = std::max_element(
            detections.begin(),
            detections.end(),
            [](const Json_de& lhs, const Json_de& rhs)
            {
                const float lc = lhs.contains("confidence") ? lhs["confidence"].get<float>() : 0.0f;
                const float rc = rhs.contains("confidence") ? rhs["confidence"].get<float>() : 0.0f;
                return lc < rc;
            }
        );

        if (best_it != detections.end())
        {
            m_callback->onBestObject(*best_it);
        }
    }
}

std::vector<int> CYOLOGenericRKNNDetector::nmsBoxes(const std::vector<cv::Rect>& boxes,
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

#ifdef RKNN_RUNTIME_AVAILABLE
bool CYOLOGenericRKNNDetector::initRKNNRuntime()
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

std::vector<Json_de> CYOLOGenericRKNNDetector::postprocessOutput(const std::vector<rknn_output>& outputs,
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

        if (attr.n_dims == 3)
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

                    if (!m_allowed_class_indices.empty() &&
                        m_allowed_class_indices.find(static_cast<size_t>(class_id)) == m_allowed_class_indices.end())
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
                continue;
            }
        }
        else if (attr.n_dims == 2 && attr.dims[0] == 1 && attr.dims[1] == 8400)
        {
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
                    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Unsupported flattened output layout. n_elems="
                              << total_values << ", attr_n_elems=" << attr_total_values
                              << ", buffer_values=" << buffer_total_values
                              << ", expected multiple of " << num_detections
                              << _NORMAL_CONSOLE_TEXT_ << std::endl;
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

            // Flattened YOLO format: [1, 8400] with channels packed per detection.
            for (int i = 0; i < num_detections; ++i)
            {
                const int base_offset = i * channels_per_detection;
                if ((base_offset + channels_per_detection) > total_values)
                {
                    break;
                }
                
                // Extract center-based box coordinates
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
                
                if (!m_allowed_class_indices.empty() &&
                    m_allowed_class_indices.find(static_cast<size_t>(best_class)) == m_allowed_class_indices.end())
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

            if (!m_allowed_class_indices.empty() &&
                m_allowed_class_indices.find(static_cast<size_t>(best_class)) == m_allowed_class_indices.end())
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
#endif
