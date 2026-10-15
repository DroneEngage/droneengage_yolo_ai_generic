/**
 * @brief IMX500/UDP-AI perceive backend. Ports the UDP_AI_DETECTION path of
 * droneengage_yolo_ai (yolo_ai_main.cpp::onReceive) onto the obs contract:
 * every received detection becomes an observation with real cls/conf/box.
 */

#include <algorithm>
#include <iostream>

#include "../../../helpers/colors.hpp"
#include "../../../de_common/helpers/helpers.hpp"
#include "../../../de_common/de_databus/messages.hpp"

#include "imx500_udp_backend.hpp"

using namespace de::perceive::imx500_udp;

bool CImx500UdpBackend::init(const de::perceive::BackendConfig& config, de::perceive::IObservationSink* sink)
{
    m_config = config;
    m_sink = sink;
    m_class_names = config.class_names;
    m_de_camera_draw = config.de_camera_draw;
    m_overlay_frames_between_updates = config.overlay_frames_between_updates <= 0 ? 1 : config.overlay_frames_between_updates;
    m_exit_thread = false;
    m_is_detection_active = false;
    m_object_found = false;
    m_overlay_shapes_drawn = false;
    m_overlay_send_counter = 0;
    {
        std::lock_guard<std::mutex> lock(m_allowed_class_indices_mutex);
        m_allowed_class_indices.clear();
    }

    try
    {
        m_receiver.init(config.external_ai_feed_port, [this](ParsedDetection detection) {
            this->processDetection(detection);
        });
    }
    catch (const std::exception& e)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "imx500_udp receiver init failed: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "imx500_udp backend listening on UDP port "
              << _INFO_CONSOLE_BOLD_TEXT << m_receiver.boundPort() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true;
}

bool CImx500UdpBackend::uninit()
{
    stop();
    return true;
}

/**
 * Capture is already threaded inside the receiver; run() only has to keep
 * the backend alive until stop().
 */
int CImx500UdpBackend::run()
{
    std::unique_lock<std::mutex> lock(m_wait_mutex);
    m_wait_cv.wait(lock, [this]{ return m_exit_thread; });
    return 0;
}

void CImx500UdpBackend::stop()
{
    {
        std::lock_guard<std::mutex> lock(m_wait_mutex);
        if (m_exit_thread) return;
        m_exit_thread = true;
    }
    m_is_detection_active = false;
    clearCameraOverlayShapes();
    // stop() is the module-level teardown (perceive_main never calls
    // uninit); release the socket + receiver thread here.
    m_receiver.uninit();
    m_wait_cv.notify_all();

    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_DISABLED);
    }
}

void CImx500UdpBackend::detect()
{
    m_is_detection_active = true;
    m_overlay_send_counter = 0;

    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_ENABLED);
    }
}

void CImx500UdpBackend::pause()
{
    m_is_detection_active = false;
    m_object_found = false;
    clearCameraOverlayShapes();

    if (m_sink != nullptr)
    {
        m_sink->onDetectionStatus(TrackingTarget_STATUS_AI_Recognition_DISABLED);
    }
}

void CImx500UdpBackend::clearCameraOverlayShapes()
{
    if (m_overlay_shapes_drawn && m_sink != nullptr)
    {
        m_sink->onOverlayRemove();
    }
    m_overlay_shapes_drawn = false;
}

void CImx500UdpBackend::loadAllowedClassIndices(const Json_de& json_array)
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

void CImx500UdpBackend::processDetection(const ParsedDetection& detection)
{
    if (m_sink == nullptr || !m_is_detection_active) return;

    // Class filter: empty list = every class.
    if (!classIndexAllowed(static_cast<size_t>(detection.category)))
    {
        return;
    }

    de::ai::ObservationFrame frame;
    frame.cam_id = m_config.cam_id;
    frame.tm_capture = static_cast<int64_t>(get_time_usec_monotonic());

    const bool has_box = (detection.width > 0.0 && detection.height > 0.0);

    if (has_box)
    {
        de::ai::Observation o;

        // keep the box inside [0..1] against noise at the frame border
        o.x = std::max(0.0, std::min(1.0, detection.x));
        o.y = std::max(0.0, std::min(1.0, detection.y));
        o.w = std::min(detection.width, 1.0 - o.x);
        o.h = std::min(detection.height, 1.0 - o.y);
        if (o.w <= 0.0 || o.h <= 0.0) return;

        o.conf = std::max(0.0, std::min(1.0, (double) detection.confidence));

        o.has_cls_id = true;
        o.cls_id = (int) detection.category;
        // the packet carries the sensor-side label; fall back to the
        // configured class list, then "unknown"
        if (!detection.name.empty())
        {
            o.cls = detection.name;
        }
        else if (o.cls_id >= 0 && (size_t) o.cls_id < m_class_names.size())
        {
            o.cls = m_class_names[o.cls_id];
        }
        else
        {
            o.cls = "unknown";
        }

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

    // UDP-fed detections carry no local video frames, so de_camera_draw sends
    // the box straight to de_camera's overlay (on the messaging cadence).
    if (m_de_camera_draw &&
        (m_overlay_send_counter++ % m_overlay_frames_between_updates) == 0)
    {
        if (has_box)
        {
            Json_de overlay_detections = Json_de::array();
            overlay_detections.push_back({
                {"x", detection.x},
                {"y", detection.y},
                {"w", detection.width},
                {"h", detection.height},
                {"label", detection.name},
                {"best", true}});
            m_sink->onOverlayDetections(overlay_detections);
            m_overlay_shapes_drawn = true;
        }
        else
        {
            clearCameraOverlayShapes();
        }
    }
}
