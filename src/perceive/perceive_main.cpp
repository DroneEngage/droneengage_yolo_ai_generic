#include <iostream>
#include "../helpers/colors.hpp"
#include "../helpers/helpers.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/helpers/overlay_target.hpp"
#include "../version.hpp"
#include "perceive_main.hpp"
#include "perceive_capabilities.hpp"
#include "video.hpp"
#ifdef PERCEIVE_BACKEND_ONNX
#include "backends/onnx/onnx_backend_factory.hpp"
#endif
#ifdef PERCEIVE_BACKEND_IMX500_UDP
#include "backends/imx500_udp/imx500_udp_backend.hpp"
#endif
#ifdef PERCEIVE_BACKEND_HAILO
#include "backends/hailo/hailo_backend.hpp"
#endif
#ifdef PERCEIVE_BACKEND_RKNN
#include "backends/rknn/rknn_backend.hpp"
#endif

using namespace de::perceive;

bool CPerceive_Main::init()
{
    de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();

    std::string supported_backends;
#ifdef PERCEIVE_BACKEND_ONNX
    supported_backends += "onnx, ";
#endif
#ifdef PERCEIVE_BACKEND_IMX500_UDP
    supported_backends += "imx500_udp, ";
#endif
#ifdef PERCEIVE_BACKEND_HAILO
    supported_backends += "hailo, ";
#endif
#ifdef PERCEIVE_BACKEND_RKNN
    supported_backends += "rknn, ";
#endif
    if (supported_backends.size() >= 2) supported_backends.resize(supported_backends.size() - 2);

    if (!validateField(jsonConfig, "backend", nlohmann::json::value_t::string))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                  << "Missing field or bad string format " << _INFO_CONSOLE_BOLD_TEXT
                  << " backend " << _NORMAL_CONSOLE_TEXT_ << "(supported: " << supported_backends << ")" << std::endl;
        return false;
    }

    const std::string backend_name = jsonConfig["backend"].get<std::string>();
    m_backend_name = backend_name;

    bool backend_supported = false;
#ifdef PERCEIVE_BACKEND_ONNX
    backend_supported = backend_supported || (backend_name == "onnx");
#endif
#ifdef PERCEIVE_BACKEND_IMX500_UDP
    backend_supported = backend_supported || (backend_name == "imx500_udp");
#endif
#ifdef PERCEIVE_BACKEND_HAILO
    backend_supported = backend_supported || (backend_name == "hailo");
#endif
#ifdef PERCEIVE_BACKEND_RKNN
    backend_supported = backend_supported || (backend_name == "rknn");
#endif
    if (!backend_supported)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                  << "unsupported backend " << _INFO_CONSOLE_BOLD_TEXT << backend_name
                  << _NORMAL_CONSOLE_TEXT_ << " (supported: " << supported_backends << ")" << std::endl;
        return false;
    }

    // a detections-over-UDP backend has no video devices and no model file
    const bool backend_reads_video = (backend_name != "imx500_udp");
    const bool backend_needs_model = (backend_name != "imx500_udp");

    std::string source_video_device = "";
    std::string output_video_device = "";
    std::string model_path = "";

    if (backend_reads_video)
    {
        // Resolve source video device by name if provided
        if (jsonConfig.contains("source_video_device_name") && jsonConfig["source_video_device_name"].is_string())
        {
            const std::string source_name = jsonConfig["source_video_device_name"].get<std::string>();
            const int source_index = de::tracker::CVideo::findVideoDeviceIndex(source_name);
            if (source_index >= 0)
            {
                source_video_device = std::string("/dev/video") + std::to_string(source_index);
                std::cout << _LOG_CONSOLE_BOLD_TEXT << "Using source_video_device_name:"
                          << _INFO_CONSOLE_BOLD_TEXT << source_name << " -> " << source_video_device
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }

        if (source_video_device.empty())
        {
            if (!jsonConfig.contains("source_video_device"))
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                          << "FATAL ERROR: " << _INFO_CONSOLE_TEXT
                          << CConfigFile::getInstance().getFileName()
                          << " does not have field " << _ERROR_CONSOLE_TEXT_
                          << "[source_video_device]" << _NORMAL_CONSOLE_TEXT_
                          << std::endl;

                return false;
            }
            else {
                source_video_device = jsonConfig["source_video_device"].get<std::string>();

                std::cout << _LOG_CONSOLE_BOLD_TEXT
                          << "Using source_video_device:" << _INFO_CONSOLE_BOLD_TEXT
                          << source_video_device << _NORMAL_CONSOLE_TEXT_
                          << std::endl;
            }
        }

        // Resolve output video device by name if provided
        if (jsonConfig.contains("output_video_device_name") && jsonConfig["output_video_device_name"].is_string())
        {
            const std::string output_name = jsonConfig["output_video_device_name"].get<std::string>();
            const int output_index = de::tracker::CVideo::findVideoDeviceIndex(output_name);
            if (output_index >= 0)
            {
                output_video_device = std::string("/dev/video") + std::to_string(output_index);
                std::cout << _LOG_CONSOLE_BOLD_TEXT << "Using output_video_device_name:"
                          << _INFO_CONSOLE_BOLD_TEXT << output_name << " -> " << output_video_device
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }

        if (output_video_device.empty())
        {
            if (!jsonConfig.contains("output_video_device"))
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                          << "FATAL ERROR: " << _INFO_CONSOLE_TEXT
                          << CConfigFile::getInstance().getFileName()
                          << " does not have field " << _ERROR_CONSOLE_TEXT_
                          << "[output_video_device]" << _NORMAL_CONSOLE_TEXT_
                          << std::endl;

                return false;
            }
            else {
                output_video_device = jsonConfig["output_video_device"].get<std::string>();

                std::cout << _LOG_CONSOLE_BOLD_TEXT
                          << "Using output_video_device:" << _INFO_CONSOLE_BOLD_TEXT
                          << output_video_device << _NORMAL_CONSOLE_TEXT_
                          << std::endl;
            }
        }
    }

    if (backend_needs_model)
    {
        if (!validateField(jsonConfig, "model_path", nlohmann::json::value_t::string))
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                      << " Missing field or bad string format " << _INFO_CONSOLE_BOLD_TEXT
                      << " model_path " << _NORMAL_CONSOLE_TEXT_ << std::endl;
            exit(1);
        }

        model_path = jsonConfig["model_path"].get<std::string>();
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "model_path: " << _INFO_CONSOLE_TEXT
                  << model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    if (!validateField(jsonConfig, "class_names", nlohmann::json::value_t::array))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_ 
                  << "Missing field or bad array format " << _INFO_CONSOLE_BOLD_TEXT 
                  << " class_names " << _NORMAL_CONSOLE_TEXT_ << std::endl;
        exit(1);
    }
    
    m_class_names.clear();

    for (const auto& element : jsonConfig["class_names"]) {
        if (element.is_string()) {
            m_class_names.push_back(element.get<std::string>());
        } else {
            std::cout << "Warning: Non-string element found in class_names array. Skipping." << std::endl;
        }
    }
    
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "class_names: " << _INFO_CONSOLE_TEXT 
              << "loaded " << m_class_names.size() << " classes." << _NORMAL_CONSOLE_TEXT_ << std::endl;

    de::perceive::BackendConfig backend_config;
    backend_config.source_video_device = source_video_device;
    backend_config.output_video_device = output_video_device;
    backend_config.model_path = model_path;
    backend_config.class_names = m_class_names;
    backend_config.frame_stride = 5;
    backend_config.overlay_frames_between_updates = 5;
    backend_config.de_camera_draw = false;

    // the physical camera the frames come from; defaults to the source device
    backend_config.cam_id = source_video_device;
    if (jsonConfig.contains("source_video_device_name") && jsonConfig["source_video_device_name"].is_string())
    {
        backend_config.cam_id = jsonConfig["source_video_device_name"].get<std::string>();
    }
    if (jsonConfig.contains("cam_id") && jsonConfig["cam_id"].is_string() && !jsonConfig["cam_id"].get<std::string>().empty())
    {
        backend_config.cam_id = jsonConfig["cam_id"].get<std::string>();
    }
    if (backend_config.cam_id.empty())
    {
        backend_config.cam_id = backend_name;
    }
    m_cam_id = backend_config.cam_id;

    // which camera stream this module's overlays belong on (CA-0027):
    // cam_id is config top-level and already stamped on observations, so the
    // whole config object is passed; "" keeps the legacy draw-on-all-cameras
    // behaviour
    m_overlay_target = de::camera::resolveOverlayTarget(jsonConfig);
    if (!m_overlay_target.empty())
    {
        std::cout << _LOG_CONSOLE_BOLD_TEXT
                  << "Overlay target t:" << _INFO_CONSOLE_BOLD_TEXT
                  << m_overlay_target << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    if (jsonConfig.contains("external_ai_feed_port") && jsonConfig["external_ai_feed_port"].is_number_unsigned())
    {
        backend_config.external_ai_feed_port = jsonConfig["external_ai_feed_port"].get<int>();
    }

    // optional camera geometry/throughput for the perceive capability advert; 0 = unknown
    if (jsonConfig.contains("fps") && jsonConfig["fps"].is_number())
    {
        m_perceive_fps = jsonConfig["fps"].get<double>();
    }
    if (jsonConfig.contains("hfov") && jsonConfig["hfov"].is_number())
    {
        m_perceive_hfov = jsonConfig["hfov"].get<double>();
    }

    if (jsonConfig.contains("advanced_tracking"))
    {
        const Json_de& advanced_tracking = jsonConfig["advanced_tracking"];

        if (advanced_tracking.contains("frame_to_skip_between_track_process"))
        {
            backend_config.frame_stride = advanced_tracking["frame_to_skip_between_track_process"].get<int>();
        }

        if (advanced_tracking.contains("overlay_frames_between_updates"))
        {
            backend_config.overlay_frames_between_updates = advanced_tracking["overlay_frames_between_updates"].get<int>();
        }

        if (advanced_tracking.contains("de_camera_draw"))
        {
            backend_config.de_camera_draw = advanced_tracking["de_camera_draw"].get<bool>();
        }
    }

    de::ai::TrackManagerConfig track_config;
    if (jsonConfig.contains("track") && jsonConfig["track"].is_object())
    {
        const Json_de& track = jsonConfig["track"];
        if (track.contains("confirm_hits") && track["confirm_hits"].is_number_integer()) track_config.confirm_hits = track["confirm_hits"].get<int>();
        if (track.contains("max_misses") && track["max_misses"].is_number_integer())     track_config.max_misses = track["max_misses"].get<int>();
        if (track.contains("iou_min") && track["iou_min"].is_number())                   track_config.iou_min = track["iou_min"].get<double>();
        if (track.contains("min_conf") && track["min_conf"].is_number())                 track_config.min_conf = track["min_conf"].get<double>();
    }
    m_tracking_sink.configure(track_config);

    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "track: confirm_hits=" << _INFO_CONSOLE_BOLD_TEXT << track_config.confirm_hits
              << _LOG_CONSOLE_BOLD_TEXT << " max_misses=" << _INFO_CONSOLE_BOLD_TEXT << track_config.max_misses
              << _LOG_CONSOLE_BOLD_TEXT << " iou_min=" << _INFO_CONSOLE_BOLD_TEXT << track_config.iou_min
              << _LOG_CONSOLE_BOLD_TEXT << " min_conf=" << _INFO_CONSOLE_BOLD_TEXT << track_config.min_conf
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "backend:" << _INFO_CONSOLE_BOLD_TEXT << backend_name
              << _LOG_CONSOLE_BOLD_TEXT << " cam_id:" << _INFO_CONSOLE_BOLD_TEXT << backend_config.cam_id
              << _LOG_CONSOLE_BOLD_TEXT << " de_camera_draw:" << _INFO_CONSOLE_BOLD_TEXT << backend_config.de_camera_draw
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

#ifdef PERCEIVE_BACKEND_ONNX
    if (backend_name == "onnx")
    {
        m_backend = de::perceive::onnx::createOnnxBackend(model_path);
    }
    else
#endif
#ifdef PERCEIVE_BACKEND_IMX500_UDP
    if (backend_name == "imx500_udp")
    {
        m_backend = &de::perceive::imx500_udp::CImx500UdpBackend::getInstance();
    }
    else
#endif
#ifdef PERCEIVE_BACKEND_HAILO
    if (backend_name == "hailo")
    {
        m_backend = &de::perceive::hailo::CHailoBackend::getInstance();
    }
    else
#endif
#ifdef PERCEIVE_BACKEND_RKNN
    if (backend_name == "rknn")
    {
        m_backend = &de::perceive::rknn::CRknnBackend::getInstance();
    }
    else
#endif
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                  << "unsupported backend " << _INFO_CONSOLE_BOLD_TEXT << backend_name
                  << _NORMAL_CONSOLE_TEXT_ << " (supported: " << supported_backends << ")" << std::endl;
        return false;
    }

    if (m_backend == nullptr || !m_backend->init(backend_config, &m_tracking_sink))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize perceive backend"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    m_exit_thread = false;
    m_threadDetectorID = std::thread {[this](){ m_backend->run(); }};

    // Optionally auto-enable detection on startup
    if (validateField(jsonConfig, "auto_enable_detection", nlohmann::json::value_t::boolean) &&
        jsonConfig["auto_enable_detection"].get<bool>() == true)
    {
        enableTracking();
        Json_de empty_indices = Json_de::array();
        startTrackingObjects(empty_indices);
    }

    return true;
}

bool CPerceive_Main::uninit()
{
    if (m_backend != nullptr)
    {
        m_backend->stop();
    }

    if (m_threadDetectorID.joinable())
    {
        m_threadDetectorID.join();
    }

    m_exit_thread = true;
    return true;
}

void CPerceive_Main::onObservations(const de::ai::ObservationFrame& frame)
{
    m_facade.sendObservations(std::string(""), frame);
}

void CPerceive_Main::onDetectionStatus(const int& status)
{
    m_ai_tracker_status = status;

    m_facade.sendTrackingTargetStatus(
        std::string(""),
        status
    );

    #ifdef DDEBUG
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "onDetectionStatus:" << _LOG_CONSOLE_BOLD_TEXT
              << std::to_string(status) << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}

/**
 * Called by the backend when de_camera_draw is enabled and the detection
 * set is updated. overlay_detections is an array of {x,y,w,h normalized
 * [0..1], label} forwarded to de_camera's overlay.
 */
void CPerceive_Main::onOverlayDetections(const Json_de overlay_detections)
{
    m_facade.sendCameraOverlayDetections(
        std::string(""),
        overlay_detections
    );
}

/**
 * Called by the backend when the detection overlay shapes should be
 * removed from de_camera (detections lost, paused, stopped, or draw mode
 * disabled).
 */
void CPerceive_Main::onOverlayRemove()
{
    m_facade.sendCameraOverlayRemove(
        std::string("")
    );
}

void CPerceive_Main::startTrackingObjects(const Json_de& allowed_class_indices)
{
    if (m_ai_tracker_status == TrackingTarget_STATUS_AI_Recognition_DISABLED)
    {
        return;
    }

    if (m_backend == nullptr) return;

    m_backend->loadAllowedClassIndices(allowed_class_indices);
    m_backend->detect();
}

void CPerceive_Main::disableTracking()
{
    pauseTracking();
}

void CPerceive_Main::pauseTracking()
{
    if (m_backend != nullptr)
    {
        m_backend->pause();
    }

    m_tracking_sink.reset();
}

void CPerceive_Main::enableTracking()
{
    m_ai_tracker_status = TrackingTarget_STATUS_AI_Recognition_ENABLED;

    m_facade.sendTrackingTargetStatus(
        std::string(""),
        m_ai_tracker_status
    );
}

/**
 * Registers the "perceive" capability advert {cam_id, backend, classes[],
 * fps, hfov} — the de.cap/1 replacement for the dropped 1077 class list —
 * and publishes the same record as live state. Called from initDEModule
 * after defineModule, before registration, so the advert hash rides the ID.
 */
void CPerceive_Main::setupCapabilities()
{
    const Json_de advert = de::perceive::buildPerceiveAdvert(
        "de_perceive",
        version_string,
        m_backend_name,
        m_cam_id,
        m_class_names,
        m_perceive_fps,
        m_perceive_hfov);

    if (!m_facade.setCapabilities({advert.dump()}))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                  << "capability advert rejected for ns "
                  << de::perceive::perceiveNamespace(m_cam_id)
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return;
    }

    publishPerceiveState();
}

void CPerceive_Main::publishPerceiveState()
{
    m_facade.publishState(
        de::perceive::perceiveNamespace(m_cam_id),
        de::perceive::perceiveStatePayload(
            m_cam_id,
            m_backend_name,
            m_class_names,
            m_perceive_fps,
            m_perceive_hfov),
        true);
}
