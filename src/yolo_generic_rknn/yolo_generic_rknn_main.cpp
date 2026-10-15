#include <iostream>
#include "../helpers/colors.hpp"
#include "../helpers/helpers.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/helpers/overlay_target.hpp"
#include "yolo_generic_rknn_main.hpp"
#include "../perceive/video.hpp"

using namespace de::yolo_generic_rknn;

bool CYOLOGenericRKNN_Main::init()
{
    de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();

    std::string source_video_device = "";
    std::string output_video_device = "";

    if (jsonConfig.contains("source_video_device_name") && jsonConfig["source_video_device_name"].is_string())
    {
        const std::string source_name = jsonConfig["source_video_device_name"].get<std::string>();
        const int source_index = de::tracker::CVideo::findVideoDeviceIndex(source_name);
        if (source_index >= 0)
        {
            source_video_device = std::string("/dev/video") + std::to_string(source_index);
        }
    }

    if (source_video_device.empty())
    {
        if (!jsonConfig.contains("source_video_device"))
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "FATAL ERROR: missing source video device" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            exit(1);
        }

        source_video_device = jsonConfig["source_video_device"].get<std::string>();
    }

    if (jsonConfig.contains("output_video_device_name") && jsonConfig["output_video_device_name"].is_string())
    {
        const std::string output_name = jsonConfig["output_video_device_name"].get<std::string>();
        const int output_index = de::tracker::CVideo::findVideoDeviceIndex(output_name);
        if (output_index >= 0)
        {
            output_video_device = std::string("/dev/video") + std::to_string(output_index);
        }
    }

    if (output_video_device.empty())
    {
        if (!jsonConfig.contains("output_video_device"))
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "FATAL ERROR: missing output video device" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            exit(1);
        }

        output_video_device = jsonConfig["output_video_device"].get<std::string>();
    }

    // which camera stream this module's overlays belong on (CA-0027):
    // camera identity keys are config top-level, so the whole config object
    // is passed; "" keeps the legacy draw-on-all-cameras behaviour
    m_overlay_target = de::camera::resolveOverlayTarget(jsonConfig);
    if (!m_overlay_target.empty())
    {
        std::cout << _LOG_CONSOLE_BOLD_TEXT
                  << "Overlay target t:" << _INFO_CONSOLE_BOLD_TEXT
                  << m_overlay_target << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    if (!validateField(jsonConfig, "model_path", nlohmann::json::value_t::string))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: Missing model_path" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        exit(1);
    }

    std::string model_path = jsonConfig["model_path"].get<std::string>();

    if (!validateField(jsonConfig, "class_names", nlohmann::json::value_t::array))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: Missing class_names" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        exit(1);
    }

    m_class_names.clear();
    for (const auto& element : jsonConfig["class_names"])
    {
        if (element.is_string())
        {
            m_class_names.push_back(element.get<std::string>());
        }
    }

    int frames_to_skip_between_messages = 15;
    int frame_to_skip_between_track_process = 5;
    bool de_camera_draw = false;

    if (jsonConfig.contains("advanced_tracking"))
    {
        Json_de advanced_tracking = jsonConfig["advanced_tracking"];

        if (advanced_tracking.contains("frames_to_skip_between_messages"))
        {
            frames_to_skip_between_messages = advanced_tracking["frames_to_skip_between_messages"].get<int>();
        }

        if (advanced_tracking.contains("frame_to_skip_between_track_process"))
        {
            frame_to_skip_between_track_process = advanced_tracking["frame_to_skip_between_track_process"].get<int>();
        }

        if (advanced_tracking.contains("de_camera_draw"))
        {
            de_camera_draw = advanced_tracking["de_camera_draw"].get<bool>();
        }
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "Using de_camera_draw:" << _INFO_CONSOLE_BOLD_TEXT
              << de_camera_draw << _NORMAL_CONSOLE_TEXT_
              << std::endl;

    auto& detector = de::yolo_generic_rknn::CYOLOGenericRKNNDetector::getInstance();
    detector.setAdvancedTrackingParameters(frames_to_skip_between_messages, frame_to_skip_between_track_process);
    detector.setCameraDraw(de_camera_draw);

    if (!detector.init(source_video_device, model_path, output_video_device, m_class_names, this))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize RKNN detector"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    m_exit_thread = false;
    m_threadDetectorID = std::thread {[&](){ de::yolo_generic_rknn::CYOLOGenericRKNNDetector::getInstance().run(); }};

    if (validateField(jsonConfig, "auto_enable_detection", nlohmann::json::value_t::boolean)
        && jsonConfig["auto_enable_detection"].get<bool>() == true)
    {
        enableTracking();
        Json_de empty_indices = Json_de::array();
        startTrackingObjects(empty_indices);
    }

    return true;
}

bool CYOLOGenericRKNN_Main::uninit()
{
    de::yolo_generic_rknn::CYOLOGenericRKNNDetector::getInstance().stop();

    if (m_threadDetectorID.joinable())
    {
        m_threadDetectorID.join();
    }

    m_exit_thread = true;
    return true;
}

void CYOLOGenericRKNN_Main::onTrack(const Json_de targets)
{
    m_trackerFacade.sendTrackingTargetsLocation(
        std::string(""),
        targets
    );
}

void CYOLOGenericRKNN_Main::onBestObject(const Json_de targets)
{
    m_trackerFacade.sendTrackingBestTargetsLocation(
        std::string(""),
        targets
    );
}

void CYOLOGenericRKNN_Main::onTrackStatusChanged(const int& status)
{
    m_ai_tracker_status = status;

    m_trackerFacade.sendTrackingTargetStatus(
        std::string(""),
        status
    );
}

/**
 * Called by the detector when de_camera_draw is enabled and the detection
 * set is updated. overlay_detections is an array of {x,y,w,h normalized
 * [0..1], label, best} forwarded to de_camera's overlay.
 */
void CYOLOGenericRKNN_Main::onCameraOverlayDetections(const Json_de overlay_detections)
{
    m_trackerFacade.sendCameraOverlayDetections(
        std::string(""),
        overlay_detections
    );
}

/**
 * Called by the detector when the detection overlay shapes should be
 * removed from de_camera (detections lost, paused, stopped, or draw mode
 * disabled).
 */
void CYOLOGenericRKNN_Main::onCameraOverlayRemove()
{
    m_trackerFacade.sendCameraOverlayRemove(
        std::string("")
    );
}

void CYOLOGenericRKNN_Main::startTrackingObjects(const Json_de& allowed_class_indices)
{
    if (m_ai_tracker_status == TrackingTarget_STATUS_AI_Recognition_DISABLED)
    {
        return;
    }

    auto& detector = de::yolo_generic_rknn::CYOLOGenericRKNNDetector::getInstance();
    detector.loadAllowedClassIndices(allowed_class_indices);
    detector.detect();
}

void CYOLOGenericRKNN_Main::disableTracking()
{
    pauseTracking();
}

void CYOLOGenericRKNN_Main::pauseTracking()
{
    de::yolo_generic_rknn::CYOLOGenericRKNNDetector::getInstance().pause();
}

void CYOLOGenericRKNN_Main::enableTracking()
{
    m_ai_tracker_status = TrackingTarget_STATUS_AI_Recognition_ENABLED;

    m_trackerFacade.sendTrackingTargetStatus(
        std::string(""),
        m_ai_tracker_status
    );
}
