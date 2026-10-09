#include <iostream>
#include "../helpers/colors.hpp"
#include "../helpers/helpers.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "yolo_generic_main.hpp"
#include "video.hpp"

using namespace de::yolo_generic;

bool CYOLOGeneric_Main::init()
{
    de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();

    std::string source_video_device = "";
    std::string output_video_device = "";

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

    if (!validateField(jsonConfig, "model_path", nlohmann::json::value_t::string))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_ 
                  << " Missing field or bad string format " << _INFO_CONSOLE_BOLD_TEXT 
                  << " model_path " << _NORMAL_CONSOLE_TEXT_ << std::endl;
        exit(1);
    }
    
    std::string model_path = jsonConfig["model_path"].get<std::string>();
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "model_path: " << _INFO_CONSOLE_TEXT 
              << model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;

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

    // Use factory to initialize the appropriate detector based on model type
    de::yolo_generic::CYOLODetectorFactory& factory = de::yolo_generic::CYOLODetectorFactory::getInstance();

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

    // Initialize the appropriate detector using the factory
    if (!factory.initializeDetector(source_video_device, model_path, output_video_device, m_class_names, this))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize YOLO detector"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    // Get the appropriate detector instance based on model type
    m_current_model_type = factory.detectModelType(model_path);

    // Store the model type and use the appropriate detector
    if (m_current_model_type == de::yolo_generic::YOLOModelType::YOLO26) {
        de::yolo_generic::CYOLOGenericDetector26::getInstance().setAdvancedTrackingParameters(
            frames_to_skip_between_messages, frame_to_skip_between_track_process);
        de::yolo_generic::CYOLOGenericDetector26::getInstance().setCameraDraw(de_camera_draw);
    } else {
        de::yolo_generic::CYOLOGenericDetector::getInstance().setAdvancedTrackingParameters(
            frames_to_skip_between_messages, frame_to_skip_between_track_process);
        de::yolo_generic::CYOLOGenericDetector::getInstance().setCameraDraw(de_camera_draw);
    }

    m_exit_thread = false;
    // Start the appropriate detector thread based on model type
    if (m_current_model_type == de::yolo_generic::YOLOModelType::YOLO26) {
        m_threadDetectorID = std::thread {[&](){ de::yolo_generic::CYOLOGenericDetector26::getInstance().run(); }};
    } else {
        m_threadDetectorID = std::thread {[&](){ de::yolo_generic::CYOLOGenericDetector::getInstance().run(); }};
    }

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

bool CYOLOGeneric_Main::uninit()
{
    // Stop the appropriate detector based on current model type
    if (m_current_model_type == de::yolo_generic::YOLOModelType::YOLO26) {
        de::yolo_generic::CYOLOGenericDetector26::getInstance().stop();
    } else {
        de::yolo_generic::CYOLOGenericDetector::getInstance().stop();
    }

    if (m_threadDetectorID.joinable())
    {
        m_threadDetectorID.join();
    }

    m_exit_thread = true;
    return true;
}

void CYOLOGeneric_Main::onTrack(const Json_de targets)
{
    #ifdef DEBUG
        std::cout << _INFO_CONSOLE_BOLD_TEXT << "onTrack >> " 
        << _LOG_CONSOLE_BOLD_TEXT << targets.dump() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_trackerFacade.sendTrackingTargetsLocation(
            std::string(""),
            targets
        );
    #endif
}

void CYOLOGeneric_Main::onBestObject(const Json_de targets)
{
    m_trackerFacade.sendTrackingBestTargetsLocation(
        std::string(""),
        targets
    );
}

void CYOLOGeneric_Main::onTrackStatusChanged(const int& status)
{
    m_ai_tracker_status = status;

    m_trackerFacade.sendTrackingTargetStatus(
        std::string(""),
        status
    );

    #ifdef DDEBUG
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "onTrackStatusChanged:" << _LOG_CONSOLE_BOLD_TEXT
              << std::to_string(status) << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}

/**
 * Called by the detector when de_camera_draw is enabled and the detection
 * set is updated. overlay_detections is an array of {x,y,w,h normalized
 * [0..1], label, best} forwarded to de_camera's overlay.
 */
void CYOLOGeneric_Main::onCameraOverlayDetections(const Json_de overlay_detections)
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
void CYOLOGeneric_Main::onCameraOverlayRemove()
{
    m_trackerFacade.sendCameraOverlayRemove(
        std::string("")
    );
}

void CYOLOGeneric_Main::startTrackingObjects(const Json_de& allowed_class_indices)
{
    if (m_ai_tracker_status == TrackingTarget_STATUS_AI_Recognition_DISABLED)
    {
        return;
    }

    // Use the appropriate detector based on current model type
    if (m_current_model_type == de::yolo_generic::YOLOModelType::YOLO26) {
        de::yolo_generic::CYOLOGenericDetector26::getInstance().loadAllowedClassIndices(allowed_class_indices);
        de::yolo_generic::CYOLOGenericDetector26::getInstance().detect();
    } else {
        de::yolo_generic::CYOLOGenericDetector::getInstance().loadAllowedClassIndices(allowed_class_indices);
        de::yolo_generic::CYOLOGenericDetector::getInstance().detect();
    }
}

void CYOLOGeneric_Main::disableTracking()
{
    pauseTracking();
}

void CYOLOGeneric_Main::pauseTracking()
{
    // Use the appropriate detector based on current model type
    if (m_current_model_type == de::yolo_generic::YOLOModelType::YOLO26) {
        de::yolo_generic::CYOLOGenericDetector26::getInstance().pause();
    } else {
        de::yolo_generic::CYOLOGenericDetector::getInstance().pause();
    }
}

void CYOLOGeneric_Main::enableTracking()
{
    m_ai_tracker_status = TrackingTarget_STATUS_AI_Recognition_ENABLED;

    m_trackerFacade.sendTrackingTargetStatus(
        std::string(""),
        m_ai_tracker_status
    );
}
