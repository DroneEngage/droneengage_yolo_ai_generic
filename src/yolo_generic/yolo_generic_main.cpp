#include <stdio.h>
#include <iostream>
#include "../helpers/colors.hpp"
#include "../helpers/helpers.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "yolo_generic_main.hpp"

using namespace de::yolo_generic;

bool CYOLOGeneric_Main::init()
{
    de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();

    std::string source_video_device = "";
    std::string output_video_device = "";

    if (jsonConfig.contains("source_video_device_name"))
    {
        std::cout << _INFO_CONSOLE_TEXT << "source_video_device_name support not implemented yet" 
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    if (!jsonConfig.contains("source_video_device"))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "FATAL ERROR: " << _INFO_CONSOLE_TEXT 
                  << CConfigFile::getInstance().getFileName() 
                  << " does not have field " << _ERROR_CONSOLE_TEXT_ "[source_video_device]" 
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        exit(1);
    }
    
    source_video_device = jsonConfig["source_video_device"];
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Using source_video_device:" << _INFO_CONSOLE_TEXT 
              << source_video_device << _NORMAL_CONSOLE_TEXT_ << std::endl;

    if (!jsonConfig.contains("output_video_device"))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "FATAL ERROR:" << _INFO_CONSOLE_TEXT 
                  << " No output_video_device specified in config.json" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        exit(1);
    }
    
    output_video_device = jsonConfig["output_video_device"];
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Using output_video_device:" << _INFO_CONSOLE_TEXT 
              << output_video_device << _NORMAL_CONSOLE_TEXT_ << std::endl;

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

    de::yolo_generic::CYOLOGenericDetector& detector = de::yolo_generic::CYOLOGenericDetector::getInstance();
    
    if (!detector.init(source_video_device, model_path, output_video_device, m_class_names, this))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize YOLO detector" 
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    m_exit_thread = false;
    m_threadDetectorID = std::thread {[&](){ detector.run(); }};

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
    de::yolo_generic::CYOLOGenericDetector& detector = de::yolo_generic::CYOLOGenericDetector::getInstance();
    detector.stop();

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

void CYOLOGeneric_Main::startTrackingObjects(const Json_de& allowed_class_indices)
{
    if (m_ai_tracker_status == TrackingTarget_STATUS_AI_Recognition_DISABLED)
    {
        return;
    }

    de::yolo_generic::CYOLOGenericDetector& detector = de::yolo_generic::CYOLOGenericDetector::getInstance();
    detector.loadAllowedClassIndices(allowed_class_indices);
    detector.detect();
}

void CYOLOGeneric_Main::disableTracking()
{
    pauseTracking();
}

void CYOLOGeneric_Main::pauseTracking()
{
    de::yolo_generic::CYOLOGenericDetector& detector = de::yolo_generic::CYOLOGenericDetector::getInstance();
    detector.pause();
}

void CYOLOGeneric_Main::enableTracking()
{
    m_ai_tracker_status = TrackingTarget_STATUS_AI_Recognition_ENABLED;

    m_trackerFacade.sendTrackingTargetStatus(
        std::string(""),
        m_ai_tracker_status
    );
}
