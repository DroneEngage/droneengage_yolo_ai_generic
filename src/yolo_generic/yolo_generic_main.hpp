#ifndef YOLO_GENERIC_MAIN_H
#define YOLO_GENERIC_MAIN_H

#include <thread>
#include "../de_common/de_databus/de_common_callback.hpp"
#include "yolo_generic_facade.hpp"
#include "yolo_detector_factory.hpp"
#include "yolo_generic_callback.hpp"
#include "yolo_detectors/yolo_generic_detector_11.hpp"
#include "yolo_detectors/yolo_generic_detector_26.hpp"
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic
{

class CYOLOGeneric_Main: public de::comm::CCommon_Callback, de::yolo_generic::CCallBack_YOLOGeneric
{
public:
    static CYOLOGeneric_Main& getInstance()
    {
        static CYOLOGeneric_Main instance;
        return instance;
    }

    CYOLOGeneric_Main(CYOLOGeneric_Main const&) = delete;
    void operator=(CYOLOGeneric_Main const&) = delete;

private:
    CYOLOGeneric_Main()
    {
    }

public:
    ~CYOLOGeneric_Main()
    {
        if (m_exit_thread == false)
        {
            uninit();
        }
    }

public:
    bool init();
    bool uninit();

public:
    void startTrackingObjects(const Json_de& allowed_class_indices);
    void disableTracking();
    void pauseTracking();
    void enableTracking();

public:
    void onTrack(const Json_de targets) override;
    void onBestObject(const Json_de targets) override;
    void onTrackStatusChanged(const int& status) override;
    void onCameraOverlayDetections(const Json_de overlay_detections) override;
    void onCameraOverlayRemove() override;

public:
    inline const std::vector<std::string> getTrackingObjectsList()
    {
        return m_class_names;
    }

private:
    bool m_exit_thread = true;
    int m_ai_tracker_status = TrackingTarget_STATUS_AI_Recognition_DISABLED;
    
    std::thread m_threadDetectorID;
    std::vector<std::string> m_class_names;
    
    // Store the current model type for proper detector access
    de::yolo_generic::YOLOModelType m_current_model_type = de::yolo_generic::YOLOModelType::YOLO11;

    de::yolo_generic::CYOLOGeneric_Facade& m_trackerFacade = de::yolo_generic::CYOLOGeneric_Facade::getInstance();
};

}
}

#endif
