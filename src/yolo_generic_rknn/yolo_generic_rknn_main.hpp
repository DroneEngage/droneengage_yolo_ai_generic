#ifndef YOLO_GENERIC_RKNN_MAIN_H
#define YOLO_GENERIC_RKNN_MAIN_H

#include <thread>
#include "../de_common/de_databus/de_common_callback.hpp"
#include "yolo_generic_rknn_facade.hpp"
#include "yolo_generic_rknn_callback.hpp"
#include "yolo_generic_rknn_detector.hpp"
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic_rknn
{

class CYOLOGenericRKNN_Main: public de::comm::CCommon_Callback, de::yolo_generic_rknn::CCallBack_YOLOGenericRKNN
{
public:
    static CYOLOGenericRKNN_Main& getInstance()
    {
        static CYOLOGenericRKNN_Main instance;
        return instance;
    }

    CYOLOGenericRKNN_Main(CYOLOGenericRKNN_Main const&) = delete;
    void operator=(CYOLOGenericRKNN_Main const&) = delete;

private:
    CYOLOGenericRKNN_Main()
    {
    }

public:
    ~CYOLOGenericRKNN_Main()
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

    de::yolo_generic_rknn::CYOLOGenericRKNN_Facade& m_trackerFacade = de::yolo_generic_rknn::CYOLOGenericRKNN_Facade::getInstance();
};

}
}

#endif
