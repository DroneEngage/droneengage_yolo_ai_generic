#ifndef PERCEIVE_MAIN_H
#define PERCEIVE_MAIN_H

#include <thread>
#include <vector>
#include <string>
#include "../de_common/de_databus/de_common_callback.hpp"
#include "perceive_facade.hpp"
#include "perceive_backend.hpp"
#include "tracking_sink.hpp"
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace perceive
{

class CPerceive_Main: public de::comm::CCommon_Callback, public de::perceive::IObservationSink
{
public:
    static CPerceive_Main& getInstance()
    {
        static CPerceive_Main instance;
        return instance;
    }

    CPerceive_Main(CPerceive_Main const&) = delete;
    void operator=(CPerceive_Main const&) = delete;

private:
    CPerceive_Main()
    {
    }

public:
    ~CPerceive_Main()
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
    void onObservations(const de::ai::ObservationFrame& frame) override;
    void onDetectionStatus(const int& status) override;
    void onOverlayDetections(const Json_de overlay_detections) override;
    void onOverlayRemove() override;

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

    de::perceive::IPerceiveBackend* m_backend = nullptr;
    de::perceive::CTrackingSink m_tracking_sink{this};

    de::perceive::CPerceive_Facade& m_facade = de::perceive::CPerceive_Facade::getInstance();
};

}
}

#endif
