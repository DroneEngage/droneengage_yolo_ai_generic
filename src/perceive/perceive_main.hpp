#ifndef PERCEIVE_MAIN_H
#define PERCEIVE_MAIN_H

#include <deque>
#include <mutex>
#include <set>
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
    void setupCapabilities();

public:
    void startTrackingObjects(const Json_de& allowed_class_indices);
    void disableTracking();
    void pauseTracking();
    void enableTracking();

public:
    // MP-0215: the capability configure/restore surface. CAPABILITY_INVOKE
    // runs on a worker thread; Sync_EventFire commands run on the receive
    // thread - both serialize on m_perceive_config_mutex.
    Json_de onCapabilityInvoke(const std::string& id, const std::string& ns,
                               const std::string& act, const Json_de& params,
                               std::string& err);
    void onEventCommand(const Json_de& cmd);

public:
    void onObservations(const de::ai::ObservationFrame& frame) override;
    void onDetectionStatus(const int& status) override;
    void onOverlayDetections(const Json_de overlay_detections) override;
    void onOverlayRemove() override;

public:
    // resolved at config load (CA-0027): the CAMERA_OVERLAY_ACTION
    // target `t`; "" = legacy draw-on-all-cameras
    inline const std::string& getOverlayTarget() const
    {
        return m_overlay_target;
    }

    inline const std::string& getCamId() const
    {
        return m_cam_id;
    }

private:
    void publishPerceiveState();
    bool applyPerceiveOverride(const Json_de& classes, const bool has_min_conf,
                               const double min_conf, std::string& err);
    void restorePerceiveDefault();
    Json_de perceiveLiveRecord() const;

private:
    // bounded nonce dedupe ring for inbound Sync_EventFire commands
    // (64 entries - same bound as the invoke result cache)
    class CInboundNonceRing
    {
    public:
        bool seen(const std::string& nonce)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_set.count(nonce) > 0;
        }
        void add(const std::string& nonce)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (nonce.empty() || m_set.count(nonce) > 0) return;
            m_set.insert(nonce);
            m_order.push_back(nonce);
            while (m_order.size() > 64)
            {
                m_set.erase(m_order.front());
                m_order.pop_front();
            }
        }
    private:
        std::mutex m_mutex;
        std::set<std::string> m_set;
        std::deque<std::string> m_order;
    };

private:
    bool m_exit_thread = true;
    int m_ai_tracker_status = TrackingTarget_STATUS_AI_Recognition_DISABLED;

    std::thread m_threadDetectorID;
    std::vector<std::string> m_class_names;
    std::string m_cam_id;
    std::string m_overlay_target;
    std::string m_backend_name;
    double m_perceive_fps = 0.0;
    double m_perceive_hfov = 0.0;

    // MP-0215 runtime configuration: the unit default is the config-file
    // state captured at init; configure/restore move the applied record
    // and republish it as live state
    de::ai::TrackManagerConfig m_track_config;
    double m_default_min_conf = 0.25;
    bool m_default_detecting = false;
    mutable std::mutex m_perceive_config_mutex;
    bool m_detecting = false;
    std::vector<std::string> m_active_classes;   // empty = every class
    double m_active_min_conf = 0.25;
    CInboundNonceRing m_inbound_nonces;

    de::perceive::IPerceiveBackend* m_backend = nullptr;
    de::perceive::CTrackingSink m_tracking_sink{this};

    de::perceive::CPerceive_Facade& m_facade = de::perceive::CPerceive_Facade::getInstance();
};

}
}

#endif
