#ifndef PERCEIVE_MAIN_H
#define PERCEIVE_MAIN_H

#include <atomic>
#include <deque>
#include <mutex>
#include <set>
#include <thread>
#include <vector>
#include <string>
#include "../de_common/de_databus/de_common_callback.hpp"
#include "perceive_facade.hpp"
#include "perceive_backend.hpp"
#include "perceive_capabilities.hpp"
#include "thermal_governor.hpp"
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
    bool applyPerceiveOverride(const bool has_classes, const Json_de& classes,
                               const bool has_min_conf, const double min_conf,
                               const bool has_detecting, const bool detecting,
                               std::string& err);
    void restorePerceiveDefault();
    void setDetectingLocked(const bool detecting, const Json_de& indices);
    bool readPerceiveSavedState(de::perceive::PerceiveSavedState& state);
    void savePerceiveStateLocked();
    void clearPerceiveSavedState();
    Json_de perceiveLiveRecord() const;

    // AN-0202: the thermal governor poll loop and the step application
    // (stride + pause + the degraded fact)
    void thermalGovernorThread();
    void applyThermalStep(const int status, const de::perceive::CThermalGovernor::Decision& decision);

    // DE-0278: the runtime thermal.enabled toggle (perceive.configure's
    // thermal_enabled param). setThermalEnabledLocked expects the caller
    // to hold m_perceive_config_mutex.
    void setThermalEnabled(const bool enabled);
    void setThermalEnabledLocked(const bool enabled);

    // GL-0495: the runtime thermal pause threshold (perceive.configure's
    // thermal_pause_from param). setThermalPauseFromLocked expects the
    // caller to hold m_perceive_config_mutex.
    void setThermalPauseFrom(const int pause_from);
    void setThermalPauseFromLocked(const int pause_from);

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
    std::atomic<int> m_ai_tracker_status{TrackingTarget_STATUS_AI_Recognition_DISABLED};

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
    // GL-0494: the auto_enable_classes default (empty = every class)
    Json_de m_default_class_indices = Json_de::array();
    std::vector<std::string> m_default_classes;
    mutable std::mutex m_perceive_config_mutex;
    bool m_detecting = false;
    std::vector<std::string> m_active_classes;   // empty = every class
    Json_de m_active_class_indices = Json_de::array();
    double m_active_min_conf = 0.25;
    CInboundNonceRing m_inbound_nonces;

    // AN-0202: the thermal governor (DISC-05 D8). The poll thread feeds
    // device samples into the governor; on each step edge the new
    // frame_stride is pushed into the backend, detection is held at
    // CRITICAL and the perceive_<cam_id>.degraded fact is fired.
    // m_thermal_paused and m_applied_frame_stride serialize with the
    // rest of the applied record on m_perceive_config_mutex.
    // DE-0278: the thread always runs - m_thermal_enabled gates the
    // governing, not the sampling, so a disabled governor still reports
    // the device level. m_thermal_reset_pending asks the poll thread to
    // reset the governor (single writer); m_thermal_kick wakes the poll
    // sleep so a re-enable samples at once.
    de::perceive::CThermalGovernor m_thermal_governor;
    std::atomic<bool> m_thermal_enabled{false};
    bool m_config_thermal_enabled = false;         // the config-file default restore returns to
    int m_config_thermal_pause_from = de::perceive::THERMAL_LEVEL_CRITICAL;
    int m_thermal_pause_from = de::perceive::THERMAL_LEVEL_CRITICAL;
    std::atomic<bool> m_thermal_reset_pending{false};
    std::atomic<bool> m_thermal_kick{false};
    int m_thermal_poll_ms = 5000;
    int m_base_frame_stride = 5;
    std::atomic<int> m_thermal_status{-1};        // last sampled status; -1 = no source
    bool m_thermal_paused = false;                // the governor's detection hold
    int m_applied_frame_stride = 0;
    std::vector<int> m_thermal_sim_levels;        // config "thermal.sim" injection
    size_t m_thermal_sim_index = 0;
    std::thread m_thermal_thread;
    std::atomic<bool> m_thermal_thread_exit{false};

    de::perceive::IPerceiveBackend* m_backend = nullptr;
    de::perceive::CTrackingSink m_tracking_sink{this};

    de::perceive::CPerceive_Facade& m_facade = de::perceive::CPerceive_Facade::getInstance();
};

}
}

#endif
