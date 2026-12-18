#ifndef PERCEIVE_THERMAL_GOVERNOR_H
#define PERCEIVE_THERMAL_GOVERNOR_H

/**
 * @brief AN-0202: the de_perceive thermal governor (DISC-05 D8).
 *
 * A phone that runs detection in the sun throttles or gets killed long
 * before a mission ends, so the perceiver backs off when the device
 * heats: the governor maps the Android thermal status to detection-rate
 * steps — at MODERATE and above frame_stride rises, at CRITICAL and
 * above it reaches the x4 throttle step, and from the configured pause
 * threshold detection pauses — and the caller fires a
 * perceive_<cam_id>.degraded {reason:"thermal"} fact on each step edge.
 *
 * The level mapping and the hysteresis are pure so the unit test feeds
 * thermal levels without a device; the device probes (AThermal NDK on
 * API 30+, the app-fed thermal_feed.json battery-temperature fallback)
 * live in thermal_governor.cpp.
 *
 * Level scale: ATHERMAL_STATUS_* (android/thermal.h) and
 * android.os.PowerManager THERMAL_STATUS_* share the same 0..6 range.
 */

#include <atomic>
#include <string>
#include <vector>

#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace perceive
{

/// device thermal status, AThermal / PowerManager scale; -1 = no source
constexpr int THERMAL_LEVEL_UNKNOWN   = -1;
constexpr int THERMAL_LEVEL_NONE      = 0;
constexpr int THERMAL_LEVEL_LIGHT     = 1;
constexpr int THERMAL_LEVEL_MODERATE  = 2;
constexpr int THERMAL_LEVEL_SEVERE    = 3;
constexpr int THERMAL_LEVEL_CRITICAL  = 4;
constexpr int THERMAL_LEVEL_EMERGENCY = 5;
constexpr int THERMAL_LEVEL_SHUTDOWN  = 6;

/// governor steps: 0 full rate, 1..3 throttled stride, 4 paused
constexpr int THERMAL_STEP_NORMAL   = 0;
constexpr int THERMAL_STEP_MODERATE = 1;
constexpr int THERMAL_STEP_SEVERE   = 2;
constexpr int THERMAL_STEP_CRITICAL = 3;
constexpr int THERMAL_STEP_PAUSED   = 4;
/// pause_from value that keeps every thermal status below the pause step
constexpr int THERMAL_PAUSE_NEVER   = 7;
/// thermalStepForStatus return for a sample with no step demand (keeps
/// the applied step)
constexpr int THERMAL_STEP_HOLD     = -1;

/**
 * @brief clamp a pause threshold into the accepted range: 4..6 pauses at
 *        that status and above, 7 never pauses. Out-of-range config and
 *        runtime values are clamped, not refused.
 */
inline int clampThermalPauseFrom (const int pause_from)
{
    if (pause_from < THERMAL_LEVEL_CRITICAL) return THERMAL_LEVEL_CRITICAL;
    if (pause_from > THERMAL_PAUSE_NEVER)    return THERMAL_PAUSE_NEVER;
    return pause_from;
}

/**
 * @brief the thermal status a step demands. UNKNOWN keeps whatever step
 *        is applied (a lost source must not silently un-throttle).
 *        CRITICAL and above pause only from pause_from upward; below
 *        that threshold they use the x4 throttle step.
 */
inline int thermalStepForStatus (const int status,
                                 const int pause_from = THERMAL_LEVEL_CRITICAL)
{
    const int threshold = clampThermalPauseFrom(pause_from);
    if (status >= THERMAL_LEVEL_CRITICAL)
    {
        if (threshold != THERMAL_PAUSE_NEVER && status >= threshold)
        {
            return THERMAL_STEP_PAUSED;
        }
        return THERMAL_STEP_CRITICAL;
    }
    if (status >= THERMAL_LEVEL_SEVERE)    return THERMAL_STEP_SEVERE;
    if (status >= THERMAL_LEVEL_MODERATE)  return THERMAL_STEP_MODERATE;
    if (status >= THERMAL_LEVEL_NONE)      return THERMAL_STEP_NORMAL;
    return THERMAL_STEP_HOLD;
}

/// applied frame_stride for a step: base x1 / x2 / x3 / x4; the paused
/// step keeps the base value (no frames are processed anyway)
inline int thermalStrideForStep (const int base_stride, const int step)
{
    if (step >= THERMAL_STEP_PAUSED) return base_stride;
    return base_stride * (step + 1);
}

inline const char* thermalStatusName (const int status)
{
    switch (status)
    {
        case THERMAL_LEVEL_NONE:      return "none";
        case THERMAL_LEVEL_LIGHT:     return "light";
        case THERMAL_LEVEL_MODERATE:  return "moderate";
        case THERMAL_LEVEL_SEVERE:    return "severe";
        case THERMAL_LEVEL_CRITICAL:  return "critical";
        case THERMAL_LEVEL_EMERGENCY: return "emergency";
        case THERMAL_LEVEL_SHUTDOWN:  return "shutdown";
        default:                      return "unknown";
    }
}

/**
 * @brief battery temperature -> thermal level, the fallback proxy when no
 *        thermal source exists (the app feeds ACTION_BATTERY_CHANGED's
 *        EXTRA_TEMPERATURE via thermal_feed.json). Battery runs cooler
 *        than the SoC skin, so the bands sit below the real trip points.
 */
inline int batteryTempToThermalLevel (const float temp_c)
{
    if (temp_c >= 45.0f) return THERMAL_LEVEL_CRITICAL;
    if (temp_c >= 42.0f) return THERMAL_LEVEL_SEVERE;
    if (temp_c >= 39.0f) return THERMAL_LEVEL_MODERATE;
    if (temp_c >= 37.0f) return THERMAL_LEVEL_LIGHT;
    return THERMAL_LEVEL_NONE;
}

/**
 * @brief the perceive_<cam_id>.degraded fact payload, fired edge-only on
 *        every step transition. level is the last sampled status,
 *        stride the applied frame_stride, paused the detection hold;
 *        level 0 + paused false marks a full recovery.
 */
inline Json_de thermalDegradedPayload (const int status, const int stride, const bool paused)
{
    return Json_de::object(
        {{"reason", "thermal"},
         {"level",  status},
         {"stride", stride},
         {"paused", paused}});
}

class CThermalGovernor
{
public:
    struct Config
    {
        int base_stride       = 5;
        // consecutive samples below the applied step before stepping
        // down - the hysteresis that keeps a brief cool reading from
        // flapping the rate
        int cooldown_samples  = 3;
        // first thermal status that pauses detection: 4..6, or 7 = never
        int pause_from        = THERMAL_LEVEL_CRITICAL;
    };

    struct Decision
    {
        int  step   = THERMAL_STEP_NORMAL;  // applied step after this update
        int  stride = 0;                    // applied frame_stride
        bool pause  = false;                // detection held (step 4)
        bool edge   = false;                // the step changed on this update
    };

    CThermalGovernor () = default;
    explicit CThermalGovernor (const Config& config) { configure(config); }

    /// set base_stride + cooldown_samples + pause_from; safe only before
    /// the poll thread starts (single writer).
    void configure (const Config& config)
    {
        m_base_stride         = config.base_stride <= 0 ? 1 : config.base_stride;
        m_cooldown_samples    = config.cooldown_samples <= 0 ? 1 : config.cooldown_samples;
        m_pause_from          = clampThermalPauseFrom(config.pause_from);
        m_applied_pause_from  = m_pause_from.load();
    }

    /// runtime threshold update (perceive.configure). The next sampled
    /// status reapplies the step at once - a policy change, unlike a cool
    /// reading, does not wait for the recovery hysteresis. The poll
    /// thread stays the step's single writer.
    void setPauseFrom (const int pause_from)
    {
        m_pause_from = clampThermalPauseFrom(pause_from);
    }

    /**
     * @brief feed one sampled status; returns the applied decision.
     *        Escalation is immediate; recovery needs cooldown_samples
     *        consecutive lower reads. UNKNOWN samples hold the step.
     */
    Decision update (const int status)
    {
        const int previous_step = m_step;

        const int pause_from = m_pause_from.load();
        const bool threshold_changed = (pause_from != m_applied_pause_from);
        m_applied_pause_from = pause_from;

        const int demanded = thermalStepForStatus(status, pause_from);
        if (threshold_changed && demanded != THERMAL_STEP_HOLD && demanded != m_step)
        {
            m_step = demanded;              // a policy change applies at once
            m_cooler_samples = 0;
        }
        else if (demanded > m_step)
        {
            m_step = demanded;              // escalate immediately
            m_cooler_samples = 0;
        }
        else if (demanded >= THERMAL_STEP_NORMAL && demanded < m_step)
        {
            if (++m_cooler_samples >= m_cooldown_samples)
            {
                m_step = demanded;          // sustained cool read: recover
                m_cooler_samples = 0;
            }
        }
        else if (demanded == m_step)
        {
            m_cooler_samples = 0;
        }
        // demanded == THERMAL_LEVEL_UNKNOWN: hold, keep the cool count

        Decision decision;
        decision.step   = m_step;
        decision.stride = thermalStrideForStep(m_base_stride, m_step);
        decision.pause  = (m_step >= THERMAL_STEP_PAUSED);
        decision.edge   = (m_step != previous_step);
        return decision;
    }

    /**
     * @brief back to the NORMAL step (DE-0278): called on the poll thread
     *        when the governor is re-enabled after a runtime disable, so
     *        the step does not jump back to the pre-disable value. A
     *        still-hot unit re-escalates on the next sample - escalation
     *        has no hysteresis.
     */
    void reset ()
    {
        m_step = THERMAL_STEP_NORMAL;
        m_cooler_samples = 0;
    }

    int step()      const { return m_step; }
    int stride()    const { return thermalStrideForStep(m_base_stride, m_step); }
    int pauseFrom() const { return m_pause_from.load(); }

private:
    int m_base_stride      = 5;
    int m_cooldown_samples = 3;
    std::atomic<int> m_pause_from{THERMAL_LEVEL_CRITICAL};
    int m_applied_pause_from = THERMAL_LEVEL_CRITICAL;  // poll-thread copy
    int m_step           = THERMAL_STEP_NORMAL;
    int m_cooler_samples = 0;
};

/**
 * @brief one thermal status sample for the governor, or
 *        THERMAL_LEVEL_UNKNOWN when no source produced a value.
 *        Source order: the injected sim_levels sequence (config
 *        "thermal.sim"/"sim_level" - one entry per call, the last one
 *        held), then under DE_ANDROID the AThermal NDK status
 *        (libandroid, API 30+), then the app-fed thermal_feed.json in the
 *        module work dir (PowerManager status, else the battery
 *        temperature mapped through batteryTempToThermalLevel).
 */
int sampleThermalStatus (const std::vector<int>& sim_levels, size_t& sim_index);

}
}

#endif
