/**
 * @file thermal_governor.cpp
 * @brief the device side of the thermal governor (AN-0202): where one
 *        status sample comes from.
 *
 * Source order in sampleThermalStatus():
 *   1. the injected sim_levels sequence (config "thermal.sim") - bench
 *      and phone verification without real heat;
 *   2. DE_ANDROID: AThermal_getCurrentThermalStatus (NDK, API 30+).
 *      minSdk is lower, so the symbols are resolved out of libandroid.so
 *      by dlopen/dlsym instead of the thermal.h declarations;
 *   3. the fallback the task prescribes - the battery temperature from
 *      the app. The hosting service writes thermal_feed.json into the
 *      module work dir (the native CWD) with the PowerManager thermal
 *      status and/or the ACTION_BATTERY_CHANGED temperature; an unknown
 *      status falls back to mapping temp10 tenths-C through
 *      batteryTempToThermalLevel();
 *   4. THERMAL_LEVEL_UNKNOWN - the governor holds the current step.
 */

#include <fstream>
#include <iostream>

#include "../helpers/colors.hpp"
#include "thermal_governor.hpp"

#ifdef DE_ANDROID
#include <dlfcn.h>
#endif

using namespace de::perceive;

/// the app-fed fallback file, written by the hosting service into the
/// module work dir: {"status": <PowerManager int, -1 when absent>,
/// "temp10": <battery temperature in tenths of a degree C>}
static const char* THERMAL_FEED_FILE = "thermal_feed.json";

#ifdef DE_ANDROID
namespace
{

// AThermal NDK entry points (android/thermal.h, API 30+) resolved lazily
// out of libandroid.so - minSdk is below 30, so the header declarations
// are not compiled in.
typedef void* (*AThermalAcquireManagerFn)();
typedef int   (*AThermalGetStatusFn)(void* manager);

bool g_athermal_probed = false;
AThermalGetStatusFn g_athermal_get_status = nullptr;
void* g_athermal_manager = nullptr;

/**
 * @return the AThermal status 0..6, or THERMAL_LEVEL_UNKNOWN when the
 *         device has no thermal service (API < 30).
 */
int athermalStatus()
{
    if (!g_athermal_probed)
    {
        g_athermal_probed = true;
        void* lib = dlopen("libandroid.so", RTLD_NOW | RTLD_LOCAL);
        if (lib != nullptr)
        {
            auto acquire = reinterpret_cast<AThermalAcquireManagerFn>(
                dlsym(lib, "AThermal_acquireManager"));
            g_athermal_get_status = reinterpret_cast<AThermalGetStatusFn>(
                dlsym(lib, "AThermal_getCurrentThermalStatus"));
            if (acquire != nullptr && g_athermal_get_status != nullptr)
            {
                g_athermal_manager = acquire();
            }
            else
            {
                g_athermal_get_status = nullptr;
            }
        }
        if (g_athermal_manager == nullptr)
        {
            g_athermal_get_status = nullptr;
        }
    }

    if (g_athermal_get_status == nullptr || g_athermal_manager == nullptr)
    {
        return THERMAL_LEVEL_UNKNOWN;
    }
    return g_athermal_get_status(g_athermal_manager);
}

} // namespace
#endif

/**
 * @brief read the app-fed thermal_feed.json: "status" wins (it is the
 *        PowerManager thermal status, same scale as AThermal); without
 *        it "temp10" maps through batteryTempToThermalLevel.
 */
static int thermalFeedStatus()
{
    std::ifstream feed(THERMAL_FEED_FILE);
    if (!feed.good())
    {
        return THERMAL_LEVEL_UNKNOWN;
    }

    Json_de json;
    try
    {
        feed >> json;
    }
    catch (...)
    {
        return THERMAL_LEVEL_UNKNOWN;   // torn write - next poll retries
    }

    if (json.contains("status") && json["status"].is_number()
        && json["status"].get<int>() >= THERMAL_LEVEL_NONE)
    {
        return json["status"].get<int>();
    }

    if (json.contains("temp10") && json["temp10"].is_number())
    {
        const float temp_c = json["temp10"].get<float>() / 10.0f;
        return batteryTempToThermalLevel(temp_c);
    }

    return THERMAL_LEVEL_UNKNOWN;
}

int de::perceive::sampleThermalStatus (const std::vector<int>& sim_levels, size_t& sim_index)
{
    if (!sim_levels.empty())
    {
        const int level = sim_levels[sim_index];
        if (sim_index + 1 < sim_levels.size())
        {
            ++sim_index;    // walk the sequence; the last entry is held
        }
        return level;
    }

#ifdef DE_ANDROID
    const int status = athermalStatus();
    if (status != THERMAL_LEVEL_UNKNOWN)
    {
        return status;
    }
#endif

    return thermalFeedStatus();
}
