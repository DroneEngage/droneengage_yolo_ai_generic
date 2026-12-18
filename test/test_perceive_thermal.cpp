/**
 * @file test_perceive_thermal.cpp
 * @brief unit test for the AN-0202 thermal governor
 *        (perceive/thermal_governor.hpp): thermal levels are fed in and
 *        the frame_stride steps, the pause and the degraded-fact edges
 *        are checked - plus the battery-temperature fallback mapping and
 *        the degraded event's schema against the perceive advert.
 *        Pure - no device, no backend.
 *
 * Built with BUILD_TESTS=ON; run ./test/test_perceive_thermal.
 */

#include <iostream>
#include <string>
#include <vector>

#include "../src/perceive/thermal_governor.hpp"
#include "../src/perceive/perceive_capabilities.hpp"

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

using de::perceive::CThermalGovernor;
using de::perceive::THERMAL_LEVEL_NONE;
using de::perceive::THERMAL_LEVEL_LIGHT;
using de::perceive::THERMAL_LEVEL_MODERATE;
using de::perceive::THERMAL_LEVEL_SEVERE;
using de::perceive::THERMAL_LEVEL_CRITICAL;
using de::perceive::THERMAL_LEVEL_EMERGENCY;
using de::perceive::THERMAL_LEVEL_SHUTDOWN;
using de::perceive::THERMAL_LEVEL_UNKNOWN;
using de::perceive::THERMAL_STEP_CRITICAL;
using de::perceive::THERMAL_STEP_PAUSED;

static const std::vector<std::string> CLASSES = {"person", "car", "dog"};

bool test_step_mapping()
{
    std::cout << "Testing: thermal status -> step/stride mapping..." << std::endl;

    // base stride 5 with the default pause_from 4: MODERATE x2,
    // SEVERE x3, CRITICAL and above pauses
    CThermalGovernor governor({5, 3});
    CThermalGovernor::Decision d;

    d = governor.update(THERMAL_LEVEL_NONE);
    ASSERT_TRUE(d.step == 0 && d.stride == 5 && !d.pause && !d.edge);

    d = governor.update(THERMAL_LEVEL_LIGHT);
    ASSERT_TRUE(d.step == 0 && d.stride == 5 && !d.pause && !d.edge);

    d = governor.update(THERMAL_LEVEL_MODERATE);
    ASSERT_TRUE(d.step == 1 && d.stride == 10 && !d.pause && d.edge);

    d = governor.update(THERMAL_LEVEL_SEVERE);
    ASSERT_TRUE(d.step == 2 && d.stride == 15 && !d.pause && d.edge);

    d = governor.update(THERMAL_LEVEL_CRITICAL);
    ASSERT_TRUE(d.step == THERMAL_STEP_PAUSED && d.pause && d.edge);

    // deeper levels stay on the paused step with no new edge
    d = governor.update(THERMAL_LEVEL_EMERGENCY);
    ASSERT_TRUE(d.step == THERMAL_STEP_PAUSED && d.pause && !d.edge);
    d = governor.update(THERMAL_LEVEL_SHUTDOWN);
    ASSERT_TRUE(d.step == THERMAL_STEP_PAUSED && d.pause && !d.edge);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_pause_thresholds()
{
    std::cout << "Testing: pause_from selects throttle vs pause..." << std::endl;

    // pause_from 5: CRITICAL throttles at base x4 and detection continues;
    // EMERGENCY is the first pausing status
    CThermalGovernor governor5({5, 3, 5});
    CThermalGovernor::Decision d = governor5.update(THERMAL_LEVEL_CRITICAL);
    ASSERT_TRUE(d.step == THERMAL_STEP_CRITICAL);
    ASSERT_TRUE(d.stride == 20 && !d.pause && d.edge);
    d = governor5.update(THERMAL_LEVEL_CRITICAL);
    ASSERT_TRUE(d.step == THERMAL_STEP_CRITICAL && d.stride == 20 && !d.edge);
    d = governor5.update(THERMAL_LEVEL_EMERGENCY);
    ASSERT_TRUE(d.step == THERMAL_STEP_PAUSED && d.pause && d.edge);

    // pause_from 7 never pauses: every critical-or-hotter status in the
    // 0..6 scale uses the same x4 throttle step
    CThermalGovernor governor7({5, 3, 7});
    d = governor7.update(THERMAL_LEVEL_CRITICAL);
    ASSERT_TRUE(d.step == THERMAL_STEP_CRITICAL && d.stride == 20 && !d.pause && d.edge);
    d = governor7.update(THERMAL_LEVEL_EMERGENCY);
    ASSERT_TRUE(d.step == THERMAL_STEP_CRITICAL && d.stride == 20 && !d.pause && !d.edge);
    d = governor7.update(THERMAL_LEVEL_SHUTDOWN);
    ASSERT_TRUE(d.step == THERMAL_STEP_CRITICAL && d.stride == 20 && !d.pause && !d.edge);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_pause_from_runtime_and_clamp()
{
    std::cout << "Testing: runtime pause_from update + clamping..." << std::endl;

    // a runtime update feeds the next governor sample: lowering 5 -> 4
    // makes the same CRITICAL status pause
    CThermalGovernor governor({5, 3, 5});
    CThermalGovernor::Decision d = governor.update(THERMAL_LEVEL_CRITICAL);
    ASSERT_TRUE(d.step == THERMAL_STEP_CRITICAL && !d.pause);
    governor.setPauseFrom(THERMAL_LEVEL_CRITICAL);
    d = governor.update(THERMAL_LEVEL_CRITICAL);
    ASSERT_TRUE(d.step == THERMAL_STEP_PAUSED && d.pause && d.edge);

    // raising the threshold releases the same hot status at once: a
    // policy change does not wait for the recovery hysteresis
    governor.setPauseFrom(THERMAL_LEVEL_EMERGENCY);
    d = governor.update(THERMAL_LEVEL_CRITICAL);
    ASSERT_TRUE(d.step == THERMAL_STEP_CRITICAL && d.stride == 20 && !d.pause && d.edge);

    // values outside 4..7 clamp into range instead of failing
    ASSERT_TRUE(de::perceive::clampThermalPauseFrom(0) == THERMAL_LEVEL_CRITICAL);
    ASSERT_TRUE(de::perceive::clampThermalPauseFrom(99) == 7);
    governor.setPauseFrom(99);
    ASSERT_TRUE(governor.pauseFrom() == 7);
    governor.setPauseFrom(0);
    ASSERT_TRUE(governor.pauseFrom() == THERMAL_LEVEL_CRITICAL);

    CThermalGovernor clamped({5, 3, 99});
    ASSERT_TRUE(clamped.pauseFrom() == 7);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_hysteresis()
{
    std::cout << "Testing: recovery hysteresis (cooldown_samples)..." << std::endl;

    CThermalGovernor governor({5, 3});
    CThermalGovernor::Decision d;

    governor.update(THERMAL_LEVEL_MODERATE);   // step 1
    governor.update(THERMAL_LEVEL_SEVERE);     // step 2

    // two cool samples are not enough: the step holds
    d = governor.update(THERMAL_LEVEL_NONE);
    ASSERT_TRUE(d.step == 2 && !d.edge);
    d = governor.update(THERMAL_LEVEL_LIGHT);
    ASSERT_TRUE(d.step == 2 && !d.edge);

    // a sample at the applied step's level resets the cool count without
    // an edge
    d = governor.update(THERMAL_LEVEL_SEVERE);
    ASSERT_TRUE(d.step == 2 && !d.edge);

    d = governor.update(THERMAL_LEVEL_NONE);
    ASSERT_TRUE(d.step == 2 && !d.edge);
    d = governor.update(THERMAL_LEVEL_NONE);
    ASSERT_TRUE(d.step == 2 && !d.edge);
    d = governor.update(THERMAL_LEVEL_NONE);
    ASSERT_TRUE(d.step == 0 && d.stride == 5 && !d.pause && d.edge);

    // recovery from the paused step obeys the same cooldown
    governor.update(THERMAL_LEVEL_CRITICAL);   // step 4
    d = governor.update(THERMAL_LEVEL_MODERATE);
    ASSERT_TRUE(d.step == THERMAL_STEP_PAUSED && d.pause && !d.edge);
    d = governor.update(THERMAL_LEVEL_MODERATE);
    ASSERT_TRUE(d.step == THERMAL_STEP_PAUSED && d.pause && !d.edge);
    d = governor.update(THERMAL_LEVEL_MODERATE);
    ASSERT_TRUE(d.step == 1 && !d.pause && d.stride == 10 && d.edge);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_unknown_holds_step()
{
    std::cout << "Testing: UNKNOWN samples hold the applied step..." << std::endl;

    CThermalGovernor governor({5, 3});
    governor.update(THERMAL_LEVEL_SEVERE);     // step 2

    // a lost source must not silently un-throttle and must not break
    // the cool-down count either
    CThermalGovernor::Decision d = governor.update(THERMAL_LEVEL_UNKNOWN);
    ASSERT_TRUE(d.step == 2 && !d.edge);
    d = governor.update(THERMAL_LEVEL_NONE);
    ASSERT_TRUE(d.step == 2 && !d.edge);
    d = governor.update(THERMAL_LEVEL_UNKNOWN);
    ASSERT_TRUE(d.step == 2 && !d.edge);
    d = governor.update(THERMAL_LEVEL_NONE);
    ASSERT_TRUE(d.step == 2 && !d.edge);
    d = governor.update(THERMAL_LEVEL_NONE);
    ASSERT_TRUE(d.step == 0 && d.edge);   // 3rd cool sample recovers

    std::cout << "passed" << std::endl;
    return true;
}

bool test_degraded_fact_edges()
{
    std::cout << "Testing: degraded fact - edge-only, payload shape..." << std::endl;

    // a heat/recover run: each step edge is one fact; steady samples
    // produce none
    const int run[] = {
        THERMAL_LEVEL_MODERATE, THERMAL_LEVEL_MODERATE,
        THERMAL_LEVEL_SEVERE, THERMAL_LEVEL_CRITICAL,
        THERMAL_LEVEL_CRITICAL,
        THERMAL_LEVEL_NONE, THERMAL_LEVEL_NONE, THERMAL_LEVEL_NONE};

    CThermalGovernor governor({5, 3});
    int edges = 0;
    Json_de last_payload;
    for (const int status : run)
    {
        const CThermalGovernor::Decision d = governor.update(status);
        if (!d.edge) continue;
        ++edges;
        last_payload = de::perceive::thermalDegradedPayload(status, d.stride, d.pause);
        ASSERT_TRUE(last_payload.value("reason", "") == "thermal");
        ASSERT_TRUE(last_payload.value("level", -1) == status);
        ASSERT_TRUE(last_payload.value("stride", -1) == d.stride);
        ASSERT_TRUE(last_payload.value("paused", false) == d.pause);
    }

    // edges: ->1 (moderate), ->2 (severe), ->3 (critical), ->0 (3rd none)
    ASSERT_TRUE(edges == 4);
    ASSERT_TRUE(last_payload.value("paused", true) == false);
    ASSERT_TRUE(last_payload.value("stride", -1) == 5);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_governor_reset()
{
    std::cout << "Testing: reset() returns the governor to NORMAL (DE-0278)..." << std::endl;

    // the runtime thermal_enabled toggle calls reset() on re-enable: a
    // paused/throttled governor must not jump back to its old step
    CThermalGovernor governor({5, 3});
    governor.update(THERMAL_LEVEL_CRITICAL);    // step 4, paused
    ASSERT_TRUE(governor.step() == THERMAL_STEP_PAUSED);

    governor.reset();
    ASSERT_TRUE(governor.step() == 0);
    ASSERT_TRUE(governor.stride() == 5);

    // after reset a still-hot unit re-escalates on the next sample
    const CThermalGovernor::Decision d = governor.update(THERMAL_LEVEL_CRITICAL);
    ASSERT_TRUE(d.step == THERMAL_STEP_PAUSED && d.pause && d.edge);

    // and a mid-cooldown reset keeps no leftover cool count
    governor.update(THERMAL_LEVEL_SEVERE);      // step 2
    governor.update(THERMAL_LEVEL_NONE);        // cool count 1
    governor.update(THERMAL_LEVEL_NONE);        // cool count 2
    governor.reset();
    governor.update(THERMAL_LEVEL_SEVERE);      // step 2 again
    CThermalGovernor::Decision d2 = governor.update(THERMAL_LEVEL_NONE);
    ASSERT_TRUE(d2.step == 2 && !d2.edge);      // count restarted at 1, not 3

    std::cout << "passed" << std::endl;
    return true;
}

bool test_battery_temp_mapping()
{
    std::cout << "Testing: battery temperature fallback mapping..." << std::endl;

    using de::perceive::batteryTempToThermalLevel;
    ASSERT_TRUE(batteryTempToThermalLevel(30.0f) == THERMAL_LEVEL_NONE);
    ASSERT_TRUE(batteryTempToThermalLevel(36.9f) == THERMAL_LEVEL_NONE);
    ASSERT_TRUE(batteryTempToThermalLevel(37.0f) == THERMAL_LEVEL_LIGHT);
    ASSERT_TRUE(batteryTempToThermalLevel(39.0f) == THERMAL_LEVEL_MODERATE);
    ASSERT_TRUE(batteryTempToThermalLevel(42.0f) == THERMAL_LEVEL_SEVERE);
    ASSERT_TRUE(batteryTempToThermalLevel(45.0f) == THERMAL_LEVEL_CRITICAL);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_advert_degraded_event()
{
    std::cout << "Testing: advert declares the degraded event + thermal state..." << std::endl;

    const Json_de advert = de::perceive::buildPerceiveAdvert(
        "de_perceive", "1.0.7", "litert", "back", CLASSES,
        10.0, 62.0, false, 0.25, 1);

    std::string err;
    ASSERT_TRUE(de::comm::capValidateAdvert(advert, err));
    if (!err.empty()) std::cerr << err << std::endl;

    // the event is the same on every platform - it lives in the shared
    // advert builder
    ASSERT_TRUE(advert.contains("events"));
    ASSERT_TRUE(advert["events"].contains("degraded"));
    const Json_de& payload_schema = advert["events"]["degraded"]["payload"];
    ASSERT_TRUE(payload_schema.contains("reason"));
    ASSERT_TRUE(payload_schema.contains("level"));
    ASSERT_TRUE(payload_schema.contains("stride"));
    ASSERT_TRUE(payload_schema.contains("paused"));

    // the emitted fact validates against its own advertised payload schema
    Json_de filled;
    ASSERT_TRUE(de::comm::capCheckParams(payload_schema,
        de::perceive::thermalDegradedPayload(THERMAL_LEVEL_SEVERE, 15, false),
        filled).empty());
    ASSERT_TRUE(de::comm::capCheckParams(payload_schema,
        de::perceive::thermalDegradedPayload(THERMAL_LEVEL_CRITICAL, 5, true),
        filled).empty());

    // the governor's fields ride the state advert too
    ASSERT_TRUE(advert["state"].contains("frame_stride"));
    ASSERT_TRUE(advert["state"].value("frame_stride", Json_de{})["default"] == 1);
    ASSERT_TRUE(advert["state"].contains("thermal_status"));
    ASSERT_TRUE(advert["state"].value("thermal_status", Json_de{})["default"] == -1);

    // DE-0278: the runtime toggle - configure declares an optional
    // thermal_enabled bool and the state carries enabled + paused
    const Json_de& configure_params = advert["actions"]["configure"]["params"];
    ASSERT_TRUE(configure_params.contains("thermal_enabled"));
    ASSERT_TRUE(configure_params["thermal_enabled"].value("optional", false) == true);
    ASSERT_TRUE(configure_params["thermal_enabled"].value("type", "") == "bool");
    ASSERT_TRUE(configure_params.contains("thermal_pause_from"));
    ASSERT_TRUE(configure_params["thermal_pause_from"].value("optional", false) == true);
    ASSERT_TRUE(configure_params["thermal_pause_from"].value("type", "") == "int");
    ASSERT_TRUE(advert["state"].contains("thermal_enabled"));
    ASSERT_TRUE(advert["state"].contains("thermal_paused"));
    ASSERT_TRUE(advert["state"].contains("thermal_pause_from"));
    ASSERT_TRUE(advert["state"]["thermal_pause_from"].value("default", -1) == 4);

    // a combined classes + thermal configure validates against the advert,
    // and a thermal-only configure needs no classes array
    Json_de filled_cfg;
    ASSERT_TRUE(de::comm::capCheckParams(configure_params,
        Json_de{{"classes", {"person"}}, {"thermal_enabled", false}},
        filled_cfg).empty());
    ASSERT_TRUE(de::comm::capCheckParams(configure_params,
        Json_de{{"thermal_pause_from", 7}},
        filled_cfg).empty());

    // and the published state carries them
    const Json_de state = de::perceive::perceiveStatePayload(
        "back", "litert", CLASSES, 10.0, 62.0, true, {}, 0.25, 10, 3,
        true, false, 7);
    ASSERT_TRUE(state.value("frame_stride", -1) == 10);
    ASSERT_TRUE(state.value("thermal_status", -1) == 3);
    ASSERT_TRUE(state.contains("thermal_enabled") && state["thermal_enabled"].is_boolean());
    ASSERT_TRUE(state.contains("thermal_paused") && state["thermal_paused"].is_boolean());
    ASSERT_TRUE(state.value("thermal_pause_from", -1) == 7);

    std::cout << "passed" << std::endl;
    return true;
}

int main()
{
    bool ok = true;

    ok &= test_step_mapping();
    ok &= test_pause_thresholds();
    ok &= test_pause_from_runtime_and_clamp();
    ok &= test_hysteresis();
    ok &= test_unknown_holds_step();
    ok &= test_governor_reset();
    ok &= test_degraded_fact_edges();
    ok &= test_battery_temp_mapping();
    ok &= test_advert_degraded_event();

    if (ok)
    {
        std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
        return 0;
    }

    std::cout << std::endl << "TESTS FAILED" << std::endl;
    return 1;
}
