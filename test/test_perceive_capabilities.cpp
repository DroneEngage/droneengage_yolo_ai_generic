/**
 * @file test_perceive_capabilities.cpp
 * @brief unit test for the perceive capability advert + the MP-0215
 *        configure/restore contract (perceive_capabilities.hpp) - the
 *        pure builders a de.cap/1 invoke validates against, exercised
 *        here without a backend. No ONNX, no camera.
 *
 * Built with BUILD_TESTS=ON; run ./test/test_perceive_capabilities.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "../src/perceive/perceive_capabilities.hpp"

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

static const std::vector<std::string> CLASSES = {"person", "car", "dog"};

static Json_de buildAdvert(const std::string& cam_id = "rgb")
{
    return de::perceive::buildPerceiveAdvert(
        "de_perceive", "1.0.0", "onnx", cam_id, CLASSES,
        5.0, 62.0, false, 0.25);
}

bool test_namespace_naming()
{
    std::cout << "Testing: perceive_<cam_id> namespace naming..." << std::endl;

    ASSERT_TRUE(de::perceive::perceiveNamespace("") == "perceive");
    ASSERT_TRUE(de::perceive::perceiveNamespace("rgb") == "perceive_rgb");
    ASSERT_TRUE(de::perceive::perceiveNamespace("IR-Cam.1") == "perceive_ir_cam_1");
    // MP-0269: a device-path cam_id sanitizes into the namespace grammar
    ASSERT_TRUE(de::perceive::perceiveNamespace("/dev/video1") == "perceive__dev_video1");

    std::cout << "passed" << std::endl;
    return true;
}

bool test_advert_validates()
{
    std::cout << "Testing: advert passes capValidateAdvert..." << std::endl;

    const Json_de advert = buildAdvert();
    std::string err;
    ASSERT_TRUE(de::comm::capValidateAdvert(advert, err));
    if (!err.empty()) std::cerr << err << std::endl;

    ASSERT_TRUE(advert.value("ns", "") == "perceive_rgb");
    ASSERT_TRUE(advert["actions"].contains("configure"));
    ASSERT_TRUE(advert["actions"].contains("restore"));
    ASSERT_TRUE(advert["state"].contains("classes"));
    ASSERT_TRUE(advert["state"].contains("detecting"));
    ASSERT_TRUE(advert["state"].contains("active_classes"));
    ASSERT_TRUE(advert["state"].contains("min_conf"));

    // MP-0269: a device-path cam_id advertises the sanitized namespace and
    // still passes capValidateAdvert; an empty cam_id keeps bare 'perceive'
    const Json_de path_advert = buildAdvert("/dev/video1");
    ASSERT_TRUE(path_advert.value("ns", "") == "perceive__dev_video1");
    ASSERT_TRUE(de::comm::capValidateAdvert(path_advert, err));
    const Json_de bare_advert = buildAdvert("");
    ASSERT_TRUE(bare_advert.value("ns", "") == "perceive");
    ASSERT_TRUE(de::comm::capValidateAdvert(bare_advert, err));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_configure_params()
{
    std::cout << "Testing: configure params validate against the advert..." << std::endl;

    const Json_de advert = buildAdvert();
    const Json_de& schema = advert["actions"]["configure"]["params"];
    Json_de filled;

    // the mission-step payload: labels + confidence + cam pin
    ASSERT_TRUE(de::comm::capCheckParams(schema,
        Json_de{{"classes", {"person"}}, {"min_conf", 0.6}, {"cam", "rgb"}},
        filled).empty());
    ASSERT_TRUE(filled.contains("classes") && filled["classes"].is_array());

    // classes is optional so a thermal-only or detecting-only configure
    // passes schema validation; the action handler still refuses a
    // configure with no effective field
    ASSERT_TRUE(de::comm::capCheckParams(schema, Json_de{{"thermal_enabled", false}},
        filled).empty());
    ASSERT_TRUE(de::comm::capCheckParams(schema, Json_de{{"thermal_pause_from", 7}},
        filled).empty());

    // a detecting-only configure is valid, with or without a class list
    ASSERT_TRUE(de::comm::capCheckParams(schema, Json_de{{"detecting", false}},
        filled).empty());
    ASSERT_TRUE(de::comm::capCheckParams(schema,
        Json_de{{"classes", {"person"}}, {"detecting", true}}, filled).empty());
    ASSERT_TRUE(!de::comm::capCheckParams(schema, Json_de{{"detecting", "off"}},
        filled).empty());

    // thermal_pause_from deliberately carries no schema min/max: an
    // out-of-range integer passes validation and the module clamps it
    ASSERT_TRUE(de::comm::capCheckParams(schema, Json_de{{"thermal_pause_from", 0}},
        filled).empty());
    ASSERT_TRUE(de::comm::capCheckParams(schema, Json_de{{"thermal_pause_from", 99}},
        filled).empty());
    ASSERT_TRUE(!de::comm::capCheckParams(schema,
        Json_de{{"thermal_pause_from", "never"}}, filled).empty());

    // empty classes is legal ("perceive nothing")
    ASSERT_TRUE(de::comm::capCheckParams(schema, Json_de{{"classes", Json_de::array()}},
        filled).empty());

    // bad types rejected
    ASSERT_TRUE(!de::comm::capCheckParams(schema, Json_de{{"classes", "person"}},
        filled).empty());
    ASSERT_TRUE(!de::comm::capCheckParams(schema,
        Json_de{{"classes", {1, 2}}}, filled).empty());
    ASSERT_TRUE(!de::comm::capCheckParams(schema,
        Json_de{{"classes", {"person"}}, {"min_conf", 1.5}}, filled).empty());
    ASSERT_TRUE(!de::comm::capCheckParams(schema,
        Json_de{{"classes", {"person"}}, {"bogus", 1}}, filled).empty());

    // restore takes no required params
    const Json_de& restore_schema = advert["actions"]["restore"]["params"];
    ASSERT_TRUE(de::comm::capCheckParams(restore_schema, Json_de::object(), filled).empty());
    ASSERT_TRUE(de::comm::capCheckParams(restore_schema, Json_de{{"cam", "rgb"}}, filled).empty());

    std::cout << "passed" << std::endl;
    return true;
}

bool test_labels_to_indices()
{
    std::cout << "Testing: labels -> class indices..." << std::endl;

    Json_de indices;
    std::string err;

    ASSERT_TRUE(de::perceive::perceiveLabelsToIndices(
        Json_de{"person", "dog"}, CLASSES, indices, err));
    ASSERT_TRUE(indices.size() == 2);
    ASSERT_TRUE(indices[0].get<size_t>() == 0);
    ASSERT_TRUE(indices[1].get<size_t>() == 2);

    // empty = every class
    ASSERT_TRUE(de::perceive::perceiveLabelsToIndices(Json_de::array(), CLASSES, indices, err));
    ASSERT_TRUE(indices.empty());

    // unknown label rejected, naming it
    ASSERT_TRUE(!de::perceive::perceiveLabelsToIndices(Json_de{"person", "bicycle"},
        CLASSES, indices, err));
    ASSERT_TRUE(err.find("bicycle") != std::string::npos);

    // non-string entries rejected
    ASSERT_TRUE(!de::perceive::perceiveLabelsToIndices(Json_de{3}, CLASSES, indices, err));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_default_classes()
{
    std::cout << "Testing: auto_enable_classes default list (GL-0494)..." << std::endl;

    Json_de indices;
    std::vector<std::string> accepted;
    std::vector<std::string> skipped;

    // known labels map to indices, in order
    de::perceive::perceiveDefaultClasses(Json_de{"dog", "person"}, CLASSES,
        indices, accepted, skipped);
    ASSERT_TRUE(indices.size() == 2);
    ASSERT_TRUE(indices[0].get<size_t>() == 2);
    ASSERT_TRUE(indices[1].get<size_t>() == 0);
    ASSERT_TRUE(accepted.size() == 2 && accepted[0] == "dog" && accepted[1] == "person");
    ASSERT_TRUE(skipped.empty());

    // an unknown label and a non-string are skipped, the rest is kept
    de::perceive::perceiveDefaultClasses(Json_de{"person", "bicycle", 3, "car"}, CLASSES,
        indices, accepted, skipped);
    ASSERT_TRUE(indices.size() == 2);
    ASSERT_TRUE(accepted.size() == 2 && accepted[0] == "person" && accepted[1] == "car");
    ASSERT_TRUE(skipped.size() == 2 && skipped[0] == "bicycle" && skipped[1] == "3");

    // a label given twice is kept once
    de::perceive::perceiveDefaultClasses(Json_de{"car", "car"}, CLASSES,
        indices, accepted, skipped);
    ASSERT_TRUE(indices.size() == 1 && accepted.size() == 1);

    // empty, all unknown, or not an array = every class
    de::perceive::perceiveDefaultClasses(Json_de::array(), CLASSES, indices, accepted, skipped);
    ASSERT_TRUE(indices.empty() && accepted.empty());
    de::perceive::perceiveDefaultClasses(Json_de{"bicycle"}, CLASSES, indices, accepted, skipped);
    ASSERT_TRUE(indices.empty() && accepted.empty() && skipped.size() == 1);
    de::perceive::perceiveDefaultClasses(Json_de("person"), CLASSES, indices, accepted, skipped);
    ASSERT_TRUE(indices.empty() && accepted.empty());

    std::cout << "passed" << std::endl;
    return true;
}

bool test_saved_state_codec()
{
    std::cout << "Testing: saved perceive state encode/decode (GL-0498)..." << std::endl;

    de::perceive::PerceiveSavedState state;
    unsigned int detecting_value = 99;

    // empty selection round-trip
    std::string encoded = de::perceive::perceiveEncodeSavedState(true, {}, detecting_value);
    ASSERT_TRUE(detecting_value == 1);
    ASSERT_TRUE(de::perceive::perceiveDecodeSavedState(encoded, detecting_value, CLASSES, state));
    ASSERT_TRUE(state.detecting == true);
    ASSERT_TRUE(state.classes.empty());
    ASSERT_TRUE(state.indices.empty());
    ASSERT_TRUE(state.skipped.empty());

    // one class round-trip
    encoded = de::perceive::perceiveEncodeSavedState(true, {"person"}, detecting_value);
    ASSERT_TRUE(de::perceive::perceiveDecodeSavedState(encoded, detecting_value, CLASSES, state));
    ASSERT_TRUE(state.classes.size() == 1 && state.classes[0] == "person");
    ASSERT_TRUE(state.indices.size() == 1 && state.indices[0].get<size_t>() == 0);

    // many classes keep their order
    encoded = de::perceive::perceiveEncodeSavedState(true, {"dog", "car", "person"}, detecting_value);
    ASSERT_TRUE(de::perceive::perceiveDecodeSavedState(encoded, detecting_value, CLASSES, state));
    ASSERT_TRUE(state.classes.size() == 3);
    ASSERT_TRUE(state.classes[0] == "dog" && state.classes[1] == "car" && state.classes[2] == "person");
    ASSERT_TRUE(state.indices[0].get<size_t>() == 2);
    ASSERT_TRUE(state.indices[1].get<size_t>() == 1);
    ASSERT_TRUE(state.indices[2].get<size_t>() == 0);

    // unknown labels are skipped without dropping the known labels
    encoded = de::perceive::perceiveEncodeSavedState(true, {"person", "bicycle", "dog"}, detecting_value);
    ASSERT_TRUE(de::perceive::perceiveDecodeSavedState(encoded, detecting_value, CLASSES, state));
    ASSERT_TRUE(state.classes.size() == 2 && state.classes[0] == "person" && state.classes[1] == "dog");
    ASSERT_TRUE(state.skipped.size() == 1 && state.skipped[0] == "bicycle");

    // detecting off survives the round-trip and keeps the classes
    encoded = de::perceive::perceiveEncodeSavedState(false, {"dog", "person"}, detecting_value);
    ASSERT_TRUE(detecting_value == 0);
    ASSERT_TRUE(de::perceive::perceiveDecodeSavedState(encoded, detecting_value, CLASSES, state));
    ASSERT_TRUE(state.detecting == false);
    ASSERT_TRUE(state.classes.size() == 2);

    // malformed or wrong-shape stored text is not a saved state
    ASSERT_TRUE(!de::perceive::perceiveDecodeSavedState("not-json", 1, CLASSES, state));
    ASSERT_TRUE(!de::perceive::perceiveDecodeSavedState("\"person\"", 1, CLASSES, state));
    ASSERT_TRUE(!de::perceive::perceiveDecodeSavedState("[]", 2, CLASSES, state));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_min_conf_range()
{
    std::cout << "Testing: min_conf range check..." << std::endl;

    ASSERT_TRUE(de::perceive::perceiveMinConfValid(0.0));
    ASSERT_TRUE(de::perceive::perceiveMinConfValid(0.6));
    ASSERT_TRUE(de::perceive::perceiveMinConfValid(1.0));
    ASSERT_TRUE(!de::perceive::perceiveMinConfValid(-0.1));
    ASSERT_TRUE(!de::perceive::perceiveMinConfValid(1.5));
    ASSERT_TRUE(!de::perceive::perceiveMinConfValid(std::nan("")));
    ASSERT_TRUE(!de::perceive::perceiveMinConfValid(std::numeric_limits<double>::infinity()));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_state_payload()
{
    std::cout << "Testing: live-state payload shape..." << std::endl;

    const Json_de state = de::perceive::perceiveStatePayload(
        "rgb", "onnx", CLASSES, 5.0, 62.0, true, {"person"}, 0.6);

    ASSERT_TRUE(state.value("cam_id", "") == "rgb");
    ASSERT_TRUE(state.value("backend", "") == "onnx");
    ASSERT_TRUE(state.value("detecting", false) == true);
    ASSERT_TRUE(state["active_classes"].size() == 1);
    ASSERT_TRUE(state["active_classes"][0] == "person");
    ASSERT_TRUE(state.value("min_conf", 0.0) == 0.6);
    ASSERT_TRUE(state["classes"].size() == 3);   // vocabulary, not the filter
    ASSERT_TRUE(state.value("thermal_pause_from", -1) == 4);

    std::cout << "passed" << std::endl;
    return true;
}

int main()
{
    bool ok = true;

    ok &= test_namespace_naming();
    ok &= test_advert_validates();
    ok &= test_configure_params();
    ok &= test_labels_to_indices();
    ok &= test_default_classes();
    ok &= test_saved_state_codec();
    ok &= test_min_conf_range();
    ok &= test_state_payload();

    if (ok)
    {
        std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
        return 0;
    }

    std::cout << std::endl << "TESTS FAILED" << std::endl;
    return 1;
}
