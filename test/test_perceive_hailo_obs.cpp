/**
 * @file test_perceive_hailo_obs.cpp
 * @brief unit test for the hailo backend's NMS-output -> obs builder
 *        (hailo_nms_obs.hpp) - the same code the backend runs on the
 *        HailoRT output tensor, exercised here on x86 with a synthetic
 *        NMS buffer. No HailoRT needed.
 *
 * Hailo NMS tensor layout (floats): per class a box count followed by
 * count * [ymin, xmin, ymax, xmax, confidence].
 *
 * Built with BUILD_TESTS=ON; run ./test/test_perceive_hailo_obs.
 */

#include <cstring>
#include <iostream>
#include <string>
#include <vector>
#include <set>

#include "../src/perceive/backends/hailo/hailo_nms_obs.hpp"

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

static const std::vector<std::string> CLASSES = {"person", "car", "dog"};

// appends one class section to an NMS buffer (count + count*5 floats)
static void appendClass(std::vector<float>& buf, const std::vector<float>& boxes)
{
    buf.push_back((float)(boxes.size() / 5));
    buf.insert(buf.end(), boxes.begin(), boxes.end());
}

static std::vector<uint8_t> toBytes(const std::vector<float>& floats)
{
    std::vector<uint8_t> bytes(floats.size() * sizeof(float));
    std::memcpy(bytes.data(), floats.data(), bytes.size());
    return bytes;
}

// a frame must survive the same strict path a consumer uses
static bool wireValid(const de::ai::ObservationFrame& f)
{
    Json_de wire;
    std::string err;
    if (!de::ai::obsBuild(f, wire, err)) { std::cerr << "obsBuild: " << err << std::endl; return false; }

    de::ai::ObservationFrame back;
    if (!de::ai::obsParse(wire, back, err)) { std::cerr << "obsParse: " << err << std::endl; return false; }

    return back.obs.size() == f.obs.size();
}

bool test_parse_and_build()
{
    std::cout << "Testing: NMS buffer -> detections -> obs..." << std::endl;

    // class 0 (person): 2 boxes; class 1 (car): none; class 2 (dog): 1 box
    std::vector<float> nms;
    appendClass(nms, {
        0.10f, 0.20f, 0.50f, 0.60f, 0.91f,   // ymin,xmin,ymax,xmax,conf
        0.30f, 0.05f, 0.45f, 0.25f, 0.70f,
    });
    appendClass(nms, {});
    appendClass(nms, {
        0.60f, 0.70f, 0.95f, 0.90f, 0.55f,
    });
    const std::vector<uint8_t> bytes = toBytes(nms);

    std::vector<de::perceive::hailo::HailoNmsDetection> detections;
    std::string err;
    ASSERT_TRUE(de::perceive::hailo::parseHailoNmsOutput(
        bytes.data(), bytes.size(), 3, {}, 0.5f, detections, err));
    ASSERT_EQ(detections.size(), (size_t) 3);
    ASSERT_EQ(detections[0].class_index, (size_t) 0);
    ASSERT_EQ(detections[2].class_index, (size_t) 2);

    de::ai::ObservationFrame frame;
    frame.cam_id = "DE-IMX500";
    frame.tm_capture = 123456789;
    de::perceive::hailo::hailoNmsToObservations(detections, CLASSES, frame);

    ASSERT_EQ(frame.obs.size(), (size_t) 3);

    // ymin,xmin,ymax,xmax -> top-left x,y,w,h
    const de::ai::Observation& o0 = frame.obs[0];
    ASSERT_EQ(o0.cls, std::string("person"));
    ASSERT_TRUE(o0.has_cls_id && o0.cls_id == 0);
    ASSERT_TRUE(o0.conf > 0.90 && o0.conf < 0.92);
    ASSERT_TRUE(o0.x > 0.19 && o0.x < 0.21);
    ASSERT_TRUE(o0.y > 0.09 && o0.y < 0.11);
    ASSERT_TRUE(o0.w > 0.39 && o0.w < 0.41);   // 0.60 - 0.20
    ASSERT_TRUE(o0.h > 0.39 && o0.h < 0.41);   // 0.50 - 0.10

    const de::ai::Observation& o2 = frame.obs[2];
    ASSERT_EQ(o2.cls, std::string("dog"));
    ASSERT_TRUE(o2.conf > 0.54 && o2.conf < 0.56);

    ASSERT_TRUE(wireValid(frame));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_class_and_confidence_filters()
{
    std::cout << "Testing: class filter + confidence threshold..." << std::endl;

    std::vector<float> nms;
    appendClass(nms, {0.10f, 0.20f, 0.50f, 0.60f, 0.91f});
    appendClass(nms, {0.10f, 0.10f, 0.20f, 0.20f, 0.30f});  // below threshold
    appendClass(nms, {0.60f, 0.70f, 0.95f, 0.90f, 0.55f});
    const std::vector<uint8_t> bytes = toBytes(nms);

    std::vector<de::perceive::hailo::HailoNmsDetection> detections;
    std::string err;

    // confidence filter drops the 0.30 box
    ASSERT_TRUE(de::perceive::hailo::parseHailoNmsOutput(
        bytes.data(), bytes.size(), 3, {}, 0.5f, detections, err));
    ASSERT_EQ(detections.size(), (size_t) 2);

    // allowed-class filter keeps only class 2, and still skips its boxes cleanly
    detections.clear();
    ASSERT_TRUE(de::perceive::hailo::parseHailoNmsOutput(
        bytes.data(), bytes.size(), 3, {2}, 0.5f, detections, err));
    ASSERT_EQ(detections.size(), (size_t) 1);
    ASSERT_EQ(detections[0].class_index, (size_t) 2);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_malformed_buffers()
{
    std::cout << "Testing: truncated / empty buffers are rejected, not trusted..." << std::endl;

    std::vector<de::perceive::hailo::HailoNmsDetection> detections;
    std::string err;

    // empty buffer
    ASSERT_TRUE(!de::perceive::hailo::parseHailoNmsOutput(
        nullptr, 0, 3, {}, 0.5f, detections, err));
    ASSERT_TRUE(!err.empty());

    // declares 2 boxes but carries data for half of one
    std::vector<float> nms;
    nms.push_back(2.0f);            // class 0: 2 boxes
    nms.push_back(0.1f);            // only 1 float of box data
    const std::vector<uint8_t> bytes = toBytes(nms);
    ASSERT_TRUE(!de::perceive::hailo::parseHailoNmsOutput(
        bytes.data(), bytes.size(), 3, {}, 0.5f, detections, err));

    // fewer classes in the buffer than shape.height says
    std::vector<float> short_nms;
    appendClass(short_nms, {});
    const std::vector<uint8_t> short_bytes = toBytes(short_nms);
    ASSERT_TRUE(!de::perceive::hailo::parseHailoNmsOutput(
        short_bytes.data(), short_bytes.size(), 3, {}, 0.5f, detections, err));

    std::cout << "passed" << std::endl;
    return true;
}

int main()
{
    bool ok = true;

    ok &= test_parse_and_build();
    ok &= test_class_and_confidence_filters();
    ok &= test_malformed_buffers();

    if (ok)
    {
        std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
        return 0;
    }

    std::cout << std::endl << "TESTS FAILED" << std::endl;
    return 1;
}
