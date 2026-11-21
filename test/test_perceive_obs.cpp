/**
 * @file test_perceive_obs.cpp
 * @brief integration test: the ONNX backend publishes one observation
 *        frame per processed image carrying EVERY detection.
 *
 * Uses models/yolo11n/yolo11n.onnx and test/data/test-image-640x640.jpg. Built with
 * BUILD_TESTS=ON; run with `make run_perceive_tests` in the build dir or
 * ./test/test_perceive_obs [model.onnx] [image.jpg] [config.json].
 *
 * class_names come from the module config (de_perceive.config.module.json)
 * so a custom model's label list only needs editing in the config, not in
 * this test. An optional 3rd argument points at a different config file; if
 * no usable list is found the COCO-80 default is used.
 */

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "../src/de_common/de_databus/messages.hpp"
#include "../src/perceive/perceive_backend.hpp"
#include "../src/perceive/tracking_sink.hpp"
#include "../src/perceive/model_package.hpp"
#include "../src/perceive/backends/onnx/yolo_generic_detector_11.hpp"
#include "../src/perceive/backends/onnx/onnx_backend_factory.hpp"

#ifndef PERCEIVE_SOURCE_DIR
#define PERCEIVE_SOURCE_DIR "."
#endif

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

// COCO-80 fallback, used only when the config carries no class_names.
static const std::vector<std::string> COCO_DEFAULT = {
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
    "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball",
    "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair",
    "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
    "toothbrush"
};

static std::vector<std::string> g_classes = COCO_DEFAULT;

// the module config files allow C-style comments; strip // lines outside strings
static std::string stripLineComments(const std::string& text)
{
    std::string out;
    out.reserve(text.size());
    bool in_string = false;
    for (size_t i = 0; i < text.size(); ++i)
    {
        const char ch = text[i];
        if (in_string)
        {
            out.push_back(ch);
            if (ch == '\\' && i + 1 < text.size()) { out.push_back(text[++i]); continue; }
            if (ch == '"') in_string = false;
            continue;
        }
        if (ch == '"') { in_string = true; out.push_back(ch); continue; }
        if (ch == '/' && i + 1 < text.size() && text[i + 1] == '/')
        {
            while (i < text.size() && text[i] != '\n') ++i;
            if (i < text.size()) out.push_back('\n');
            continue;
        }
        out.push_back(ch);
    }
    return out;
}

static bool loadClassNamesFromConfig(const std::string& config_path)
{
    std::ifstream in(config_path);
    if (!in.is_open())
    {
        return false;
    }
    std::stringstream buffer;
    buffer << in.rdbuf();

    Json_de root = Json_de::parse(stripLineComments(buffer.str()), nullptr, false);
    if (root.is_discarded() || !root.contains("class_names") || !root["class_names"].is_array()
        || root["class_names"].empty())
    {
        return false;
    }

    g_classes.clear();
    for (const auto& entry : root["class_names"])
    {
        g_classes.push_back(entry.get<std::string>());
    }
    return true;
}

class CollectingSink : public de::perceive::IObservationSink
{
public:
    std::vector<de::ai::ObservationFrame> frames;
    std::vector<int> statuses;

    void onObservations(const de::ai::ObservationFrame& frame) override { frames.push_back(frame); }
    void onDetectionStatus(const int& status) override { statuses.push_back(status); }
    void onOverlayDetections(const Json_de) override {}
    void onOverlayRemove() override {}
};

// release the ONNX session (and CUDA) while the process is still alive: the
// backend is a process-wide singleton and CUDA cannot be freed from a static
// destructor after the driver shut down
struct BackendGuard
{
    ~BackendGuard() { de::yolo_generic::CYOLOGenericDetector::getInstance().uninit(); }
};

static std::string g_model;
static cv::Mat g_image;

static de::perceive::BackendConfig makeConfig()
{
    de::perceive::BackendConfig c;
    c.cam_id = "DE-TEST-CAM";
    c.model_path = g_model;
    c.class_names = g_classes;
    return c;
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

bool test_all_detections_published()
{
    std::cout << "Testing: one frame carrying every detection..." << std::endl;

    CollectingSink sink;
    BackendGuard guard;
    auto& backend = de::yolo_generic::CYOLOGenericDetector::getInstance();
    ASSERT_TRUE(backend.initModel(makeConfig(), &sink));

    ASSERT_TRUE(backend.processImage(g_image));
    ASSERT_EQ(sink.frames.size(), (size_t) 1);

    const de::ai::ObservationFrame& f = sink.frames[0];
    ASSERT_EQ(f.cam_id, std::string("DE-TEST-CAM"));
    ASSERT_TRUE(f.tm_capture > 0);
    ASSERT_TRUE(wireValid(f));

    // more than one box on this image: nothing is reduced to a single best box
    ASSERT_TRUE(f.obs.size() >= 2);

    bool has_person = false;
    for (const auto& o : f.obs)
    {
        ASSERT_TRUE(!o.cls.empty() && o.cls != "unknown");
        ASSERT_TRUE(o.has_cls_id);
        ASSERT_TRUE(o.cls_id >= 0 && o.cls_id < (int) g_classes.size());
        ASSERT_EQ(o.cls, g_classes[o.cls_id]);
        ASSERT_TRUE(o.conf >= 0.0 && o.conf <= 1.0);
        ASSERT_TRUE(o.x >= 0.0 && o.y >= 0.0 && o.w > 0.0 && o.h > 0.0);
        ASSERT_TRUE(o.x + o.w <= 1.0 + 1e-6 && o.y + o.h <= 1.0 + 1e-6);
        ASSERT_TRUE(!o.has_trk);   // track ids belong to the track layer
        if (o.cls == "person") has_person = true;
    }
    // a COCO list detects a person on this image; a custom class list may not have one
    if (std::find(g_classes.begin(), g_classes.end(), "person") != g_classes.end())
    {
        ASSERT_TRUE(has_person);
    }

    std::cout << "passed (" << f.obs.size() << " observations)" << std::endl;
    return true;
}

bool test_one_frame_per_image_and_empty_frames()
{
    std::cout << "Testing: one frame per processed image, empty frames published..." << std::endl;

    CollectingSink sink;
    BackendGuard guard;
    auto& backend = de::yolo_generic::CYOLOGenericDetector::getInstance();
    ASSERT_TRUE(backend.initModel(makeConfig(), &sink));
    backend.loadAllowedClassIndices(Json_de::array());

    ASSERT_TRUE(backend.processImage(g_image));
    ASSERT_TRUE(backend.processImage(g_image));
    ASSERT_EQ(sink.frames.size(), (size_t) 2);
    ASSERT_EQ(sink.frames[0].obs.size(), sink.frames[1].obs.size());
    ASSERT_TRUE(sink.frames[1].tm_capture >= sink.frames[0].tm_capture);

    cv::Mat black = cv::Mat::zeros(480, 640, CV_8UC3);
    ASSERT_TRUE(backend.processImage(black));
    ASSERT_EQ(sink.frames.size(), (size_t) 3);
    ASSERT_EQ(sink.frames[2].obs.size(), (size_t) 0);
    ASSERT_TRUE(wireValid(sink.frames[2]));

    // status only changes on transitions: DETECTED once, then LOST once
    ASSERT_EQ(sink.statuses.size(), (size_t) 2);
    ASSERT_EQ(sink.statuses[0], (int) TrackingTarget_STATUS_AI_Recognition_DETECTED);
    ASSERT_EQ(sink.statuses[1], (int) TrackingTarget_STATUS_AI_Recognition_LOST);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_class_selection()
{
    std::cout << "Testing: class selection (1076 SEARCH) filters observations..." << std::endl;

    CollectingSink sink;
    BackendGuard guard;
    auto& backend = de::yolo_generic::CYOLOGenericDetector::getInstance();
    ASSERT_TRUE(backend.initModel(makeConfig(), &sink));

    // find a class present in the image first
    backend.loadAllowedClassIndices(Json_de::array());
    ASSERT_TRUE(backend.processImage(g_image));
    ASSERT_EQ(sink.frames.size(), (size_t) 1);
    ASSERT_TRUE(!sink.frames[0].obs.empty());
    const int present_cls = sink.frames[0].obs[0].cls_id;
    std::set<int> present_classes;
    for (const auto& o : sink.frames[0].obs) present_classes.insert(o.cls_id);

    backend.loadAllowedClassIndices(Json_de::parse("[" + std::to_string(present_cls) + "]"));
    ASSERT_TRUE(backend.processImage(g_image));
    ASSERT_EQ(sink.frames.size(), (size_t) 2);
    ASSERT_TRUE(!sink.frames[1].obs.empty());
    for (const auto& o : sink.frames[1].obs)
    {
        ASSERT_EQ(o.cls_id, present_cls);
    }

    // a class the image does not contain: a frame is still published, empty
    int absent_cls = -1;
    for (size_t i = 0; i < g_classes.size(); ++i)
    {
        if (present_classes.find((int) i) == present_classes.end()) { absent_cls = (int) i; break; }
    }
    if (absent_cls >= 0)
    {
        backend.loadAllowedClassIndices(Json_de::parse("[" + std::to_string(absent_cls) + "]"));
        ASSERT_TRUE(backend.processImage(g_image));
        ASSERT_EQ(sink.frames.size(), (size_t) 3);
        for (const auto& o : sink.frames[2].obs)
        {
            ASSERT_EQ(o.cls_id, absent_cls);
        }
    }

    backend.loadAllowedClassIndices(Json_de::array());

    std::cout << "passed" << std::endl;
    return true;
}

bool test_tracked_observations()
{
    std::cout << "Testing: through the track stage every published entry carries a stable trk..." << std::endl;

    CollectingSink downstream;
    de::perceive::CTrackingSink tracking(&downstream);
    de::ai::TrackManagerConfig tc;
    tc.confirm_hits = 3;
    tracking.configure(tc);

    BackendGuard guard;
    auto& backend = de::yolo_generic::CYOLOGenericDetector::getInstance();
    ASSERT_TRUE(backend.initModel(makeConfig(), &tracking));
    backend.loadAllowedClassIndices(Json_de::array());

    // a short synthetic clip: the test image sliding right by 3 px per frame
    const int FRAMES = 8;
    for (int i = 0; i < FRAMES; ++i)
    {
        cv::Mat m = (cv::Mat_<double>(2, 3) << 1, 0, 3.0 * i, 0, 1, 0);
        cv::Mat shifted;
        cv::warpAffine(g_image, shifted, m, g_image.size());
        ASSERT_TRUE(backend.processImage(shifted));
    }

    ASSERT_EQ(downstream.frames.size(), (size_t) FRAMES);   // still one frame per processed image

    // nothing is confirmed before confirm_hits matched frames
    ASSERT_EQ(downstream.frames[0].obs.size(), (size_t) 0);
    ASSERT_EQ(downstream.frames[1].obs.size(), (size_t) 0);

    // from the third frame on: every entry has a trk, ids stay the same frame to frame
    ASSERT_TRUE(!downstream.frames[2].obs.empty());
    for (int i = 2; i < FRAMES; ++i)
    {
        const de::ai::ObservationFrame& f = downstream.frames[i];
        ASSERT_TRUE(wireValid(f));
        for (const auto& o : f.obs) ASSERT_TRUE(o.has_trk && o.trk > 0);
    }

    // the people confirmed in frame 3 keep their ids in the last frame
    int still_tracked = 0;
    for (const auto& a : downstream.frames[2].obs)
    {
        for (const auto& b : downstream.frames[FRAMES - 1].obs)
        {
            if (a.trk == b.trk) { ASSERT_EQ(a.cls, b.cls); ++still_tracked; }
        }
    }
    ASSERT_TRUE(still_tracked >= 1);

    // an empty frame passes through the stage without inventing detections
    cv::Mat black = cv::Mat::zeros(480, 640, CV_8UC3);
    ASSERT_TRUE(backend.processImage(black));
    ASSERT_EQ(downstream.frames.back().obs.size(), (size_t) 0);

    std::cout << "passed (" << downstream.frames[2].obs.size() << " confirmed, " << still_tracked << " kept id)" << std::endl;
    return true;
}

bool test_factory_and_interface()
{
    std::cout << "Testing: factory returns the onnx backend behind the interface..." << std::endl;

    de::perceive::IPerceiveBackend* b = de::perceive::onnx::createOnnxBackend("yolo11n.onnx");
    ASSERT_TRUE(b != nullptr);
    ASSERT_EQ(b->name(), std::string("onnx"));

    ASSERT_TRUE(de::perceive::onnx::createOnnxBackend("yolo26n.onnx") != b);
    ASSERT_TRUE(de::perceive::onnx::detectModelType("x/yolo26n.onnx") == de::perceive::onnx::YOLOModelType::YOLO26);

    std::cout << "passed" << std::endl;
    return true;
}

// AN-0199: the shipped models/yolo11n package loads, verifies and carries
// the same class list the module config feeds the backend
bool test_shipped_model_package()
{
    std::cout << "Testing: the shipped models/yolo11n package loads..." << std::endl;

    const std::string dir = std::string(PERCEIVE_SOURCE_DIR) + "/models/yolo11n";
    ASSERT_TRUE(de::perceive::isModelPackageDir(dir));

    de::perceive::ModelPackage pkg;
    std::string err;
    ASSERT_TRUE(de::perceive::loadModelPackage(dir, pkg, err));
    if (!err.empty()) std::cerr << err << std::endl;

    ASSERT_TRUE(pkg.format == "onnx");
    ASSERT_TRUE(de::perceive::modelFormatMatchesBackend(pkg.format, "onnx"));
    ASSERT_TRUE(pkg.model_file == dir + "/yolo11n.onnx");
    ASSERT_EQ(pkg.classes, g_classes);

    std::cout << "passed (" << pkg.name << " v" << pkg.version << ", "
              << pkg.classes.size() << " classes)" << std::endl;
    return true;
}

int main(int argc, char** argv)
{
    g_model = (argc > 1) ? argv[1] : std::string(PERCEIVE_SOURCE_DIR) + "/models/yolo11n/yolo11n.onnx";
    const std::string image_path = (argc > 2) ? argv[2] : std::string(PERCEIVE_SOURCE_DIR) + "/test/data/test-image-640x640.jpg";
    const std::string config_path = (argc > 3) ? argv[3] : std::string(PERCEIVE_SOURCE_DIR) + "/de_perceive.config.module.json";

    if (loadClassNamesFromConfig(config_path))
    {
        std::cout << "class_names: loaded " << g_classes.size() << " classes from " << config_path << std::endl;
    }
    else
    {
        std::cout << "class_names: using COCO-80 default (no usable list in " << config_path << ")" << std::endl;
    }

    g_image = cv::imread(image_path);
    if (g_image.empty())
    {
        std::cerr << "cannot read test image " << image_path << std::endl;
        return 2;
    }

    bool ok = true;

    ok &= test_shipped_model_package();
    ok &= test_factory_and_interface();
    ok &= test_all_detections_published();
    ok &= test_one_frame_per_image_and_empty_frames();
    ok &= test_class_selection();
    ok &= test_tracked_observations();

    if (ok)
    {
        std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
        return 0;
    }

    std::cout << std::endl << "TESTS FAILED" << std::endl;
    return 1;
}
