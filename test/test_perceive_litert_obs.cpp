/**
 * @file test_perceive_litert_obs.cpp
 * @brief AN-0203 parity test: the litert backend produces the same
 *        classes and boxes as the onnx backend on test-image-640x640.
 *
 * Uses models/yolo11n/yolo11n.onnx and models/yolo11n_tflite/yolo11n.tflite
 * (the same weights exported to tflite - see wiki/litert-backend.md for
 * the conversion) and test/data/test-image-640x640.jpg.
 *
 * libLiteRt.so is dlopen'd like libonnxruntime: point DE_LITERT_LIB at
 * the library inside the ai-edge-litert pip wheel (Linux x86_64), e.g.
 *   pip download ai-edge-litert==2.3.0 --no-deps -d /tmp/litert
 *   unzip -o /tmp/litert/ai_edge_litert-2.3.0-*.whl -d /tmp/litert/pkg
 *   DE_LITERT_LIB=/tmp/litert/pkg/ai_edge_litert/libLiteRt.so ./test/test_perceive_litert_obs
 * With no runtime the parity checks print SKIP and pass - the package
 * and wiring checks still run. On x86 Linux the ClGl accelerator .so is
 * absent, so the run also exercises the logged GPU -> CPU fallback.
 *
 * Built with BUILD_TESTS=ON (needs PERCEIVE_BACKEND_ONNX +
 * PERCEIVE_BACKEND_LITERT). Run ./test/test_perceive_litert_obs.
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
#include "../src/perceive/model_package.hpp"
#include "../src/perceive/backends/onnx/yolo_generic_detector_11.hpp"
#include "../src/perceive/backends/onnx/onnx_backend_factory.hpp"
#include "../src/perceive/backends/litert/litert_backend.hpp"
#include "../src/perceive/backends/litert/litert_runtime_loader.hpp"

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
    ~BackendGuard()
    {
        de::yolo_generic::CYOLOGenericDetector::getInstance().uninit();
        de::perceive::litert::CLitertBackend::getInstance().uninit();
    }
};

static cv::Mat g_image;

static de::perceive::BackendConfig makeConfig(const std::string& model_path)
{
    de::perceive::BackendConfig c;
    c.cam_id = "DE-TEST-CAM";
    c.model_path = model_path;
    c.class_names = g_classes;
    return c;
}

static double iou(const de::ai::Observation& a, const de::ai::Observation& b)
{
    const double x1 = std::max(a.x, b.x);
    const double y1 = std::max(a.y, b.y);
    const double x2 = std::min(a.x + a.w, b.x + b.w);
    const double y2 = std::min(a.y + a.h, b.y + b.h);
    const double inter = std::max(0.0, x2 - x1) * std::max(0.0, y2 - y1);
    const double uni = a.w * a.h + b.w * b.h - inter;
    return uni > 0.0 ? inter / uni : 0.0;
}

// the shipped tflite package loads and matches the litert backend
bool test_tflite_model_package()
{
    std::cout << "Testing: the shipped models/yolo11n_tflite package loads..." << std::endl;

    const std::string dir = std::string(PERCEIVE_SOURCE_DIR) + "/models/yolo11n_tflite";
    ASSERT_TRUE(de::perceive::isModelPackageDir(dir));

    de::perceive::ModelPackage pkg;
    std::string err;
    ASSERT_TRUE(de::perceive::loadModelPackage(dir, pkg, err));
    if (!err.empty()) std::cerr << err << std::endl;

    ASSERT_TRUE(pkg.format == "tflite");
    ASSERT_TRUE(de::perceive::modelFormatMatchesBackend(pkg.format, "litert"));
    ASSERT_TRUE(!de::perceive::modelFormatMatchesBackend(pkg.format, "onnx"));
    ASSERT_TRUE(pkg.model_file == dir + "/yolo11n.tflite");
    ASSERT_EQ(pkg.classes, g_classes);

    std::cout << "passed (" << pkg.name << " v" << pkg.version << ", "
              << pkg.classes.size() << " classes)" << std::endl;
    return true;
}

// the litert backend answers the interface: one obs frame per image,
// detections on the test image, empty frame on black
bool test_litert_backend_contract()
{
    std::cout << "Testing: litert backend publishes one observation frame per image..." << std::endl;

    if (!de::perceive::litert::runtimeAvailable())
    {
        std::cout << "SKIP: libLiteRt.so not on the loader path (DE_LITERT_LIB unset)" << std::endl;
        return true;
    }

    CollectingSink sink;
    BackendGuard guard;
    auto& backend = de::perceive::litert::CLitertBackend::getInstance();
    ASSERT_TRUE(backend.initModel(makeConfig(std::string(PERCEIVE_SOURCE_DIR) + "/models/yolo11n_tflite/yolo11n.tflite"), &sink));

    ASSERT_TRUE(backend.processImage(g_image));
    ASSERT_EQ(sink.frames.size(), (size_t) 1);
    ASSERT_TRUE(!sink.frames[0].obs.empty());
    ASSERT_EQ(sink.frames[0].cam_id, std::string("DE-TEST-CAM"));

    for (const auto& o : sink.frames[0].obs)
    {
        ASSERT_TRUE(o.has_cls_id);
        ASSERT_TRUE(o.cls_id >= 0 && o.cls_id < (int) g_classes.size());
        ASSERT_TRUE(o.conf >= 0.0 && o.conf <= 1.0);
        ASSERT_TRUE(o.x >= 0.0 && o.y >= 0.0 && o.w > 0.0 && o.h > 0.0);
        ASSERT_TRUE(!o.has_trk);
    }

    cv::Mat black = cv::Mat::zeros(480, 640, CV_8UC3);
    ASSERT_TRUE(backend.processImage(black));
    ASSERT_EQ(sink.frames.size(), (size_t) 2);
    ASSERT_EQ(sink.frames[1].obs.size(), (size_t) 0);

    // x86 has no ClGl accelerator .so, so on this host the model must have
    // landed on the logged CPU fallback; on the phone 'gpu' is the claim.
    ASSERT_TRUE(backend.activeAccelerator() == "cpu" || backend.activeAccelerator() == "gpu");
    std::cout << "passed (" << sink.frames[0].obs.size() << " observations, accelerator "
              << backend.activeAccelerator() << ")" << std::endl;
    return true;
}

// the acceptance check: onnx and litert agree on class and box (IoU >= 0.9)
bool test_onnx_litert_parity()
{
    std::cout << "Testing: onnx vs litert parity (IoU >= 0.9) on test-image-640x640..." << std::endl;

    if (!de::perceive::litert::runtimeAvailable())
    {
        std::cout << "SKIP: libLiteRt.so not on the loader path (DE_LITERT_LIB unset)" << std::endl;
        return true;
    }

    CollectingSink onnx_sink;
    CollectingSink litert_sink;
    BackendGuard guard;

    auto& onnx_backend = de::yolo_generic::CYOLOGenericDetector::getInstance();
    ASSERT_TRUE(onnx_backend.initModel(makeConfig(std::string(PERCEIVE_SOURCE_DIR) + "/models/yolo11n/yolo11n.onnx"), &onnx_sink));
    ASSERT_TRUE(onnx_backend.processImage(g_image));
    ASSERT_EQ(onnx_sink.frames.size(), (size_t) 1);

    auto& litert_backend = de::perceive::litert::CLitertBackend::getInstance();
    ASSERT_TRUE(litert_backend.initModel(makeConfig(std::string(PERCEIVE_SOURCE_DIR) + "/models/yolo11n_tflite/yolo11n.tflite"), &litert_sink));
    ASSERT_TRUE(litert_backend.processImage(g_image));
    ASSERT_EQ(litert_sink.frames.size(), (size_t) 1);

    const auto& onnx_obs = onnx_sink.frames[0].obs;
    const auto& litert_obs = litert_sink.frames[0].obs;

    ASSERT_TRUE(!onnx_obs.empty());
    ASSERT_TRUE(!litert_obs.empty());

    // every onnx detection must have a same-class litert partner with
    // IoU >= 0.9, and the two counts must match
    ASSERT_EQ(onnx_obs.size(), litert_obs.size());

    std::set<int> onnx_classes;
    for (const auto& o : onnx_obs) onnx_classes.insert(o.cls_id);
    std::set<int> litert_classes;
    for (const auto& o : litert_obs) litert_classes.insert(o.cls_id);
    ASSERT_TRUE(onnx_classes == litert_classes);

    for (const auto& o : onnx_obs)
    {
        double best = 0.0;
        for (const auto& l : litert_obs)
        {
            if (l.cls_id != o.cls_id) continue;
            best = std::max(best, iou(o, l));
        }
        std::cout << "  " << o.cls << " conf " << o.conf << " best IoU " << best << std::endl;
        ASSERT_TRUE(best >= 0.9);
    }

    std::cout << "passed (" << onnx_obs.size() << " matched detections)" << std::endl;
    return true;
}

// DE-0257: three failed runs make the backend recompile for the CPU, then
// detections come back.
bool test_runtime_gpu_failure_falls_back_to_cpu()
{
    std::cout << "Testing: run-time GPU failure -> CPU fallback..." << std::endl;

    if (!de::perceive::litert::runtimeAvailable())
    {
        std::cout << "SKIP: libLiteRt.so not on the loader path (DE_LITERT_LIB unset)" << std::endl;
        return true;
    }

    CollectingSink sink;
    BackendGuard guard;
    auto& backend = de::perceive::litert::CLitertBackend::getInstance();
    ASSERT_TRUE(backend.initModel(makeConfig(std::string(PERCEIVE_SOURCE_DIR) + "/models/yolo11n_tflite/yolo11n.tflite"), &sink));

    de::perceive::litert::testForceRunFailures(3);
    for (int i = 0; i < 3; ++i)
    {
        ASSERT_TRUE(!backend.processImage(g_image));   // the run fails
    }
    ASSERT_EQ(sink.frames.size(), (size_t) 0);

    ASSERT_TRUE(backend.activeAccelerator() == "cpu");
    ASSERT_TRUE(backend.processImage(g_image));
    ASSERT_EQ(sink.frames.size(), (size_t) 1);
    ASSERT_TRUE(!sink.frames[0].obs.empty());

    std::cout << "passed" << std::endl;
    return true;
}

// DE-0260: when the CPU recompile inside switchToCpu fails the backend
// must keep a usable state - the old compiled model stays and the next
// successful run produces detections again. The old code destroyed the
// model first, so inference was dead until a restart.
bool test_runtime_cpu_recompile_failure_keeps_model()
{
    std::cout << "Testing: failed CPU recompile keeps the old model..." << std::endl;

    if (!de::perceive::litert::runtimeAvailable())
    {
        std::cout << "SKIP: libLiteRt.so not on the loader path (DE_LITERT_LIB unset)" << std::endl;
        return true;
    }

    CollectingSink sink;
    BackendGuard guard;
    auto& backend = de::perceive::litert::CLitertBackend::getInstance();
    ASSERT_TRUE(backend.initModel(makeConfig(std::string(PERCEIVE_SOURCE_DIR) + "/models/yolo11n_tflite/yolo11n.tflite"), &sink));

    // GPU-mode run failures push it into switchToCpu; the CPU recompile
    // is forced to fail.
    de::perceive::litert::testForceRunFailures(3);
    de::perceive::litert::testForceCompileFailures(1);
    for (int i = 0; i < 3; ++i)
    {
        ASSERT_TRUE(!backend.processImage(g_image));   // the run fails
    }
    ASSERT_EQ(sink.frames.size(), (size_t) 0);

    // Forced failures are exhausted - the kept model still runs.
    ASSERT_TRUE(backend.processImage(g_image));
    ASSERT_EQ(sink.frames.size(), (size_t) 1);
    ASSERT_TRUE(!sink.frames[0].obs.empty());

    std::cout << "passed" << std::endl;
    return true;
}

int main(int argc, char** argv)
{
    const std::string image_path = (argc > 1) ? argv[1] : std::string(PERCEIVE_SOURCE_DIR) + "/test/data/test-image-640x640.jpg";
    const std::string config_path = (argc > 2) ? argv[2] : std::string(PERCEIVE_SOURCE_DIR) + "/de_perceive.config.module.json";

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

    ok &= test_tflite_model_package();
    ok &= test_litert_backend_contract();
    ok &= test_onnx_litert_parity();
    ok &= test_runtime_gpu_failure_falls_back_to_cpu();
    ok &= test_runtime_cpu_recompile_failure_keeps_model();

    if (ok)
    {
        std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
        return 0;
    }

    std::cout << std::endl << "TESTS FAILED" << std::endl;
    return 1;
}
