/**
 * @file test_model_package.cpp
 * @brief unit test for the model package loader (model_package.hpp):
 *        manifest parsing, sha256 verification, backend format check and
 *        the package classes reaching the perceive advert.
 *
 * Pure test - no ONNX, no camera. Temp packages are written under the
 * system temp dir; the real models/yolo11n package is verified too.
 *
 * Build: g++ -std=c++17 -DPERCEIVE_SOURCE_DIR=\"<repo-root>\" \
 *        -o test_model_package test_model_package.cpp \
 *        ../src/de_common/de_databus/cap_schema.cpp
 * (also a target in test/Makefile when that local file is present).
 * Run from test/: ./test_model_package
 */

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "../src/perceive/model_package.hpp"
#include "../src/perceive/perceive_capabilities.hpp"
#include "../src/de_common/helpers/sha256.hpp"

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

namespace
{

const std::filesystem::path TMP_ROOT =
    std::filesystem::temp_directory_path() / "de_perceive_model_package_test";

const char* MODEL_BYTES = "fake model weights for the unit test";

std::string manifestText(const std::string& sha256,
                         const std::string& format = "onnx",
                         const std::string& model = "model.onnx")
{
    return std::string("{") +
        "\"name\":\"test-model\"," +
        "\"version\":\"1.2.3\"," +
        "\"format\":\"" + format + "\"," +
        "\"model\":\"" + model + "\"," +
        "\"input_w\":640," +
        "\"input_h\":480," +
        "\"classes\":[\"person\",\"car\",\"dog\"]," +
        "\"sha256\":\"" + sha256 + "\"}";
}

void writeFile(const std::filesystem::path& path, const std::string& text)
{
    std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path, std::ios::binary);
    out << text;
}

void resetTmp()
{
    std::error_code ec;
    std::filesystem::remove_all(TMP_ROOT, ec);
    std::filesystem::create_directories(TMP_ROOT);
}

std::string sha256Of(const std::string& text)
{
    return de::helpers::sha256_hex(text);
}

} // namespace

bool test_is_model_package_dir()
{
    std::cout << "Testing: isModelPackageDir..." << std::endl;
    resetTmp();

    const auto dir_with_manifest = TMP_ROOT / "pkg_a";
    writeFile(dir_with_manifest / "manifest.json", "{}");
    writeFile(dir_with_manifest / "model.onnx", MODEL_BYTES);
    ASSERT_TRUE(de::perceive::isModelPackageDir(dir_with_manifest.string()));

    const auto dir_without = TMP_ROOT / "pkg_b";
    writeFile(dir_without / "model.onnx", MODEL_BYTES);
    ASSERT_TRUE(!de::perceive::isModelPackageDir(dir_without.string()));

    // a file path is never a package
    writeFile(TMP_ROOT / "bare.onnx", MODEL_BYTES);
    ASSERT_TRUE(!de::perceive::isModelPackageDir((TMP_ROOT / "bare.onnx").string()));

    ASSERT_TRUE(!de::perceive::isModelPackageDir((TMP_ROOT / "does_not_exist").string()));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_load_valid_package()
{
    std::cout << "Testing: a valid package loads..." << std::endl;
    resetTmp();

    const auto dir = TMP_ROOT / "good";
    writeFile(dir / "manifest.json", manifestText(sha256Of(MODEL_BYTES)));
    writeFile(dir / "model.onnx", MODEL_BYTES);

    de::perceive::ModelPackage pkg;
    std::string err;
    ASSERT_TRUE(de::perceive::loadModelPackage(dir.string(), pkg, err));
    if (!err.empty()) std::cerr << err << std::endl;

    ASSERT_TRUE(pkg.name == "test-model");
    ASSERT_TRUE(pkg.version == "1.2.3");
    ASSERT_TRUE(pkg.format == "onnx");
    ASSERT_TRUE(pkg.input_w == 640 && pkg.input_h == 480);
    ASSERT_TRUE(pkg.classes.size() == 3 && pkg.classes[0] == "person" && pkg.classes[2] == "dog");
    ASSERT_TRUE(pkg.model_file == (dir / "model.onnx").string());
    ASSERT_TRUE(pkg.sha256 == sha256Of(MODEL_BYTES));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_bad_sha256_refused()
{
    std::cout << "Testing: a wrong sha256 is refused..." << std::endl;
    resetTmp();

    const auto dir = TMP_ROOT / "bad_sha";
    writeFile(dir / "manifest.json", manifestText(sha256Of("other bytes")));
    writeFile(dir / "model.onnx", MODEL_BYTES);

    de::perceive::ModelPackage pkg;
    std::string err;
    ASSERT_TRUE(!de::perceive::loadModelPackage(dir.string(), pkg, err));
    ASSERT_TRUE(err.find("sha256") != std::string::npos);
    std::cout << "  refused with: " << err << std::endl;

    std::cout << "passed" << std::endl;
    return true;
}

bool test_missing_pieces_refused()
{
    std::cout << "Testing: missing model file, bad name, missing fields are refused..." << std::endl;
    resetTmp();

    de::perceive::ModelPackage pkg;
    std::string err;

    // model file missing
    const auto dir = TMP_ROOT / "no_model";
    writeFile(dir / "manifest.json", manifestText(sha256Of(MODEL_BYTES)));
    ASSERT_TRUE(!de::perceive::loadModelPackage(dir.string(), pkg, err));
    ASSERT_TRUE(err.find("not found") != std::string::npos);

    // model name escapes the package dir
    const auto dir2 = TMP_ROOT / "escape";
    writeFile(dir2 / "manifest.json", manifestText(sha256Of(MODEL_BYTES), "onnx", "../evil.onnx"));
    writeFile(dir2 / "model.onnx", MODEL_BYTES);
    writeFile(TMP_ROOT / "evil.onnx", MODEL_BYTES);
    ASSERT_TRUE(!de::perceive::loadModelPackage(dir2.string(), pkg, err));

    // missing required field
    const auto dir3 = TMP_ROOT / "no_field";
    writeFile(dir3 / "manifest.json", "{\"name\":\"x\",\"version\":\"1\",\"format\":\"onnx\"}");
    ASSERT_TRUE(!de::perceive::loadModelPackage(dir3.string(), pkg, err));
    ASSERT_TRUE(err.find("classes") != std::string::npos ||
                err.find("model") != std::string::npos);

    // not JSON at all
    const auto dir4 = TMP_ROOT / "not_json";
    writeFile(dir4 / "manifest.json", "this is not json");
    writeFile(dir4 / "model.onnx", MODEL_BYTES);
    ASSERT_TRUE(!de::perceive::loadModelPackage(dir4.string(), pkg, err));

    // empty classes
    const auto dir5 = TMP_ROOT / "empty_classes";
    writeFile(dir5 / "manifest.json",
              std::string("{\"name\":\"x\",\"version\":\"1\",\"format\":\"onnx\",") +
              "\"model\":\"model.onnx\",\"classes\":[],\"sha256\":\"" +
              sha256Of(MODEL_BYTES) + "\"}");
    writeFile(dir5 / "model.onnx", MODEL_BYTES);
    ASSERT_TRUE(!de::perceive::loadModelPackage(dir5.string(), pkg, err));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_format_backend_match()
{
    std::cout << "Testing: manifest format vs backend..." << std::endl;

    ASSERT_TRUE(de::perceive::modelFormatForBackend("onnx") == "onnx");
    ASSERT_TRUE(de::perceive::modelFormatForBackend("hailo") == "hef");
    ASSERT_TRUE(de::perceive::modelFormatForBackend("rknn") == "rknn");
    ASSERT_TRUE(de::perceive::modelFormatForBackend("litert") == "tflite");
    ASSERT_TRUE(de::perceive::modelFormatForBackend("imx500_udp").empty());

    ASSERT_TRUE(de::perceive::modelFormatMatchesBackend("onnx", "onnx"));
    ASSERT_TRUE(!de::perceive::modelFormatMatchesBackend("hef", "onnx"));
    ASSERT_TRUE(!de::perceive::modelFormatMatchesBackend("onnx", "hailo"));
    ASSERT_TRUE(de::perceive::modelFormatMatchesBackend("tflite", "litert"));
    // a no-model backend takes any format (the field is never consulted)
    ASSERT_TRUE(de::perceive::modelFormatMatchesBackend("onnx", "imx500_udp"));

    // format is compared lowercase
    resetTmp();
    const auto dir = TMP_ROOT / "upper";
    writeFile(dir / "manifest.json", manifestText(sha256Of(MODEL_BYTES), "ONNX"));
    writeFile(dir / "model.onnx", MODEL_BYTES);
    de::perceive::ModelPackage pkg;
    std::string err;
    ASSERT_TRUE(de::perceive::loadModelPackage(dir.string(), pkg, err));
    ASSERT_TRUE(pkg.format == "onnx");
    ASSERT_TRUE(de::perceive::modelFormatMatchesBackend(pkg.format, "onnx"));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_real_yolo11n_package()
{
    std::cout << "Testing: the shipped models/yolo11n package loads and verifies..." << std::endl;

    const std::string dir = std::string(PERCEIVE_SOURCE_DIR) + "/models/yolo11n";
    ASSERT_TRUE(de::perceive::isModelPackageDir(dir));

    de::perceive::ModelPackage pkg;
    std::string err;
    ASSERT_TRUE(de::perceive::loadModelPackage(dir, pkg, err));
    if (!err.empty()) std::cerr << err << std::endl;

    ASSERT_TRUE(pkg.name == "yolo11n");
    ASSERT_TRUE(pkg.format == "onnx");
    ASSERT_TRUE(pkg.classes.size() == 80);
    ASSERT_TRUE(pkg.classes[0] == "person");
    ASSERT_TRUE(de::perceive::modelFormatMatchesBackend(pkg.format, "onnx"));

    // the package classes reach the perceive advert unchanged
    const Json_de advert = de::perceive::buildPerceiveAdvert(
        "de_perceive", "1.0.0", "onnx", "rgb", pkg.classes, 5.0, 62.0, false, 0.25);
    std::string advert_err;
    ASSERT_TRUE(de::comm::capValidateAdvert(advert, advert_err));
    if (!advert_err.empty()) std::cerr << advert_err << std::endl;
    ASSERT_TRUE(advert["state"]["classes"]["default"].size() == 80);
    ASSERT_TRUE(advert["state"]["classes"]["default"][0].get<std::string>() == "person");

    std::cout << "passed" << std::endl;
    return true;
}

int main()
{
    std::cout << "=== test_model_package ===" << std::endl;

    int failures = 0;
    if (!test_is_model_package_dir())      ++failures;
    if (!test_load_valid_package())        ++failures;
    if (!test_bad_sha256_refused())        ++failures;
    if (!test_missing_pieces_refused())    ++failures;
    if (!test_format_backend_match())      ++failures;
    if (!test_real_yolo11n_package())      ++failures;

    std::error_code ec;
    std::filesystem::remove_all(TMP_ROOT, ec);

    if (failures == 0)
    {
        std::cout << "=== ALL TESTS PASSED ===" << std::endl;
        return 0;
    }
    std::cout << "=== " << failures << " TEST(S) FAILED ===" << std::endl;
    return 1;
}
