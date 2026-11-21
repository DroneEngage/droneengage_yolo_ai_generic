#ifndef DE_PERCEIVE_MODEL_PACKAGE_HPP_
#define DE_PERCEIVE_MODEL_PACKAGE_HPP_

/**
 * @file model_package.hpp
 * @brief The de_perceive model package: one folder per model, shared by
 *        Linux and Android (AN-0194 D4, AN-0199).
 *
 * A package is a directory with:
 *   manifest.json  {name, version, format, model, input_w, input_h,
 *                   classes[], sha256}
 *   the model file (onnx | tflite | hef | rknn)
 *   labels.txt     optional, one class name per line, for humans/tools
 *
 * de_perceive loads a package when model_path names a directory that
 * holds manifest.json; a file model_path keeps the legacy behaviour
 * (model_path + class_names in config).
 *
 * Header-only like de_common/helpers/sha256.hpp - modules and test
 * binaries pick it up with no CMake/build changes, which matters for
 * the later Android NDK build of the same sources.
 */

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/helpers/sha256.hpp"

namespace de
{
namespace perceive
{

struct ModelPackage
{
    std::string name;
    std::string version;
    std::string format;                 // "onnx" | "tflite" | "hef" | "rknn"
    std::string model_file;             // full path of the model inside the dir
    int input_w = 0;
    int input_h = 0;
    std::vector<std::string> classes;   // index -> label, same role as class_names
    std::string sha256;                 // expected sha256 of model_file, lowercase hex
};

namespace model_package_detail
{

inline bool readFileBytes(const std::string& path, std::string& out)
{
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    std::ostringstream ss;
    ss << in.rdbuf();
    out = ss.str();
    return in.good() || in.eof();
}

inline bool readManifestField(const nlohmann::json& manifest, const char* key,
                              nlohmann::json::value_t type, std::string& err)
{
    if (!manifest.contains(key) || manifest[key].type() != type)
    {
        err = std::string("manifest.json: missing field or bad type [") + key + "]";
        return false;
    }
    return true;
}

} // namespace model_package_detail

/**
 * @return true when path is a directory that contains manifest.json.
 */
inline bool isModelPackageDir(const std::string& path)
{
    std::error_code ec;
    const std::filesystem::path dir(path);
    if (!std::filesystem::is_directory(dir, ec) || ec) return false;
    return std::filesystem::is_regular_file(dir / "manifest.json", ec) && !ec;
}

/**
 * @brief Loads <dir>/manifest.json, resolves the model file and verifies
 *        its sha256. The model file is read fully into memory for the
 *        hash (same order of size the backend reads anyway).
 * @return false + err on any refusal: bad/missing manifest, missing
 *         model file, sha256 mismatch, bad field types.
 */
inline bool loadModelPackage(const std::string& package_dir, ModelPackage& out, std::string& err)
{
    const std::filesystem::path dir(package_dir);
    const std::string manifest_path = (dir / "manifest.json").string();

    std::string manifest_text;
    if (!model_package_detail::readFileBytes(manifest_path, manifest_text))
    {
        err = "model package: cannot read " + manifest_path;
        return false;
    }

    const nlohmann::json manifest = nlohmann::json::parse(manifest_text, nullptr, false);
    if (manifest.is_discarded() || !manifest.is_object())
    {
        err = "model package: " + manifest_path + " is not valid JSON";
        return false;
    }

    if (!model_package_detail::readManifestField(manifest, "name",    nlohmann::json::value_t::string, err) ||
        !model_package_detail::readManifestField(manifest, "version", nlohmann::json::value_t::string, err) ||
        !model_package_detail::readManifestField(manifest, "format",  nlohmann::json::value_t::string, err) ||
        !model_package_detail::readManifestField(manifest, "model",   nlohmann::json::value_t::string, err) ||
        !model_package_detail::readManifestField(manifest, "classes", nlohmann::json::value_t::array,  err) ||
        !model_package_detail::readManifestField(manifest, "sha256",  nlohmann::json::value_t::string, err))
    {
        return false;
    }

    out.name    = manifest["name"].get<std::string>();
    out.version = manifest["version"].get<std::string>();
    out.format  = manifest["format"].get<std::string>();
    out.sha256  = manifest["sha256"].get<std::string>();

    std::transform(out.format.begin(), out.format.end(), out.format.begin(), ::tolower);
    std::transform(out.sha256.begin(), out.sha256.end(), out.sha256.begin(), ::tolower);

    out.input_w = manifest.value("input_w", 0);
    out.input_h = manifest.value("input_h", 0);

    out.classes.clear();
    for (const auto& element : manifest["classes"])
    {
        if (element.is_string())
            out.classes.push_back(element.get<std::string>());
    }
    if (out.classes.empty())
    {
        err = "model package: manifest.json classes list is empty";
        return false;
    }

    // the model file name must stay inside the package dir
    const std::string model_name = manifest["model"].get<std::string>();
    const std::filesystem::path model_rel(model_name);
    if (model_name.empty() || model_rel.is_absolute() || model_rel.filename() != model_rel)
    {
        err = "model package: bad model file name in manifest.json: " + model_name;
        return false;
    }

    const std::filesystem::path model_file = dir / model_rel;
    std::error_code ec;
    if (!std::filesystem::is_regular_file(model_file, ec) || ec)
    {
        err = "model package: model file not found: " + model_file.string();
        return false;
    }
    out.model_file = model_file.string();

    std::string model_bytes;
    if (!model_package_detail::readFileBytes(out.model_file, model_bytes))
    {
        err = "model package: cannot read model file: " + out.model_file;
        return false;
    }

    const std::string actual = de::helpers::sha256_hex(model_bytes);
    if (actual != out.sha256)
    {
        err = "model package: sha256 mismatch for " + model_name +
              " (manifest " + out.sha256.substr(0, 16) + "..., file " +
              actual.substr(0, 16) + "...)";
        return false;
    }

    return true;
}

/**
 * @brief The manifest "format" a backend can load: onnx->"onnx",
 *        hailo->"hef", rknn->"rknn", litert->"tflite".
 * @return "" for backends with no model file (imx500_udp) or unknown
 *         names - the caller skips the format check then.
 */
inline std::string modelFormatForBackend(const std::string& backend_name)
{
    if (backend_name == "onnx")   return "onnx";
    if (backend_name == "hailo")  return "hef";
    if (backend_name == "rknn")   return "rknn";
    if (backend_name == "litert") return "tflite";
    return "";
}

/**
 * @brief True when package.format can be loaded by backend_name.
 *        Empty expected format (no-model backend) accepts anything.
 */
inline bool modelFormatMatchesBackend(const std::string& package_format, const std::string& backend_name)
{
    const std::string expected = modelFormatForBackend(backend_name);
    if (expected.empty()) return true;
    return package_format == expected;
}

} // namespace perceive
} // namespace de

#endif // DE_PERCEIVE_MODEL_PACKAGE_HPP_
