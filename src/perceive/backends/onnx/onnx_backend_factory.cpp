#include "onnx_backend_factory.hpp"
#include <algorithm>
#include <iostream>
#include "../../../helpers/colors.hpp"
#include "yolo_generic_detector_11.hpp"
#include "yolo_generic_detector_26.hpp"

namespace de
{
namespace perceive
{
namespace onnx
{

YOLOModelType detectModelType(const std::string& model_path)
{
    std::string lower = model_path;
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);

    if (lower.find("yolo26") != std::string::npos ||
        lower.find("yolo_26") != std::string::npos ||
        lower.find("yolo-26") != std::string::npos) {
        return YOLOModelType::YOLO26;
    }

    if (lower.find("yolo11") != std::string::npos ||
        lower.find("yolo_11") != std::string::npos ||
        lower.find("yolo-11") != std::string::npos) {
        return YOLOModelType::YOLO11;
    }

    return YOLOModelType::UNKNOWN;
}

IPerceiveBackend* createOnnxBackend(const std::string& model_path)
{
    YOLOModelType type = detectModelType(model_path);

    std::cout << _INFO_CONSOLE_TEXT << "Detected model type: ";
    switch (type) {
        case YOLOModelType::YOLO11:
            std::cout << "YOLO11";
            break;
        case YOLOModelType::YOLO26:
            std::cout << "YOLO26";
            break;
        default:
            std::cout << "Unknown (defaulting to YOLO11)";
            type = YOLOModelType::YOLO11;
            break;
    }
    std::cout << _NORMAL_CONSOLE_TEXT_ << std::endl;

    if (type == YOLOModelType::YOLO26) {
        return &de::yolo_generic::CYOLOGenericDetector26::getInstance();
    }

    return &de::yolo_generic::CYOLOGenericDetector::getInstance();
}

}
}
}
