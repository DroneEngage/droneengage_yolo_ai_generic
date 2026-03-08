#include "yolo_detector_factory.hpp"
#include <fstream>
#include <algorithm>
#include <iostream>
#include "../../helpers/colors.hpp"

using namespace de::yolo_generic;

namespace de
{
namespace yolo_generic
{

YOLOModelType CYOLODetectorFactory::detectModelType(const std::string& model_path)
{
    // First try to detect from filename
    YOLOModelType type_from_filename = getModelTypeFromFilename(model_path);
    if (type_from_filename != YOLOModelType::UNKNOWN) {
        return type_from_filename;
    }
    
    // If filename doesn't give us the answer, try to inspect the model file
    YOLOModelType type_from_inspection = YOLOModelType::UNKNOWN;
    if (inspectModelFile(model_path, type_from_inspection)) {
        return type_from_inspection;
    }
    
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Could not detect model type for: " << model_path 
              << ". Defaulting to YOLO11." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return YOLOModelType::YOLO11; // Default fallback
}

YOLOModelType CYOLODetectorFactory::getModelTypeFromFilename(const std::string& filename)
{
    // Convert to lowercase for case-insensitive comparison
    std::string lower_filename = filename;
    std::transform(lower_filename.begin(), lower_filename.end(), lower_filename.begin(), ::tolower);
    
    // Check for YOLO26 patterns
    if (lower_filename.find("yolo26") != std::string::npos ||
        lower_filename.find("yolo_26") != std::string::npos ||
        lower_filename.find("yolo-26") != std::string::npos) {
        return YOLOModelType::YOLO26;
    }
    
    // Check for YOLO11 patterns
    if (lower_filename.find("yolo11") != std::string::npos ||
        lower_filename.find("yolo_11") != std::string::npos ||
        lower_filename.find("yolo-11") != std::string::npos) {
        return YOLOModelType::YOLO11;
    }
    
    return YOLOModelType::UNKNOWN;
}

bool CYOLODetectorFactory::inspectModelFile(const std::string& model_path, YOLOModelType& type)
{
    // This is a simplified version - in a real implementation, you might want to
    // load the ONNX model and inspect its output shapes to determine the type
    
    std::ifstream file(model_path, std::ios::binary);
    if (!file.is_open()) {
        return false;
    }
    
    // Read first few bytes to check for ONNX magic
    char header[8];
    file.read(header, 8);
    file.close();
    
    // Check if it's an ONNX file (starts with "ONNX")
    if (strncmp(header, "ONNX", 4) != 0) {
        return false;
    }
    
    // For now, we'll use filename-based detection as fallback
    // In a more sophisticated implementation, you could:
    // 1. Load the ONNX model using ONNX Runtime
    // 2. Inspect output shapes:
    //    - YOLO11: [1, 84, 8400] or similar
    //    - YOLO26: [1, 300, 6] or similar
    
    return false; // Let filename detection handle it
}

std::unique_ptr<IYOLOGenericDetector> CYOLODetectorFactory::createDetector(YOLOModelType model_type)
{
    switch (model_type) {
        case YOLOModelType::YOLO11:
            // For YOLO11, we'll return a wrapper that uses the singleton
            return nullptr; // TODO: Implement wrapper
        case YOLOModelType::YOLO26:
            // For YOLO26, we'll return a wrapper that uses the singleton
            return nullptr; // TODO: Implement wrapper
        default:
            return nullptr;
    }
}

bool CYOLODetectorFactory::initializeDetector(const std::string& cam_path, 
                                             const std::string& onnx_model_path,
                                             const std::string& virtual_device_path, 
                                             std::vector<std::string>& classNames,
                                             CCallBack_YOLOGeneric* callback)
{
    // Detect model type
    m_current_model_type = detectModelType(onnx_model_path);
    
    std::cout << _INFO_CONSOLE_TEXT << "Detected model type: ";
    switch (m_current_model_type) {
        case YOLOModelType::YOLO11:
            std::cout << "YOLO11";
            break;
        case YOLOModelType::YOLO26:
            std::cout << "YOLO26";
            break;
        default:
            std::cout << "Unknown (defaulting to YOLO11)";
            m_current_model_type = YOLOModelType::YOLO11;
            break;
    }
    std::cout << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    // Use the appropriate singleton based on model type
    bool result = false;
    if (m_current_model_type == YOLOModelType::YOLO26) {
        result = CYOLOGenericDetector26::getInstance().init(cam_path, onnx_model_path, virtual_device_path, classNames, callback);
    } else {
        result = CYOLOGenericDetector::getInstance().init(cam_path, onnx_model_path, virtual_device_path, classNames, callback);
    }
    
    if (result) {
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Detector initialized successfully with model: " 
                  << onnx_model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
    } else {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize detector" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    
    return result;
}

}
}
