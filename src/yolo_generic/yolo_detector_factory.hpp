#ifndef YOLO_DETECTOR_FACTORY_H
#define YOLO_DETECTOR_FACTORY_H

#include <string>
#include <vector>
#include <memory>
#include "yolo_detectors/yolo_generic_detector_11.hpp"
#include "yolo_detectors/yolo_generic_detector_26.hpp"
#include "yolo_generic_callback.hpp"
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic
{

enum class YOLOModelType {
    YOLO11,
    YOLO26,
    UNKNOWN
};

// Base interface for detectors
class IYOLOGenericDetector {
public:
    virtual ~IYOLOGenericDetector() = default;
    virtual bool init(const std::string& cam_path, const std::string& onnx_model_path, 
                      const std::string& virtual_device_path, std::vector<std::string>& classNames, 
                      CCallBack_YOLOGeneric* callback) = 0;
    virtual bool uninit() = 0;
    virtual int run() = 0;
    virtual void detect() = 0;
    virtual void pause() = 0;
    virtual void stop() = 0;
};

class CYOLODetectorFactory
{
public:
    static CYOLODetectorFactory& getInstance()
    {
        static CYOLODetectorFactory instance;
        return instance;
    }

    CYOLODetectorFactory(CYOLODetectorFactory const&) = delete;
    void operator=(CYOLODetectorFactory const&) = delete;

private:
    CYOLODetectorFactory() {}

public:
    // Detect model type based on filename or model inspection
    YOLOModelType detectModelType(const std::string& model_path);
    
    // Create appropriate detector instance
    std::unique_ptr<IYOLOGenericDetector> createDetector(YOLOModelType model_type);
    
    // Initialize the appropriate detector based on model type
    bool initializeDetector(const std::string& cam_path, 
                           const std::string& onnx_model_path,
                           const std::string& virtual_device_path, 
                           std::vector<std::string>& classNames,
                           CCallBack_YOLOGeneric* callback);

private:
    // Check if model file exists and inspect it
    bool inspectModelFile(const std::string& model_path, YOLOModelType& type);
    
    // Get model type from filename
    YOLOModelType getModelTypeFromFilename(const std::string& filename);
    
    // Active detector instance
    std::unique_ptr<IYOLOGenericDetector> m_active_detector;
    YOLOModelType m_current_model_type = YOLOModelType::UNKNOWN;
};

}
}

#endif
