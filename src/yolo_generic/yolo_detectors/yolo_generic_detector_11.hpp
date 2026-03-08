#ifndef YOLO_GENERIC_DETECTOR_11_H
#define YOLO_GENERIC_DETECTOR_11_H

#include "yolo_generic_detector_base.hpp"

namespace de
{
namespace yolo_generic
{

class CYOLOGenericDetector : public CYOLOGenericDetectorBase
{
public:
    static CYOLOGenericDetector& getInstance()
    {
        static CYOLOGenericDetector instance;
        return instance;
    }

    CYOLOGenericDetector(CYOLOGenericDetector const&) = delete;
    void operator=(CYOLOGenericDetector const&) = delete;

private:
    CYOLOGenericDetector() {}

protected:
    // Model-specific virtual method implementations
    std::vector<Json_de> postprocessOutput(OrtValue** outputs, int output_count, 
                                           int original_width, int original_height) override;
    std::vector<int64_t> getOutputShape() const override { return {1, 84, 8400}; }
    std::string getModelName() const override { return "YOLO11"; }

public:
    ~CYOLOGenericDetector()
    {
        if (!m_exit_thread)
        {
            uninit();
        }
    }

    // Use inherited public interface from base class

    // Use inherited processFrame from base class

    // Use inherited ONNX Runtime methods from base class

    // All member variables are now inherited from base class
};

}
}

#endif
