#ifndef YOLO_GENERIC_DETECTOR_26_H
#define YOLO_GENERIC_DETECTOR_26_H

#include "yolo_generic_detector_base.hpp"

namespace de
{
namespace yolo_generic
{

class CYOLOGenericDetector26 : public CYOLOGenericDetectorBase
{
public:
    static CYOLOGenericDetector26& getInstance()
    {
        static CYOLOGenericDetector26 instance;
        return instance;
    }

    CYOLOGenericDetector26(CYOLOGenericDetector26 const&) = delete;
    void operator=(CYOLOGenericDetector26 const&) = delete;

private:
    CYOLOGenericDetector26() {}

protected:
    // Model-specific virtual method implementations
    std::vector<Json_de> postprocessOutput(OrtValue** outputs, int output_count, 
                                           int original_width, int original_height) override;
    std::vector<int64_t> getOutputShape() const override { return {1, 300, 6}; }
    std::string getModelName() const override { return "YOLO26"; }

public:
    ~CYOLOGenericDetector26()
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
