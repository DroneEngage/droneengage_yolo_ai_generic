#ifndef ONNX_BACKEND_FACTORY_H
#define ONNX_BACKEND_FACTORY_H

#include <string>
#include "../../perceive_backend.hpp"

namespace de
{
namespace perceive
{
namespace onnx
{

enum class YOLOModelType {
    YOLO11,
    YOLO26,
    UNKNOWN
};

// Model family from the model file name (yolo11 / yolo26); UNKNOWN when it
// carries neither marker.
YOLOModelType detectModelType(const std::string& model_path);

// The ONNX backend for the model family of model_path. Unknown names fall
// back to the YOLO11 output layout. The returned backend is a process-wide
// instance; the caller does not own it.
IPerceiveBackend* createOnnxBackend(const std::string& model_path);

}
}
}

#endif
