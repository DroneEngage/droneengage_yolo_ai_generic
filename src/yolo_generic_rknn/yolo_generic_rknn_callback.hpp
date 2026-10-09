#ifndef YOLO_GENERIC_RKNN_CALLBACK_H
#define YOLO_GENERIC_RKNN_CALLBACK_H

#include "../helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic_rknn
{

class CCallBack_YOLOGenericRKNN
{
public:
    virtual void onTrack(const Json_de targets) = 0;
    virtual void onBestObject(const Json_de targets) = 0;
    virtual void onTrackStatusChanged(const int& status) = 0;
    virtual void onCameraOverlayDetections(const Json_de overlay_detections) = 0;
    virtual void onCameraOverlayRemove() = 0;
};

}
}

#endif
