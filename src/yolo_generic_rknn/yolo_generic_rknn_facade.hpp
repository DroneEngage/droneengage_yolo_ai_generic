#ifndef YOLO_GENERIC_RKNN_FACADE_H
#define YOLO_GENERIC_RKNN_FACADE_H

#include <string>
#include "../de_common/de_databus/de_facade_base.hpp"
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic_rknn
{

class CYOLOGenericRKNN_Facade : public de::comm::CFacade_Base
{
public:
    static CYOLOGenericRKNN_Facade& getInstance()
    {
        static CYOLOGenericRKNN_Facade instance;
        return instance;
    }

    CYOLOGenericRKNN_Facade(CYOLOGenericRKNN_Facade const&) = delete;
    void operator=(CYOLOGenericRKNN_Facade const&) = delete;

private:
    CYOLOGenericRKNN_Facade()
    {
    }

public:
    void sendTrackingTargetsLocation(const std::string& target_party_id, const Json_de targets_location) const;
    void sendTrackingBestTargetsLocation(const std::string& target_party_id, const Json_de targets_location) const;
    void sendTrackingTargetStatus(const std::string& target_party_id, const int status) const;
    void sendCameraOverlayDetections(const std::string& target_party_id, const Json_de overlay_detections) const;
    void sendCameraOverlayRemove(const std::string& target_party_id) const;

private:
    // stamps the resolved camera target `t` (CA-0027) on an outgoing
    // CAMERA_OVERLAY_ACTION message; no-op when the target is empty
    void applyOverlayTarget(Json_de& message) const;

private:
    mutable int m_overlay_drawn_count = 0;
};

}
}

#endif
