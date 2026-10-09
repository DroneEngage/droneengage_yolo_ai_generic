#ifndef YOLO_GENERIC_FACADE_H
#define YOLO_GENERIC_FACADE_H

#include <string>
#include "../de_common/de_databus/de_facade_base.hpp"
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic
{

class CYOLOGeneric_Facade : public de::comm::CFacade_Base
{
public:
    static CYOLOGeneric_Facade& getInstance()
    {
        static CYOLOGeneric_Facade instance;
        return instance;
    }

    CYOLOGeneric_Facade(CYOLOGeneric_Facade const&) = delete;
    void operator=(CYOLOGeneric_Facade const&) = delete;

private:
    CYOLOGeneric_Facade()
    {
    }

public:
    void sendTrackingTargetsLocation(const std::string& target_party_id, const Json_de targets_location) const;
    void sendTrackingBestTargetsLocation(const std::string& target_party_id, const Json_de targets_location) const;
    void sendTrackingClassesList(const std::string& target_party_id);
    void sendTrackingTargetStatus(const std::string& target_party_id, const int status) const;
    void sendCameraOverlayDetections(const std::string& target_party_id, const Json_de overlay_detections) const;
    void sendCameraOverlayRemove(const std::string& target_party_id) const;

private:
    mutable int m_overlay_drawn_count = 0;
};

}

}

#endif
