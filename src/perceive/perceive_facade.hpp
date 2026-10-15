#ifndef PERCEIVE_FACADE_H
#define PERCEIVE_FACADE_H

#include <string>
#include "../de_common/de_databus/de_facade_base.hpp"
#include "../de_common/helpers/obs.hpp"
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace perceive
{

class CPerceive_Facade : public de::comm::CFacade_Base
{
public:
    static CPerceive_Facade& getInstance()
    {
        static CPerceive_Facade instance;
        return instance;
    }

    CPerceive_Facade(CPerceive_Facade const&) = delete;
    void operator=(CPerceive_Facade const&) = delete;

private:
    CPerceive_Facade()
    {
    }

public:
    void sendObservations(const std::string& target_party_id, const de::ai::ObservationFrame& frame) const;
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
