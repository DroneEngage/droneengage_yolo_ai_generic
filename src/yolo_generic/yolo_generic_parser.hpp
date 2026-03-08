#ifndef YOLO_GENERIC_PARSER_H
#define YOLO_GENERIC_PARSER_H

#include "../../helpers/json_nlohmann.hpp"
#include "../../de_common/de_databus/de_message_parser_base.hpp"
#include "yolo_generic_main.hpp"
#include "yolo_generic_facade.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic
{

class CYOLOGeneric_Parser : public de::comm::CAndruavMessageParserBase
{
public:
    CYOLOGeneric_Parser()
        : m_tracker_main(CYOLOGeneric_Main::getInstance()),
          m_tracker_facade(CYOLOGeneric_Facade::getInstance())
    {
    }

    ~CYOLOGeneric_Parser() {}

protected:
    void parseRemoteExecute(Json_de &andruav_message) override;
    void parseCommand(Json_de &andruav_message, const char *full_message, const int &full_message_length, int messageType, uint32_t permission) override;

    inline bool validateField (const Json_de& message, const char *field_name, const Json_de::value_t field_type)
    {
        if (
            (message.contains(field_name) == false) 
            || (message[field_name].type() != field_type)
            ) 
            return false;

        return true;
    }

private:
    CYOLOGeneric_Main& m_tracker_main;
    CYOLOGeneric_Facade& m_tracker_facade;
};

}
}

#endif
