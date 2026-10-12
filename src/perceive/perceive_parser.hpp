#ifndef PERCEIVE_PARSER_H
#define PERCEIVE_PARSER_H

#include "../helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/de_message_parser_base.hpp"
#include "perceive_main.hpp"
#include "perceive_facade.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace perceive
{

class CPerceive_Parser : public de::comm::CAndruavMessageParserBase
{
public:
    CPerceive_Parser()
        : m_tracker_main(CPerceive_Main::getInstance()),
          m_tracker_facade(CPerceive_Facade::getInstance())
    {
    }

    ~CPerceive_Parser() {}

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
    CPerceive_Main& m_tracker_main;
    CPerceive_Facade& m_tracker_facade;
};

}
}

#endif
