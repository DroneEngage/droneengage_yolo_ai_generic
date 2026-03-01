#ifndef YOLO_GENERIC_PARSER_H
#define YOLO_GENERIC_PARSER_H

#include "../helpers/json_nlohmann.hpp"
#include "yolo_generic_main.hpp"
#include "yolo_generic_facade.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace yolo_generic
{

class CYOLOGeneric_Parser
{
public:
    CYOLOGeneric_Parser()
        : m_tracker_main(CYOLOGeneric_Main::getInstance()),
          m_tracker_facade(CYOLOGeneric_Facade::getInstance())
    {
    }

    ~CYOLOGeneric_Parser() {}

public:
    void parseMessage(Json_de& andruav_message, const char* full_message, const int& full_message_length);

private:
    void parseRemoteExecute(Json_de& andruav_message);

private:
    CYOLOGeneric_Main& m_tracker_main;
    CYOLOGeneric_Facade& m_tracker_facade;
};

}
}

#endif
