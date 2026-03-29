#include <iostream>
#include "../defines.hpp"
#include "../helpers/helpers.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "yolo_generic_rknn_parser.hpp"

using namespace de::yolo_generic_rknn;

void CYOLOGenericRKNN_Parser::parseCommand(Json_de& andruav_message, const char* full_message, const int& full_message_length, int messageType, uint32_t permission)
{
    UNUSED(full_message);
    UNUSED(full_message_length);
    UNUSED(permission);

    Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    std::cout << cmd << std::endl;

    switch (messageType)
    {
        case TYPE_AndruavMessage_AI_Recognition_ACTION:
        {
            if (!cmd.contains("a") || !cmd["a"].is_number_integer()) return;

            switch (cmd["a"].get<int>())
            {
                case TrackingTarget_ACTION_AI_Recognition_SEARCH:
                {
                    if (!cmd.contains("i") || !cmd["i"].is_array()) return;
                    const Json_de& class_indicies = cmd["i"];
                    m_tracker_main.startTrackingObjects(class_indicies);
                }
                break;

                case TrackingTarget_ACTION_AI_Recognition_DISABLE:
                {
                    m_tracker_main.disableTracking();
                }
                break;

                case TrackingTarget_ACTION_AI_Recognition_ENABLE:
                {
                    m_tracker_main.enableTracking();
                }
                break;

                case TrackingTarget_ACTION_AI_Recognition_CLASS_LIST:
                {
                    m_tracker_facade.sendTrackingClassesList(std::string(""));
                }
                break;
            }
        }
        break;
    }
}

void CYOLOGenericRKNN_Parser::parseRemoteExecute(Json_de& andruav_message)
{
    const Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    if (!validateField(cmd, "C", Json_de::value_t::number_unsigned)) return;

    const int remoteCommand = cmd["C"].get<int>();
    UNUSED(remoteCommand);
}
