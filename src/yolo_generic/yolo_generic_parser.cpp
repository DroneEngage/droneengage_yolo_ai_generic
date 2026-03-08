#include <iostream>
#include "../../defines.hpp"
#include "../../helpers/helpers.hpp"
#include "../../de_common/de_databus/messages.hpp"
#include "yolo_generic_parser.hpp"

using namespace de::yolo_generic;

void CYOLOGeneric_Parser::parseCommand(Json_de& andruav_message, const char* full_message, const int& full_message_length, int messageType, uint32_t permission)
{
    UNUSED(full_message);
    UNUSED(full_message_length);
    UNUSED(permission);

    Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];
    
    std::cout << cmd << std::endl;  // Add debug output to match RPI version
    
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
                    
                    #ifdef DEBUG
                    std::cout << "TrackingTarget_ACTION_AI_Recognition_SEARCH" << std::endl;
                    #endif
                    m_tracker_main.startTrackingObjects(class_indicies);
                }
                break;
                
                case TrackingTarget_ACTION_AI_Recognition_DISABLE:
                {
                    #ifdef DEBUG
                    std::cout << "TrackingTarget_ACTION_AI_Recognition_DISABLE" << std::endl;
                    #endif
                    m_tracker_main.disableTracking();
                }
                break;

                case TrackingTarget_ACTION_AI_Recognition_ENABLE:
                {
                    #ifdef DEBUG
                    std::cout << "TrackingTarget_ACTION_AI_Recognition_ENABLE" << std::endl;
                    #endif
                    m_tracker_main.enableTracking();
                }
                break;

                case TrackingTarget_ACTION_AI_Recognition_CLASS_LIST:
                {
                    #ifdef DEBUG
                    std::cout << "TrackingTarget_ACTION_AI_Recognition_CLASS_LIST" << std::endl;
                    #endif
                    m_tracker_facade.sendTrackingClassesList(std::string(""));
                }
                break;
            }
        }
        break;
    }
}

void CYOLOGeneric_Parser::parseRemoteExecute(Json_de& andruav_message)
{
    const Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];
    
    if (!validateField(cmd, "C", Json_de::value_t::number_unsigned)) return;
                
    const int remoteCommand = cmd["C"].get<int>();
    
    #ifdef DEBUG
    std::cout << "cmd: " << remoteCommand << std::endl;  // Match RPI version format
    #endif
    
    switch (remoteCommand)
    {
        // Add remote commands as needed
    }
}
