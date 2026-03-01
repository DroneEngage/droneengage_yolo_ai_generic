#include <iostream>
#include "../defines.hpp"
#include "../helpers/helpers.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "yolo_generic_parser.hpp"

using namespace de::yolo_generic;

void CYOLOGeneric_Parser::parseMessage(Json_de& andruav_message, const char* full_message, const int& full_message_length)
{
    const int messageType = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_TYPE].get<int>();
    bool is_binary = !(full_message[full_message_length-1]==125 || (full_message[full_message_length-2]==125));
    UNUSED(is_binary);

    if (messageType == TYPE_AndruavMessage_RemoteExecute)
    {
        parseRemoteExecute(andruav_message);
        return;
    }

    Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];
    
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
    std::cout << "Remote command: " << remoteCommand << std::endl;
    #endif
    
    switch (remoteCommand)
    {
        // Add remote commands as needed
    }
}
