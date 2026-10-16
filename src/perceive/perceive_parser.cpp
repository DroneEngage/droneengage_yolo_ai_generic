#include <iostream>
#include "../defines.hpp"
#include "../helpers/helpers.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "perceive_parser.hpp"

using namespace de::perceive;

void CPerceive_Parser::parseCommand(Json_de& andruav_message, const char* full_message, const int& full_message_length, int messageType, uint32_t permission)
{
    UNUSED(full_message);
    UNUSED(full_message_length);
    UNUSED(permission);

    Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];
    
    std::cout << cmd << std::endl;  // Add debug output to match RPI version
    
    switch (messageType)
    {
        case TYPE_AndruavMessage_Sync_EventFire:
        {
            // MP-0215: perceive.configure / perceive.restore commands -
            // the operator panel's 1086 fire forwarded to this namespace's
            // owner. Never blocks the receive thread.
            m_tracker_main.onEventCommand(cmd);
        }
        break;
    }
}

void CPerceive_Parser::parseRemoteExecute(Json_de& andruav_message)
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
