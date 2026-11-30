#include <stdio.h>
#include <signal.h>
#include <iostream>

#include "./helpers/colors.hpp"
#include "./helpers/helpers.hpp"
#include "./helpers/getopt_cpp.hpp"
#include "./helpers/util_rpi.hpp"
#include "version.hpp"
#include "defines.hpp"

std::string configName = "de_perceive.config.module.json";
std::string localConfigName = "de_perceive.config.local";

#include "./de_common/de_databus/messages.hpp"
#include "./de_common/de_databus/configFile.hpp"
#include "./de_common/de_databus/localConfigFile.hpp"
#include "./de_common/de_databus/udpClient.hpp"
#include "./de_common/de_databus/de_module.hpp"
#include "./de_common/helpers/shutdown_signal.hpp"
#include "./de_common/helpers/de_sim_gate.hpp"
// NB: de_sim_gate.hpp defines DE_SIM_BUILD=0 when unset, so use #if
// DE_SIM_BUILD for sim-only code, not #ifdef.
#if DE_SIM_BUILD
#include "./de_common/de_sim/de_sim_context.hpp"
#endif
#include "perceive/perceive_main.hpp"
#include "perceive/perceive_parser.hpp"

#include "./helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

// MP-0215: Sync_EventFire carries the operator's perceive.configure /
// perceive.restore commands (1086 fire forwarded to the namespace owner);
// CAPABILITY_INVOKE (6543) is added by setCapabilities. The manual 1076
// AI_Recognition_ACTION path is removed: configure/restore are the only
// way to change what is perceived.
#define MESSAGE_FILTER {TYPE_AndruavMessage_Sync_EventFire}

std::time_t instance_time_stamp;

de::comm::CModule& cModule = de::comm::CModule::getInstance();

std::time_t time_stamp;

bool exit_me = false;

std::string PartyID;
std::string GroupID;
std::string ModuleKey;
int AndruavServerConnectionStatus = SOCKET_STATUS_FREASH;

de::perceive::CPerceive_Main& cPerceive_Main = de::perceive::CPerceive_Main::getInstance();
de::perceive::CPerceive_Parser cPerceive_Parser = de::perceive::CPerceive_Parser();

de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
de::CLocalConfigFile& cLocalConfigFile = de::CLocalConfigFile::getInstance();

void quit_handler(int sig);


static std::string hardware_serial;

void _versionOnly(void)
{
    std::cout << version_string << std::endl;
}

void _version(void)
{
    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ "Drone-Engage Perceive Module " 
              << _INFO_CONSOLE_TEXT << "version " << version_string << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void _displaySerial(void)
{
    _version();
    std::cout << std::endl << _INFO_CONSOLE_TEXT "Serial Number: " << _TEXT_BOLD_HIGHTLITED_ 
              << hardware_serial << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void _usage(void)
{
    _version();
    std::cout << std::endl << _INFO_CONSOLE_TEXT "Options" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--serial:          display serial number needed for registration" 
              << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t                   -s " << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--config:          name and path of configuration file. default [" 
              << configName << "]" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t                   -c ./config.json" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--bconfig:          name and path of configuration file. default [" 
              << localConfigName << "]" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t                   -b ./config.local" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--version:         -v" << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void onReceive(const char* message, int len, Json_de jMsg)
{
    #ifdef DEBUG        
        std::cout << _INFO_CONSOLE_TEXT << "RX MSG: " << message << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    if (std::strcmp(jMsg[INTERMODULE_ROUTING_TYPE].get<std::string>().c_str(), CMD_TYPE_INTERMODULE) == 0)
    {
        const Json_de cmd = jMsg[ANDRUAV_PROTOCOL_MESSAGE_CMD];
        const int messageType = jMsg[ANDRUAV_PROTOCOL_MESSAGE_TYPE].get<int>();
    
        if (messageType == TYPE_AndruavModule_ID)
        {
            const int status = cmd["g"].get<int>();
            if (AndruavServerConnectionStatus != status)
            {
                // Connection status changed
            }
            AndruavServerConnectionStatus = status;
            return;
        }
    }
    
    cPerceive_Parser.parseMessage(jMsg, message, len);
}

void initSerial()
{
    helpers::CUtil_Rpi::getInstance().get_cpu_serial(hardware_serial);
    hardware_serial.append(get_linux_machine_id());
}

void initArguments(int argc, char* argv[])
{
    int opt;
    const struct GetOptLong::option options[] = {
        {"config",      true,  0, 'c'},
        {"bconfig",     true,  0, 'b'},
        {"serial",      false, 0, 's'},
        {"version",     false, 0, 'v'},
        {"versiononly", false, 0, 'o'},
        {"help",        false, 0, 'h'},
        {0, false, 0, 0}
    };
    
    GetOptLong gopt(argc, argv, "c:b:vh", options);

    while ((opt = gopt.getoption()) != -1) {
        switch (opt) {
        case 'c':
            configName = gopt.optarg;
            break;
        case 'b':
            localConfigName = gopt.optarg;
            break;
        case 'v':
            _version();
            exit(0);
            break;
        case 'o':
            _versionOnly();
            exit(0);
        case 's':
            _displaySerial();
            exit(0);
            break;
        case 'h':
            _usage();
            exit(0);
        default:
            printf("Unknown option '%c'\n", (char)opt);
            exit(1);
        }
    }
}

void initDEModule(int argc, char* argv[])
{
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();
    de::CLocalConfigFile& cLocalConfigFile = de::CLocalConfigFile::getInstance();
        
    cModule.defineModule(
        MODULE_CLASS_A_RECOGNITION,
        jsonConfig["module_id"],
        cLocalConfigFile.getStringField("module_key"),
        version_string,
        Json_de::array(MESSAGE_FILTER)
    );

    cModule.addModuleFeatures(MODULE_FEATURE_AI_RECOGNITION);
    cModule.setHardware(hardware_serial, ENUM_HARDWARE_TYPE::HARDWARE_TYPE_CPU);
    cModule.setMessageOnReceive(&onReceive);

    cPerceive_Main.setupCapabilities();

    // 0 = auto-detect: CModule::init() picks 8192 for localhost, 1472 for remote.
    int udp_chunk_size = 0;

    if (validateField(jsonConfig, "s2s_udp_packet_size", Json_de::value_t::string))
    {
        udp_chunk_size = std::stoi(jsonConfig["s2s_udp_packet_size"].get<std::string>());
    }
    else
    {
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "WARNING:" << _INFO_CONSOLE_TEXT << " MISSING FIELD "
                  << _ERROR_CONSOLE_BOLD_TEXT_ << "s2s_udp_packet_size " << _INFO_CONSOLE_TEXT
                  << "is missing in config file. Auto-detect mode is used." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    bool use_unix_socket = false;
    if (validateField(jsonConfig, "use_unix_socket", Json_de::value_t::boolean))
    {
        use_unix_socket = jsonConfig["use_unix_socket"].get<bool>();
    }

    // CA-0082: optional base dir for the unix-socket module bus (GL-0057),
    // same key as de_comm and de_camera. Empty = DE_UNIX_SOCKET_DIR env,
    // else /run/de_comm -> /tmp/de_comm.
    std::string unix_socket_dir;
    if (validateField(jsonConfig, "unix_socket_dir", Json_de::value_t::string))
    {
        unix_socket_dir = jsonConfig["unix_socket_dir"].get<std::string>();
    }

    cModule.init(jsonConfig["s2s_udp_target_ip"].get<std::string>(),
            std::stoi(jsonConfig["s2s_udp_target_port"].get<std::string>().c_str()),
            jsonConfig["s2s_udp_listening_ip"].get<std::string>(),
            std::stoi(jsonConfig["s2s_udp_listening_port"].get<std::string>().c_str()),
            udp_chunk_size,
            use_unix_socket,
            unix_socket_dir);
}

void init(int argc, char* argv[]) 
{
    signal(SIGINT, quit_handler);
    signal(SIGTERM, quit_handler);
    
    instance_time_stamp = std::time(nullptr);

    initArguments(argc, argv);
    initSerial();

    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << "=================== " 
              << "STARTING PLUGIN ===================" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    _version();

    std::cout << _LOG_CONSOLE_BOLD_TEXT << std::asctime(std::localtime(&instance_time_stamp)) 
              << instance_time_stamp << _INFO_CONSOLE_BOLD_TEXT << " seconds since the Epoch" 
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    cConfigFile.initConfigFile(configName.c_str());
    cLocalConfigFile.InitConfigFile(localConfigName.c_str());

    // DE-0271: stop here when the build mode and the sim block disagree -
    // a production de_perceive must not run with sim.enabled true, and a
    // sim de_perceive_sim must not run without it.
    de::sim::verifyStartup(cConfigFile.GetConfigJSON());

#if DE_SIM_BUILD
    // the one place that loads the "sim" block - every other component
    // asks de::sim::context() for seed/unit/feed/truth_path
    de::sim::context().load(cConfigFile.GetConfigJSON());
#endif

    ModuleKey = cLocalConfigFile.getStringField("module_key");
    if (ModuleKey == "")
    {
        ModuleKey = std::to_string(get_time_usec());
        cLocalConfigFile.addStringField("module_key", ModuleKey.c_str());
        cLocalConfigFile.apply();
    }

    cPerceive_Main.init();

    initDEModule(argc, argv);
}

void uninit()
{
    cPerceive_Main.uninit();
    cModule.uninit();
    // Don't call exit(0) here - let the main loop exit naturally
}

void quit_handler(int sig)
{
    std::cout << _INFO_CONSOLE_TEXT << std::endl << "TERMINATING AT USER REQUEST" 
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    try 
    {
        exit_me = true;  // Use the correct variable name
        uninit();
    }
    catch (int error)
    {
    }
}

#if !DE_SIM_BUILD
// DE-0271: the production marker exists in a production build only. In a
// sim build this file still provides moduleMain(); main_sim.cpp holds
// main() and its own DE_EXPECT_SIM(true).
DE_EXPECT_SIM(false);
#endif

int moduleMain(int argc, char* argv[])
{
    #ifdef DDEBUG
        std::cout << _INFO_CONSOLE_BOLD_TEXT << " ========================== DDEBUG ENABLED =========================="   
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    init(argc, argv);

    while (!exit_me && !de::shutdown::requested())
    {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    if (!exit_me)
    {
        // de_module_request_stop (Android) asked for shutdown outside the
        // signal path - run the same teardown here in normal context.
        uninit();
    }

    return 0;
}

#ifdef DE_ANDROID
// Android module host (megaplan N2): libde_host dlopen's this library in a
// dedicated process and drives it through these two exports.
extern "C" __attribute__((visibility("default"))) void de_module_request_stop(void)
{
    de::shutdown::request();
}

extern "C" __attribute__((visibility("default"))) int de_module_main(int argc, char *argv[])
{
    return moduleMain(argc, argv);
}
#else
#if !DE_SIM_BUILD
// DE-0271: main() lives here in the production build; the sim build's
// main() is in main_sim.cpp - both reach this file's moduleMain().
int main(int argc, char* argv[])
{
    return moduleMain(argc, argv);
}
#endif
#endif
