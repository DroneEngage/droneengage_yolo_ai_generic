#include <stdio.h>
#include <signal.h>
#include <iostream>

#include "./helpers/colors.hpp"
#include "./helpers/helpers.hpp"
#include "./helpers/getopt_cpp.hpp"
#include "./helpers/util_rpi.hpp"
#include "version.hpp"
#include "defines.hpp"

std::string configName = "de_yolo_ai_generic_rknn.config.module.json";
std::string localConfigName = "de_yolo_ai_generic.config.local";

#include "./de_common/de_databus/messages.hpp"
#include "./de_common/de_databus/configFile.hpp"
#include "./de_common/de_databus/localConfigFile.hpp"
#include "./de_common/de_databus/udpClient.hpp"
#include "./de_common/de_databus/de_module.hpp"
#include "yolo_generic_rknn/yolo_generic_rknn_main.hpp"
#include "yolo_generic_rknn/yolo_generic_rknn_parser.hpp"

#include "./helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

#define MESSAGE_FILTER {TYPE_AndruavMessage_AI_Recognition_ACTION,\
                        TYPE_AndruavMessage_AI_Recognition_STATUS\
                        }

std::time_t instance_time_stamp;

de::comm::CModule& cModule = de::comm::CModule::getInstance();

bool exit_me = false;
std::string ModuleKey;
int AndruavServerConnectionStatus = SOCKET_STATUS_FREASH;

static std::string hardware_serial;

bool m_exit = false;

de::yolo_generic_rknn::CYOLOGenericRKNN_Main& cYOLOGenericRKNN_Main = de::yolo_generic_rknn::CYOLOGenericRKNN_Main::getInstance();
de::yolo_generic_rknn::CYOLOGenericRKNN_Parser cYOLOGenericRKNN_Parser = de::yolo_generic_rknn::CYOLOGenericRKNN_Parser();

de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
de::CLocalConfigFile& cLocalConfigFile = de::CLocalConfigFile::getInstance();

void quit_handler(int sig);

void _versionOnly(void)
{
    std::cout << version_string << std::endl;
}

void _version(void)
{
    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ "Drone-Engage YOLO AI Generic RKNN Module "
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
            AndruavServerConnectionStatus = status;
            return;
        }
    }

    cYOLOGenericRKNN_Parser.parseMessage(jMsg, message, len);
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

    GetOptLong gopt(argc, argv, "c:vh", options);

    while ((opt = gopt.getoption()) != -1)
    {
        switch (opt)
        {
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
    UNUSED(argc);
    UNUSED(argv);

    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();
    de::CLocalConfigFile& localConfigFile = de::CLocalConfigFile::getInstance();

    cModule.defineModule(
        MODULE_CLASS_A_RECOGNITION,
        jsonConfig["module_id"],
        localConfigFile.getStringField("module_key"),
        version_string,
        Json_de::array(MESSAGE_FILTER)
    );

    cModule.addModuleFeatures(MODULE_FEATURE_AI_RECOGNITION);
    cModule.setHardware(hardware_serial, ENUM_HARDWARE_TYPE::HARDWARE_TYPE_CPU);
    cModule.setMessageOnReceive(&onReceive);

    // 0 = auto-detect: CModule::init() picks 8192 for localhost, 1472 for remote.
    int udp_chunk_size = 0;

    if (validateField(jsonConfig, "s2s_udp_packet_size", Json_de::value_t::string))
    {
        udp_chunk_size = std::stoi(jsonConfig["s2s_udp_packet_size"].get<std::string>());
    }

    bool use_unix_socket = false;
    if (validateField(jsonConfig, "use_unix_socket", Json_de::value_t::boolean))
    {
        use_unix_socket = jsonConfig["use_unix_socket"].get<bool>();
    }

    cModule.init(jsonConfig["s2s_udp_target_ip"].get<std::string>(),
            std::stoi(jsonConfig["s2s_udp_target_port"].get<std::string>().c_str()),
            jsonConfig["s2s_udp_listening_ip"].get<std::string>(),
            std::stoi(jsonConfig["s2s_udp_listening_port"].get<std::string>().c_str()),
            udp_chunk_size,
            use_unix_socket);
}

void init(int argc, char* argv[])
{
    signal(SIGINT, quit_handler);
    signal(SIGTERM, quit_handler);

    instance_time_stamp = std::time(nullptr);

    initArguments(argc, argv);
    initSerial();

    cConfigFile.initConfigFile(configName.c_str());
    cLocalConfigFile.InitConfigFile(localConfigName.c_str());

    ModuleKey = cLocalConfigFile.getStringField("module_key");
    if (ModuleKey == "")
    {
        ModuleKey = std::to_string(get_time_usec());
        cLocalConfigFile.addStringField("module_key", ModuleKey.c_str());
        cLocalConfigFile.apply();
    }

    cYOLOGenericRKNN_Main.init();
    initDEModule(argc, argv);
}

void uninit()
{
    cYOLOGenericRKNN_Main.uninit();
    m_exit = true;
}

void quit_handler(int sig)
{
    UNUSED(sig);
    std::cout << _INFO_CONSOLE_TEXT << std::endl << "TERMINATING AT USER REQUEST"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    exit_me = true;
    uninit();
}

int main(int argc, char* argv[])
{
    #ifdef DDEBUG
        std::cout << _INFO_CONSOLE_BOLD_TEXT << " ========================== DDEBUG ENABLED =========================="
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    init(argc, argv);

    while (!exit_me)
    {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}
