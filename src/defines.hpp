#ifndef DEFINES_H_
#define DEFINES_H_

#include <string>

#include "./de_common/helpers/shutdown_signal.hpp"

#define UNUSED(expr) do { (void)(expr); } while (0)

inline std::string configName = "de_perceive.config.module.json";
inline std::string localConfigName = "de_perceive.config.local";
inline bool exit_me = false;

inline void resetModuleRunState()
{
    exit_me = false;
    configName = "de_perceive.config.module.json";
    localConfigName = "de_perceive.config.local";
    de::shutdown::g_requested = 0;
}

#endif
