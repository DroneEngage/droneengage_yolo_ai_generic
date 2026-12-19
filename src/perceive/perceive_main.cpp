#include <iostream>
#include "../defines.hpp"
#include "../helpers/colors.hpp"
#include "../helpers/helpers.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/localConfigFile.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_libs/overlay_target.hpp"
#include "../version.hpp"
#include "perceive_main.hpp"
#include "perceive_capabilities.hpp"
#include "model_package.hpp"
#include "video.hpp"
#ifdef PERCEIVE_BACKEND_ONNX
#include "backends/onnx/onnx_backend_factory.hpp"
#endif
#ifdef PERCEIVE_BACKEND_LITERT
#include "backends/litert/litert_backend.hpp"
#endif
#ifdef PERCEIVE_BACKEND_IMX500_UDP
#include "backends/imx500_udp/imx500_udp_backend.hpp"
#endif
#ifdef PERCEIVE_BACKEND_HAILO
#include "backends/hailo/hailo_backend.hpp"
#endif
#ifdef PERCEIVE_BACKEND_RKNN
#include "backends/rknn/rknn_backend.hpp"
#endif
#ifdef PERCEIVE_BACKEND_SIM
// DE-0272 lands backends/sim/perceive_sim.hpp - its include goes here.
#endif

using namespace de::perceive;

bool CPerceive_Main::init()
{
    de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();

    std::string supported_backends;
#ifdef PERCEIVE_BACKEND_ONNX
    supported_backends += "onnx, ";
#endif
#ifdef PERCEIVE_BACKEND_LITERT
    supported_backends += "litert, ";
#endif
#ifdef PERCEIVE_BACKEND_IMX500_UDP
    supported_backends += "imx500_udp, ";
#endif
#ifdef PERCEIVE_BACKEND_HAILO
    supported_backends += "hailo, ";
#endif
#ifdef PERCEIVE_BACKEND_RKNN
    supported_backends += "rknn, ";
#endif
#ifdef PERCEIVE_BACKEND_SIM
    supported_backends += "sim, ";
#endif
    if (supported_backends.size() >= 2) supported_backends.resize(supported_backends.size() - 2);

    if (!validateField(jsonConfig, "backend", nlohmann::json::value_t::string))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                  << "Missing field or bad string format " << _INFO_CONSOLE_BOLD_TEXT
                  << " backend " << _NORMAL_CONSOLE_TEXT_ << "(supported: " << supported_backends << ")" << std::endl;
        return false;
    }

    const std::string backend_name = jsonConfig["backend"].get<std::string>();
    m_backend_name = backend_name;

    bool backend_supported = false;
#ifdef PERCEIVE_BACKEND_ONNX
    backend_supported = backend_supported || (backend_name == "onnx");
#endif
#ifdef PERCEIVE_BACKEND_LITERT
    backend_supported = backend_supported || (backend_name == "litert");
#endif
#ifdef PERCEIVE_BACKEND_IMX500_UDP
    backend_supported = backend_supported || (backend_name == "imx500_udp");
#endif
#ifdef PERCEIVE_BACKEND_HAILO
    backend_supported = backend_supported || (backend_name == "hailo");
#endif
#ifdef PERCEIVE_BACKEND_RKNN
    backend_supported = backend_supported || (backend_name == "rknn");
#endif
#ifdef PERCEIVE_BACKEND_SIM
    backend_supported = backend_supported || (backend_name == "sim");
#endif
    if (!backend_supported)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                  << "unsupported backend " << _INFO_CONSOLE_BOLD_TEXT << backend_name
                  << _NORMAL_CONSOLE_TEXT_ << " (supported: " << supported_backends << ")" << std::endl;
        return false;
    }

    // a detections-over-UDP backend has no video devices and no model file
    const bool backend_reads_video = (backend_name != "imx500_udp");
    const bool backend_needs_model = (backend_name != "imx500_udp");

    std::string source_video_device = "";
    std::string output_video_device = "";
    std::string frame_bus_socket = "";
    std::string model_path = "";

    if (backend_reads_video)
    {
#ifdef DE_ANDROID
        // The frame bus replaces V4L2 on Android (DISC-05 D2): there are no
        // /dev/video nodes to resolve, only the producer's Unix socket path
        // the generated config carries.
        if (jsonConfig.contains("frame_bus_socket") && jsonConfig["frame_bus_socket"].is_string())
        {
            frame_bus_socket = jsonConfig["frame_bus_socket"].get<std::string>();
        }

        if (frame_bus_socket.empty())
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                      << "FATAL ERROR: " << _INFO_CONSOLE_TEXT
                      << CConfigFile::getInstance().getFileName()
                      << " does not have field " << _ERROR_CONSOLE_TEXT_
                      << "[frame_bus_socket]" << _NORMAL_CONSOLE_TEXT_
                      << std::endl;

            return false;
        }

        std::cout << _LOG_CONSOLE_BOLD_TEXT
                  << "Using frame_bus_socket:" << _INFO_CONSOLE_BOLD_TEXT
                  << frame_bus_socket << _NORMAL_CONSOLE_TEXT_
                  << std::endl;
#else
        // CA-0066: "source" picks the live input transport - "v4l2"
        // (default, the pipeline as today) or "framebus" (a de_capture
        // channel socket, group B protocol in de_framebus/PROTOCOL.md).
        std::string video_source = "v4l2";
        if (jsonConfig.contains("source") && jsonConfig["source"].is_string())
        {
            video_source = jsonConfig["source"].get<std::string>();
        }
        if (video_source != "v4l2" && video_source != "framebus")
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                      << "FATAL ERROR: " << _INFO_CONSOLE_TEXT
                      << "invalid source " << _ERROR_CONSOLE_TEXT_ << video_source
                      << _INFO_CONSOLE_TEXT << " - expected v4l2 or framebus"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return false;
        }
        const bool source_is_framebus = (video_source == "framebus");

        if (source_is_framebus)
        {
            // the channel socket path: "frame_bus_socket" names it
            // directly; "frame_bus_channel" resolves to
            // <frame_bus_socket_dir>/<channel>.sock - the name de_capture
            // gives its channel listen sockets (default dir
            // /tmp/de_capture).
            if (jsonConfig.contains("frame_bus_socket") && jsonConfig["frame_bus_socket"].is_string())
            {
                frame_bus_socket = jsonConfig["frame_bus_socket"].get<std::string>();
            }
            else if (jsonConfig.contains("frame_bus_channel") && jsonConfig["frame_bus_channel"].is_string())
            {
                std::string socket_dir = "/tmp/de_capture";
                if (jsonConfig.contains("frame_bus_socket_dir") && jsonConfig["frame_bus_socket_dir"].is_string())
                {
                    socket_dir = jsonConfig["frame_bus_socket_dir"].get<std::string>();
                }
                frame_bus_socket = socket_dir + "/"
                                 + jsonConfig["frame_bus_channel"].get<std::string>() + ".sock";
            }

            if (frame_bus_socket.empty())
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                          << "FATAL ERROR: " << _INFO_CONSOLE_TEXT
                          << CConfigFile::getInstance().getFileName()
                          << " source=framebus needs field "
                          << _ERROR_CONSOLE_TEXT_ << "[frame_bus_socket or frame_bus_channel]"
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
                return false;
            }

            std::cout << _LOG_CONSOLE_BOLD_TEXT
                      << "Using framebus channel socket:" << _INFO_CONSOLE_BOLD_TEXT
                      << frame_bus_socket << _NORMAL_CONSOLE_TEXT_
                      << std::endl;

            // the annotated/passthrough writer stays closed on the bus
            // path - output_video_device is not read here.
        }

        // Resolve source video device by name if provided
        if (!source_is_framebus && jsonConfig.contains("source_video_device_name") && jsonConfig["source_video_device_name"].is_string())
        {
            const std::string source_name = jsonConfig["source_video_device_name"].get<std::string>();
            const int source_index = de::tracker::CVideo::findVideoDeviceIndex(source_name);
            if (source_index >= 0)
            {
                source_video_device = std::string("/dev/video") + std::to_string(source_index);
                std::cout << _LOG_CONSOLE_BOLD_TEXT << "Using source_video_device_name:"
                          << _INFO_CONSOLE_BOLD_TEXT << source_name << " -> " << source_video_device
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }

        if (!source_is_framebus && source_video_device.empty())
        {
            if (!jsonConfig.contains("source_video_device"))
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                          << "FATAL ERROR: " << _INFO_CONSOLE_TEXT
                          << CConfigFile::getInstance().getFileName()
                          << " does not have field " << _ERROR_CONSOLE_TEXT_
                          << "[source_video_device]" << _NORMAL_CONSOLE_TEXT_
                          << std::endl;

                return false;
            }
            else {
                source_video_device = jsonConfig["source_video_device"].get<std::string>();

                std::cout << _LOG_CONSOLE_BOLD_TEXT
                          << "Using source_video_device:" << _INFO_CONSOLE_BOLD_TEXT
                          << source_video_device << _NORMAL_CONSOLE_TEXT_
                          << std::endl;
            }
        }

        // Resolve output video device by name if provided
        if (!source_is_framebus && jsonConfig.contains("output_video_device_name") && jsonConfig["output_video_device_name"].is_string())
        {
            const std::string output_name = jsonConfig["output_video_device_name"].get<std::string>();
            const int output_index = de::tracker::CVideo::findVideoDeviceIndex(output_name);
            if (output_index >= 0)
            {
                output_video_device = std::string("/dev/video") + std::to_string(output_index);
                std::cout << _LOG_CONSOLE_BOLD_TEXT << "Using output_video_device_name:"
                          << _INFO_CONSOLE_BOLD_TEXT << output_name << " -> " << output_video_device
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }

        if (!source_is_framebus && output_video_device.empty())
        {
            if (!jsonConfig.contains("output_video_device"))
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                          << "FATAL ERROR: " << _INFO_CONSOLE_TEXT
                          << CConfigFile::getInstance().getFileName()
                          << " does not have field " << _ERROR_CONSOLE_TEXT_
                          << "[output_video_device]" << _NORMAL_CONSOLE_TEXT_
                          << std::endl;

                return false;
            }
            else {
                output_video_device = jsonConfig["output_video_device"].get<std::string>();

                std::cout << _LOG_CONSOLE_BOLD_TEXT
                          << "Using output_video_device:" << _INFO_CONSOLE_BOLD_TEXT
                          << output_video_device << _NORMAL_CONSOLE_TEXT_
                          << std::endl;
            }
        }
#endif
    }

    // a directory model_path is a model package (AN-0199): manifest.json
    // supplies the model file, the class list and the integrity hash
    bool model_package_used = false;

    if (backend_needs_model)
    {
        if (!validateField(jsonConfig, "model_path", nlohmann::json::value_t::string))
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                      << " Missing field or bad string format " << _INFO_CONSOLE_BOLD_TEXT
                      << " model_path " << _NORMAL_CONSOLE_TEXT_ << std::endl;
            exit(1);
        }

        model_path = jsonConfig["model_path"].get<std::string>();

        if (de::perceive::isModelPackageDir(model_path))
        {
            de::perceive::ModelPackage model_package;
            std::string package_err;
            if (!de::perceive::loadModelPackage(model_path, model_package, package_err))
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                          << package_err << std::endl;
                exit(1);
            }
            if (!de::perceive::modelFormatMatchesBackend(model_package.format, backend_name))
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                          << "model package format " << _INFO_CONSOLE_BOLD_TEXT
                          << model_package.format << _NORMAL_CONSOLE_TEXT_
                          << " cannot be loaded by backend " << _INFO_CONSOLE_BOLD_TEXT
                          << backend_name << _NORMAL_CONSOLE_TEXT_ << std::endl;
                exit(1);
            }

            std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "model package: " << _INFO_CONSOLE_TEXT
                      << model_package.name << " v" << model_package.version
                      << " (" << model_package.format << ", sha256 verified, "
                      << model_package.classes.size() << " classes)"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;

            model_path = model_package.model_file;
            m_class_names = model_package.classes;
            model_package_used = true;

            if (jsonConfig.contains("class_names"))
            {
                std::cout << _LOG_CONSOLE_BOLD_TEXT
                          << "model package classes are used; class_names in config is ignored"
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }
        else
        {
            std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "model_path: " << _INFO_CONSOLE_TEXT
                      << model_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }

    if (!model_package_used)
    {
        if (!validateField(jsonConfig, "class_names", nlohmann::json::value_t::array))
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                      << "Missing field or bad array format " << _INFO_CONSOLE_BOLD_TEXT
                      << " class_names " << _NORMAL_CONSOLE_TEXT_ << std::endl;
            exit(1);
        }

        m_class_names.clear();

        for (const auto& element : jsonConfig["class_names"]) {
            if (element.is_string()) {
                m_class_names.push_back(element.get<std::string>());
            } else {
                std::cout << "Warning: Non-string element found in class_names array. Skipping." << std::endl;
            }
        }

        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "class_names: " << _INFO_CONSOLE_TEXT
                  << "loaded " << m_class_names.size() << " classes." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    de::perceive::BackendConfig backend_config;
    backend_config.source_video_device = source_video_device;
    backend_config.output_video_device = output_video_device;
    backend_config.frame_bus_socket = frame_bus_socket;
    backend_config.model_path = model_path;
    backend_config.class_names = m_class_names;
    backend_config.frame_stride = 5;
    backend_config.overlay_frames_between_updates = 5;
    backend_config.de_camera_draw = false;

    // the physical camera the frames come from; defaults to the source
    // device - under source=framebus to the requested channel name
    backend_config.cam_id = source_video_device;
    if (!frame_bus_socket.empty()
        && jsonConfig.contains("frame_bus_channel") && jsonConfig["frame_bus_channel"].is_string())
    {
        backend_config.cam_id = jsonConfig["frame_bus_channel"].get<std::string>();
    }
    if (frame_bus_socket.empty()
        && jsonConfig.contains("source_video_device_name") && jsonConfig["source_video_device_name"].is_string())
    {
        backend_config.cam_id = jsonConfig["source_video_device_name"].get<std::string>();
    }
    if (jsonConfig.contains("cam_id") && jsonConfig["cam_id"].is_string() && !jsonConfig["cam_id"].get<std::string>().empty())
    {
        backend_config.cam_id = jsonConfig["cam_id"].get<std::string>();
    }
    if (backend_config.cam_id.empty())
    {
        backend_config.cam_id = backend_name;
    }
    m_cam_id = backend_config.cam_id;

    // which camera stream this module's overlays belong on (CA-0027):
    // cam_id is config top-level and already stamped on observations, so the
    // whole config object is passed; "" keeps the legacy draw-on-all-cameras
    // behaviour
    m_overlay_target = de::camera::resolveOverlayTarget(jsonConfig);
    if (!m_overlay_target.empty())
    {
        std::cout << _LOG_CONSOLE_BOLD_TEXT
                  << "Overlay target t:" << _INFO_CONSOLE_BOLD_TEXT
                  << m_overlay_target << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    if (jsonConfig.contains("external_ai_feed_port") && jsonConfig["external_ai_feed_port"].is_number_unsigned())
    {
        backend_config.external_ai_feed_port = jsonConfig["external_ai_feed_port"].get<int>();
    }

    // litert (AN-0203): "use_gpu": false forces the CPU (XNNPACK)
    // accelerator - the default requests the GPU delegate with a logged
    // CPU fallback when it fails.
    if (jsonConfig.contains("use_gpu") && jsonConfig["use_gpu"].is_boolean())
    {
        backend_config.use_gpu = jsonConfig["use_gpu"].get<bool>();
    }

    // optional camera geometry/throughput for the perceive capability advert; 0 = unknown
    if (jsonConfig.contains("fps") && jsonConfig["fps"].is_number())
    {
        m_perceive_fps = jsonConfig["fps"].get<double>();
    }
    if (jsonConfig.contains("hfov") && jsonConfig["hfov"].is_number())
    {
        m_perceive_hfov = jsonConfig["hfov"].get<double>();
    }

    if (jsonConfig.contains("advanced_tracking"))
    {
        const Json_de& advanced_tracking = jsonConfig["advanced_tracking"];

        if (advanced_tracking.contains("frame_to_skip_between_track_process"))
        {
            backend_config.frame_stride = advanced_tracking["frame_to_skip_between_track_process"].get<int>();
        }

        if (advanced_tracking.contains("overlay_frames_between_updates"))
        {
            backend_config.overlay_frames_between_updates = advanced_tracking["overlay_frames_between_updates"].get<int>();
        }

        if (advanced_tracking.contains("de_camera_draw"))
        {
            backend_config.de_camera_draw = advanced_tracking["de_camera_draw"].get<bool>();
        }
    }

    de::ai::TrackManagerConfig track_config;
    if (jsonConfig.contains("track") && jsonConfig["track"].is_object())
    {
        const Json_de& track = jsonConfig["track"];
        if (track.contains("confirm_hits") && track["confirm_hits"].is_number_integer()) track_config.confirm_hits = track["confirm_hits"].get<int>();
        if (track.contains("max_misses") && track["max_misses"].is_number_integer())     track_config.max_misses = track["max_misses"].get<int>();
        if (track.contains("iou_min") && track["iou_min"].is_number())                   track_config.iou_min = track["iou_min"].get<double>();
        if (track.contains("min_conf") && track["min_conf"].is_number())                 track_config.min_conf = track["min_conf"].get<double>();
    }
    m_tracking_sink.configure(track_config);

    // MP-0215: the config-file values are the unit default that a
    // perceive.restore returns to after a mission/operator override
    m_track_config = track_config;
    m_default_min_conf = track_config.min_conf;
    m_active_min_conf = track_config.min_conf;

    // AN-0202: the thermal governor (DISC-05 D8). On Android it defaults
    // on and reads the device thermal status; "thermal.enabled" forces
    // it on elsewhere too (with "sim" injecting levels for the bench).
    // The "sim" array feeds one status per poll and holds the last, so a
    // single run can show every step and the recovery.
    m_base_frame_stride = backend_config.frame_stride <= 0 ? 1 : backend_config.frame_stride;
    m_applied_frame_stride = m_base_frame_stride;
#ifdef DE_ANDROID
    m_thermal_enabled = true;
#endif
    int thermal_pause_from = de::perceive::THERMAL_LEVEL_CRITICAL;
    if (jsonConfig.contains("thermal") && jsonConfig["thermal"].is_object())
    {
        const Json_de& thermal = jsonConfig["thermal"];

        if (thermal.contains("enabled") && thermal["enabled"].is_boolean())
        {
            m_thermal_enabled = thermal["enabled"].get<bool>();
        }
        if (thermal.contains("poll_ms") && thermal["poll_ms"].is_number())
        {
            m_thermal_poll_ms = thermal["poll_ms"].get<int>();
        }
        if (thermal.contains("pause_from") && thermal["pause_from"].is_number())
        {
            thermal_pause_from = de::perceive::clampThermalPauseFrom(
                thermal["pause_from"].get<int>());
        }
        if (thermal.contains("sim") && thermal["sim"].is_array())
        {
            for (const Json_de& level : thermal["sim"])
            {
                if (level.is_number())
                {
                    m_thermal_sim_levels.push_back(level.get<int>());
                }
            }
        }
        if (thermal.contains("sim_level") && thermal["sim_level"].is_number_integer())
        {
            m_thermal_sim_levels.push_back(thermal["sim_level"].get<int>());
        }
    }
    if (m_thermal_poll_ms <= 0)
    {
        m_thermal_poll_ms = 5000;
    }
    // DE-0278: the config-file value is the unit default that
    // perceive.restore returns to
    m_config_thermal_enabled = m_thermal_enabled.load();
    m_config_thermal_pause_from = thermal_pause_from;
    m_thermal_pause_from = thermal_pause_from;
    m_thermal_governor.configure(
        {m_base_frame_stride,
         (jsonConfig.contains("thermal") && jsonConfig["thermal"].is_object()
          && jsonConfig["thermal"].contains("cooldown_samples")
          && jsonConfig["thermal"]["cooldown_samples"].is_number_integer())
             ? jsonConfig["thermal"]["cooldown_samples"].get<int>()
             : 3,
         thermal_pause_from});

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "thermal governor: "
              << _INFO_CONSOLE_BOLD_TEXT << (m_thermal_enabled ? "enabled" : "disabled")
              << _LOG_CONSOLE_BOLD_TEXT << " poll_ms=" << _INFO_CONSOLE_BOLD_TEXT << m_thermal_poll_ms
              << _LOG_CONSOLE_BOLD_TEXT << " base frame_stride=" << _INFO_CONSOLE_BOLD_TEXT << m_base_frame_stride
              << _LOG_CONSOLE_BOLD_TEXT << " pause_from=" << _INFO_CONSOLE_BOLD_TEXT << m_thermal_pause_from
              << (m_thermal_sim_levels.empty() ? "" : " (sim levels)")
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "track: confirm_hits=" << _INFO_CONSOLE_BOLD_TEXT << track_config.confirm_hits
              << _LOG_CONSOLE_BOLD_TEXT << " max_misses=" << _INFO_CONSOLE_BOLD_TEXT << track_config.max_misses
              << _LOG_CONSOLE_BOLD_TEXT << " iou_min=" << _INFO_CONSOLE_BOLD_TEXT << track_config.iou_min
              << _LOG_CONSOLE_BOLD_TEXT << " min_conf=" << _INFO_CONSOLE_BOLD_TEXT << track_config.min_conf
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "backend:" << _INFO_CONSOLE_BOLD_TEXT << backend_name
              << _LOG_CONSOLE_BOLD_TEXT << " cam_id:" << _INFO_CONSOLE_BOLD_TEXT << backend_config.cam_id
              << _LOG_CONSOLE_BOLD_TEXT << " de_camera_draw:" << _INFO_CONSOLE_BOLD_TEXT << backend_config.de_camera_draw
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

#ifdef PERCEIVE_BACKEND_ONNX
    if (backend_name == "onnx")
    {
        m_backend = de::perceive::onnx::createOnnxBackend(model_path);
    }
    else
#endif
#ifdef PERCEIVE_BACKEND_LITERT
    if (backend_name == "litert")
    {
        m_backend = &de::perceive::litert::CLitertBackend::getInstance();
    }
    else
#endif
#ifdef PERCEIVE_BACKEND_IMX500_UDP
    if (backend_name == "imx500_udp")
    {
        m_backend = &de::perceive::imx500_udp::CImx500UdpBackend::getInstance();
    }
    else
#endif
#ifdef PERCEIVE_BACKEND_HAILO
    if (backend_name == "hailo")
    {
        m_backend = &de::perceive::hailo::CHailoBackend::getInstance();
    }
    else
#endif
#ifdef PERCEIVE_BACKEND_RKNN
    if (backend_name == "rknn")
    {
        m_backend = &de::perceive::rknn::CRknnBackend::getInstance();
    }
    else
#endif
#ifdef PERCEIVE_BACKEND_SIM
    if (backend_name == "sim")
    {
        // DE-0272 lands the sim backend; the sim binary recognizes the
        // name so a sim config fails here instead of as "unsupported".
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                  << "the sim backend is not available yet" << std::endl;
        return false;
    }
    else
#endif
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Fatal Error: " << _NORMAL_CONSOLE_TEXT_
                  << "unsupported backend " << _INFO_CONSOLE_BOLD_TEXT << backend_name
                  << _NORMAL_CONSOLE_TEXT_ << " (supported: " << supported_backends << ")" << std::endl;
        return false;
    }

    if (m_backend == nullptr || !m_backend->init(backend_config, &m_tracking_sink))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize perceive backend"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    m_exit_thread = false;
    m_threadDetectorID = std::thread {[this](){ m_backend->run(); }};

    // DE-0278: the poll thread always runs - the enable flag gates the
    // governing, so a runtime perceive.configure thermal_enabled toggle
    // applies without a restart
    m_thermal_thread_exit = false;
    m_thermal_thread = std::thread {[this](){ thermalGovernorThread(); }};

    // GL-0494: optional start-up class list - empty or missing = every
    // class; a label the model does not know is skipped, not fatal
    if (jsonConfig.contains("auto_enable_classes"))
    {
        std::vector<std::string> skipped;
        de::perceive::perceiveDefaultClasses(jsonConfig["auto_enable_classes"], m_class_names,
                                             m_default_class_indices, m_default_classes, skipped);
        for (const std::string& name : skipped)
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "auto_enable_classes: "
                      << _INFO_CONSOLE_TEXT << "unknown class '" << name << "' skipped"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }

    // Optionally auto-enable detection on startup; a saved runtime state wins over it
    m_default_detecting = validateField(jsonConfig, "auto_enable_detection", nlohmann::json::value_t::boolean)
        && jsonConfig["auto_enable_detection"].get<bool>() == true;

    Json_de startup_class_indices = m_default_class_indices;
    std::vector<std::string> startup_classes = m_default_classes;
    bool startup_detecting = m_default_detecting;

    de::perceive::PerceiveSavedState saved_state;
    const bool has_saved_state = readPerceiveSavedState(saved_state);
    if (has_saved_state)
    {
        startup_detecting = saved_state.detecting;
        startup_classes = saved_state.classes;
        startup_class_indices = saved_state.indices;
    }

    {
        std::lock_guard<std::mutex> lock(m_perceive_config_mutex);
        if (startup_detecting)
        {
            setDetectingLocked(true, startup_class_indices);
        }
        m_active_classes = startup_classes;
        m_active_class_indices = startup_class_indices;
    }

    if (has_saved_state)
    {
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "saved perceive state: "
                  << _INFO_CONSOLE_TEXT << (startup_detecting ? "detecting" : "not detecting")
                  << " classes "
                  << (startup_classes.empty() ? std::string("every class")
                                              : Json_de(startup_classes).dump())
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    else if (m_default_detecting)
    {
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "auto_enable_detection: "
                  << _INFO_CONSOLE_TEXT
                  << (m_default_classes.empty() ? std::string("every class")
                                                : Json_de(m_default_classes).dump())
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    return true;
}

bool CPerceive_Main::uninit()
{
    // stop the governor first so a late step edge cannot call into a
    // backend that is already being stopped
    m_thermal_thread_exit = true;
    if (m_thermal_thread.joinable())
    {
        m_thermal_thread.join();
    }

    if (m_backend != nullptr)
    {
        m_backend->stop();
    }

    if (m_threadDetectorID.joinable())
    {
        m_threadDetectorID.join();
    }

    m_exit_thread = true;
    return true;
}

void CPerceive_Main::onObservations(const de::ai::ObservationFrame& frame)
{
    m_facade.sendObservations(std::string(""), frame);
}

void CPerceive_Main::onDetectionStatus(const int& status)
{
    m_ai_tracker_status = status;

    m_facade.sendTrackingTargetStatus(
        std::string(""),
        status
    );

    #ifdef DDEBUG
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "onDetectionStatus:" << _LOG_CONSOLE_BOLD_TEXT
              << std::to_string(status) << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}

/**
 * Called by the backend when de_camera_draw is enabled and the detection
 * set is updated. overlay_detections is an array of {x,y,w,h normalized
 * [0..1], label} forwarded to de_camera's overlay.
 */
void CPerceive_Main::onOverlayDetections(const Json_de overlay_detections)
{
    m_facade.sendCameraOverlayDetections(
        std::string(""),
        overlay_detections
    );
}

/**
 * Called by the backend when the detection overlay shapes should be
 * removed from de_camera (detections lost, paused, stopped, or draw mode
 * disabled).
 */
void CPerceive_Main::onOverlayRemove()
{
    m_facade.sendCameraOverlayRemove(
        std::string("")
    );
}

/**
 * MP-0215: the single place that turns detection on/off. Caller holds
 * m_perceive_config_mutex, so the backend state, the tracker status and
 * the published detecting flag never disagree. The backend's
 * detect()/pause() report the status transition through
 * onDetectionStatus.
 */
void CPerceive_Main::setDetectingLocked(const bool detecting, const Json_de& indices)
{
    if (detecting)
    {
        m_ai_tracker_status = TrackingTarget_STATUS_AI_Recognition_ENABLED;
        m_backend->loadAllowedClassIndices(indices);
        m_backend->detect();
        if (m_thermal_paused)
        {
            // a configure/restore while the governor holds detection
            // keeps the hold - the thermal step, not the command,
            // releases it
            m_backend->pause();
        }
    }
    else
    {
        m_backend->pause();
        m_tracking_sink.reset();
        m_ai_tracker_status = TrackingTarget_STATUS_AI_Recognition_DISABLED;
    }

    m_detecting = detecting;
}

bool CPerceive_Main::readPerceiveSavedState(de::perceive::PerceiveSavedState& state)
{
    de::CLocalConfigFile& local_config_file = de::CLocalConfigFile::getInstance();
    const Json_de& local_config = local_config_file.GetConfigJSON();
    if (!local_config.contains("perceive_detecting")) return false;

    if (!local_config["perceive_detecting"].is_number_integer()
        || !local_config.contains("perceive_classes")
        || !local_config["perceive_classes"].is_string())
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "saved perceive state ignored: "
                  << _INFO_CONSOLE_TEXT << "bad local field types"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    const unsigned int detecting_value = local_config["perceive_detecting"].get<unsigned int>();
    if (!de::perceive::perceiveDecodeSavedState(
            local_config["perceive_classes"].get<std::string>(),
            detecting_value,
            m_class_names,
            state))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "saved perceive state ignored: "
                  << _INFO_CONSOLE_TEXT << "bad encoded class list"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    for (const std::string& name : state.skipped)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "saved perceive state: "
                  << _INFO_CONSOLE_TEXT << "unknown class '" << name << "' skipped"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    return true;
}

void CPerceive_Main::savePerceiveStateLocked()
{
    unsigned int detecting_value = 0;
    const std::string encoded_classes = de::perceive::perceiveEncodeSavedState(
        m_detecting, m_active_classes, detecting_value);

    de::CLocalConfigFile& local_config_file = de::CLocalConfigFile::getInstance();
    local_config_file.addStringField("perceive_classes", encoded_classes.c_str());
    local_config_file.addNumericField("perceive_detecting", static_cast<u_int32_t>(detecting_value));
    local_config_file.apply();
}

void CPerceive_Main::clearPerceiveSavedState()
{
    de::CLocalConfigFile& local_config_file = de::CLocalConfigFile::getInstance();
    const Json_de& local_config = local_config_file.GetConfigJSON();
    const bool had_saved_state = local_config.contains("perceive_detecting")
        || local_config.contains("perceive_classes");
    if (!had_saved_state) return;

    local_config_file.removeFieldByName("perceive_classes");
    local_config_file.removeFieldByName("perceive_detecting");
    local_config_file.apply();
}

/**
 * MP-0215: apply a perceive.configure payload. `classes` is the wire
 * label array (already schema-validated on the invoke path, raw on the
 * event path): without an explicit detecting value an empty list pauses
 * reporting — "perceive nothing" — while a non-empty list restricts the
 * backend filter and runs detection. An explicit detecting value decides
 * the running state instead and leaves the selection unchanged when no
 * classes are given. min_conf is applied to the track gate only when
 * present and must lie in [0,1]. It gates the track stage, hence the 6546
 * observations; it is not pushed into the backend, whose own fixed
 * detection floor (confidenceFloor()) still drops lower scores first,
 * and the display-only de_camera overlay is not gated by it.
 * Serializes against the event path and the live-state read on
 * m_perceive_config_mutex; the backend filter update itself is guarded
 * inside each backend (the bus thread writes while inference reads).
 */
bool CPerceive_Main::applyPerceiveOverride(const bool has_classes, const Json_de& classes,
                                           const bool has_min_conf, const double min_conf,
                                           const bool has_detecting, const bool detecting,
                                           std::string& err)
{
    Json_de indices;
    if (has_classes
        && !de::perceive::perceiveLabelsToIndices(classes, m_class_names, indices, err))
    {
        return false;
    }

    if (has_min_conf && !de::perceive::perceiveMinConfValid(min_conf))
    {
        err = "min_conf " + std::to_string(min_conf) + " out of range [0,1]";
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(m_perceive_config_mutex);

        if (m_backend == nullptr)
        {
            err = "backend not ready";
            return false;
        }

        if (has_min_conf)
        {
            m_track_config.min_conf = min_conf;
            m_tracking_sink.configure(m_track_config);
            m_active_min_conf = min_conf;

            const double backend_floor = m_backend->confidenceFloor();
            if (min_conf < backend_floor)
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "perceive.configure: "
                          << _INFO_CONSOLE_TEXT << "min_conf " << min_conf
                          << " is below the " << m_backend_name << " backend floor " << backend_floor
                          << " - detections under " << backend_floor << " are never reported"
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }

        const std::vector<std::string> new_active_classes = has_classes
            ? classes.get<std::vector<std::string>>()
            : m_active_classes;
        const Json_de new_class_indices = has_classes ? indices : m_active_class_indices;
        bool new_detecting = m_detecting;
        if (has_detecting)
        {
            new_detecting = detecting;
        }
        else if (has_classes)
        {
            new_detecting = !indices.empty();
        }

        setDetectingLocked(new_detecting, new_class_indices);
        m_active_classes = new_active_classes;
        m_active_class_indices = new_class_indices;
        savePerceiveStateLocked();
    }

    publishPerceiveState();
    return true;
}

/**
 * MP-0215: perceive.restore — return to the unit default captured at
 * init: every advertised class, the config-file confidence gate and the
 * startup detecting state.
 */
void CPerceive_Main::restorePerceiveDefault()
{
    {
        std::lock_guard<std::mutex> lock(m_perceive_config_mutex);

        if (m_backend == nullptr) return;

        m_track_config.min_conf = m_default_min_conf;
        m_tracking_sink.configure(m_track_config);
        m_backend->loadAllowedClassIndices(Json_de::array());

        // GL-0494: back to the auto_enable_classes default
        setDetectingLocked(m_default_detecting, m_default_class_indices);
        // DE-0278/GL-0495: the thermal governor returns to its config-file state
        setThermalPauseFromLocked(m_config_thermal_pause_from);
        setThermalEnabledLocked(m_config_thermal_enabled);
        m_active_classes = m_default_classes;
        m_active_class_indices = m_default_class_indices;
        m_active_min_conf = m_default_min_conf;
        clearPerceiveSavedState();
    }

    publishPerceiveState();
}

/**
 * The applied record, returned as the CAPABILITY_RESULT data of
 * configure/restore.
 */
Json_de CPerceive_Main::perceiveLiveRecord() const
{
    std::lock_guard<std::mutex> lock(m_perceive_config_mutex);

    return Json_de::object(
        {{"cam_id", m_cam_id},
         {"detecting", m_detecting},
         {"classes", m_active_classes},
         {"min_conf", m_active_min_conf},
         {"frame_stride", m_applied_frame_stride},
         {"thermal_enabled", m_thermal_enabled.load()},
         {"thermal_pause_from", m_thermal_pause_from},
         {"thermal_paused", m_thermal_paused},
         {"thermal_status", m_thermal_status.load()}});
}

/**
 * MP-0215: CAPABILITY_INVOKE handler (worker thread). Params arrive
 * already validated against the advert with defaults filled.
 */
Json_de CPerceive_Main::onCapabilityInvoke(const std::string& id, const std::string& ns,
                                           const std::string& act, const Json_de& params,
                                           std::string& err)
{
    UNUSED(id);

    // a cam pin naming another camera is a routing error - the resolved
    // namespace should have filtered it before the invoke reached us
    if (params.contains("cam") && params["cam"].is_string()
        && !params["cam"].get<std::string>().empty()
        && params["cam"].get<std::string>() != m_cam_id)
    {
        err = "cam '" + params["cam"].get<std::string>() +
              "' is not this perceiver (" + m_cam_id + ")";
        return Json_de::object();
    }

    if (act == "configure")
    {
        // DE-0278/GL-0495: thermal fields tune the governor; a thermal-only
        // configure leaves the class/stride record alone
        const bool has_classes = params.contains("classes") && params["classes"].is_array();
        const bool has_detecting = params.contains("detecting") && params["detecting"].is_boolean();
        const bool has_thermal_enabled = params.contains("thermal_enabled")
            && params["thermal_enabled"].is_boolean();
        const bool has_thermal_pause_from = params.contains("thermal_pause_from")
            && params["thermal_pause_from"].is_number();
        if (!has_classes && !has_detecting && !has_thermal_enabled && !has_thermal_pause_from)
        {
            err = "perceive.configure needs a classes array, detecting and/or a thermal field";
            return Json_de::object();
        }

        if ((has_classes || has_detecting)
            && !applyPerceiveOverride(has_classes,
                                      has_classes ? params["classes"] : Json_de::array(),
                                      params.contains("min_conf") && params["min_conf"].is_number(),
                                      params.value("min_conf", 0.0),
                                      has_detecting,
                                      has_detecting && params["detecting"].get<bool>(),
                                      err))
        {
            return Json_de::object();
        }

        if (has_thermal_enabled)
        {
            setThermalEnabled(params["thermal_enabled"].get<bool>());
        }
        if (has_thermal_pause_from)
        {
            setThermalPauseFrom(params["thermal_pause_from"].get<int>());
        }
        return perceiveLiveRecord();
    }

    if (act == "restore")
    {
        restorePerceiveDefault();
        return perceiveLiveRecord();
    }

    err = "unknown action " + ns + "." + act;
    return Json_de::object();
}

/**
 * MP-0215: consume a Sync_EventFire {d:"perceive.<verb>", ed?, n?} — the
 * operator panel's 1086 fire forwarded by de_comm to this namespace's
 * owner. The bare "perceive" namespace and this perceiver's own
 * perceive_<cam_id> both address us; every other name (facts, another
 * member's namespace, unknown verbs) is ignored. Runs on the receive
 * thread — quick paths only.
 */
void CPerceive_Main::onEventCommand(const Json_de& cmd)
{
    if (!cmd.contains("d") || !cmd["d"].is_string()) return;

    const std::string d = cmd["d"].get<std::string>();
    const std::string::size_type dot = d.find('.');
    if (dot == std::string::npos) return;

    const std::string ns = d.substr(0, dot);
    const std::string verb = d.substr(dot + 1);
    if (ns != "perceive" && ns != de::perceive::perceiveNamespace(m_cam_id)) return;
    if (verb != "configure" && verb != "restore") return;

    // nonce dedupe: drop re-deliveries of the same fire
    if (cmd.contains("n") && cmd["n"].is_string())
    {
        const std::string nonce = cmd["n"].get<std::string>();
        if (m_inbound_nonces.seen(nonce)) return;
        m_inbound_nonces.add(nonce);
    }

    Json_de payload = Json_de::object();
    if (cmd.contains("ed") && cmd["ed"].is_object()) payload = cmd["ed"];
    else if (cmd.contains("m") && cmd["m"].is_object()) payload = cmd["m"];

    if (payload.contains("cam") && payload["cam"].is_string()
        && !payload["cam"].get<std::string>().empty()
        && payload["cam"].get<std::string>() != m_cam_id)
    {
        return;
    }

    if (verb == "restore")
    {
        restorePerceiveDefault();
        return;
    }

    const bool has_classes = payload.contains("classes") && payload["classes"].is_array();
    const bool has_detecting = payload.contains("detecting") && payload["detecting"].is_boolean();
    const bool has_thermal_enabled = payload.contains("thermal_enabled")
        && payload["thermal_enabled"].is_boolean();
    const bool has_thermal_pause_from = payload.contains("thermal_pause_from")
        && payload["thermal_pause_from"].is_number();

    if (!has_classes && !has_detecting && !has_thermal_enabled && !has_thermal_pause_from)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "perceive.configure event ignored: "
                  << "payload has no classes array, detecting or thermal field"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return;
    }

    // DE-0278/GL-0495: the governor fields apply on their own - a thermal-only
    // configure leaves the class/stride record alone
    if (has_thermal_enabled)
    {
        setThermalEnabled(payload["thermal_enabled"].get<bool>());
    }
    if (has_thermal_pause_from)
    {
        setThermalPauseFrom(payload["thermal_pause_from"].get<int>());
    }
    if (!has_classes && !has_detecting) return;

    const bool has_min_conf = payload.contains("min_conf") && payload["min_conf"].is_number();
    std::string err;
    if (!applyPerceiveOverride(has_classes,
                               has_classes ? payload["classes"] : Json_de::array(),
                               has_min_conf,
                               has_min_conf ? payload["min_conf"].get<double>() : 0.0,
                               has_detecting,
                               has_detecting && payload["detecting"].get<bool>(),
                               err))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "perceive.configure event rejected: "
                  << _INFO_CONSOLE_TEXT << err << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}

/**
 * Registers the "perceive" capability advert {cam_id, backend, classes[],
 * fps, hfov, detecting, active_classes[], min_conf} plus the
 * configure/restore actions (MP-0215) — the de.cap/1 replacement for the
 * dropped 1077 class list — and publishes the same record as live state.
 * Called from initDEModule after defineModule, before registration, so
 * the advert hash rides the ID.
 */
void CPerceive_Main::setupCapabilities()
{
    const Json_de advert = de::perceive::buildPerceiveAdvert(
        "de_perceive",
        version_string,
        m_backend_name,
        m_cam_id,
        m_class_names,
        m_perceive_fps,
        m_perceive_hfov,
        m_default_detecting,
        m_default_min_conf,
        m_base_frame_stride,
        m_thermal_enabled.load(),
        m_thermal_pause_from);

    if (!m_facade.setCapabilities({advert.dump()}))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                  << "capability advert rejected for ns "
                  << de::perceive::perceiveNamespace(m_cam_id)
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return;
    }

    m_facade.onInvoke([this](const std::string& id, const std::string& ns,
                             const std::string& act, const Json_de& params,
                             std::string& err) -> Json_de
    {
        return onCapabilityInvoke(id, ns, act, params, err);
    });

    publishPerceiveState();
}

void CPerceive_Main::publishPerceiveState()
{
    std::vector<std::string> active_classes;
    double active_min_conf;
    bool detecting;
    int applied_frame_stride;
    int thermal_pause_from;
    bool thermal_paused;
    {
        std::lock_guard<std::mutex> lock(m_perceive_config_mutex);
        active_classes = m_active_classes;
        active_min_conf = m_active_min_conf;
        detecting = m_detecting;
        applied_frame_stride = m_applied_frame_stride;
        thermal_pause_from = m_thermal_pause_from;
        thermal_paused = m_thermal_paused;
    }

    m_facade.publishState(
        de::perceive::perceiveNamespace(m_cam_id),
        de::perceive::perceiveStatePayload(
            m_cam_id,
            m_backend_name,
            m_class_names,
            m_perceive_fps,
            m_perceive_hfov,
            detecting,
            active_classes,
            active_min_conf,
            applied_frame_stride,
            m_thermal_status.load(),
            m_thermal_enabled.load(),
            thermal_paused,
            thermal_pause_from),
        true);
}

/**
 * AN-0202: the governor poll loop. Sleeps one poll interval first so
 * module init and the Java-side thermal_feed writer settle, then feeds
 * one status sample per interval; an edge applies the step through
 * applyThermalStep. A source that produces nothing holds the step.
 * DE-0278: the loop samples even while the governor is disabled so the
 * published state still shows the device level; m_thermal_kick wakes
 * the sleep early (a runtime re-enable samples at once).
 */
void CPerceive_Main::thermalGovernorThread()
{
    while (!m_thermal_thread_exit)
    {
        for (int elapsed_ms = 0;
             elapsed_ms < m_thermal_poll_ms && !m_thermal_thread_exit
                                          && !m_thermal_kick.load();
             elapsed_ms += 50)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        m_thermal_kick = false;
        if (m_thermal_thread_exit) break;

        const int status = de::perceive::sampleThermalStatus(
            m_thermal_sim_levels, m_thermal_sim_index);
        if (status < 0) continue;

        // a level change republishes even without a step edge so the
        // webclient sees the live thermal state (DE-0278)
        const bool level_changed = (status != m_thermal_status.load());
        m_thermal_status = status;

        if (m_thermal_enabled.load())
        {
            if (m_thermal_reset_pending.exchange(false))
            {
                // re-enabled after a runtime disable: start from NORMAL;
                // a still-hot unit re-escalates on this sample
                m_thermal_governor.reset();
            }

            const de::perceive::CThermalGovernor::Decision decision =
                m_thermal_governor.update(status);
            if (decision.edge)
            {
                applyThermalStep(status, decision);
                continue;
            }
        }

        if (level_changed)
        {
            publishPerceiveState();
        }
    }
}

/**
 * Apply one thermal step edge: the new frame_stride goes to the backend,
 * a CRITICAL step holds detection (releasing resumes it when the
 * operator still wants it), the perceive_<cam_id>.degraded fact fires
 * once and the live state republishes the applied stride.
 */
void CPerceive_Main::applyThermalStep(const int status,
                                      const de::perceive::CThermalGovernor::Decision& decision)
{
    {
        std::lock_guard<std::mutex> lock(m_perceive_config_mutex);

        if (!m_thermal_enabled.load())
        {
            // disabled between the sample and this edge - the toggle,
            // not the governor, owns the stride now
            return;
        }

        m_applied_frame_stride = decision.stride;
        const bool was_thermal_paused = m_thermal_paused;
        m_thermal_paused = decision.pause;

        if (m_backend != nullptr)
        {
            m_backend->setFrameStride(decision.stride);

            if (m_detecting)
            {
                if (decision.pause && !was_thermal_paused)
                {
                    m_backend->pause();
                }
                else if (!decision.pause && was_thermal_paused)
                {
                    m_backend->detect();
                }
            }
        }
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "thermal: "
              << _INFO_CONSOLE_BOLD_TEXT << de::perceive::thermalStatusName(status)
              << " (" << status << ")"
              << _LOG_CONSOLE_BOLD_TEXT << " -> step " << _INFO_CONSOLE_BOLD_TEXT << decision.step
              << _LOG_CONSOLE_BOLD_TEXT << " frame_stride=" << _INFO_CONSOLE_BOLD_TEXT << decision.stride
              << _LOG_CONSOLE_BOLD_TEXT << " paused=" << _INFO_CONSOLE_BOLD_TEXT
              << (decision.pause ? "true" : "false")
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    m_facade.fireEvent(
        de::perceive::perceiveNamespace(m_cam_id),
        "degraded",
        de::perceive::thermalDegradedPayload(status, decision.stride, decision.pause));

    publishPerceiveState();
}

/**
 * DE-0278: the runtime thermal.enabled toggle. Caller holds
 * m_perceive_config_mutex. Off releases the governor's hold now - the
 * base stride returns and detection resumes when the operator still
 * wants it - and flags the poll thread to reset the governor (the poll
 * thread is the governor's single writer), so a re-enable starts from
 * NORMAL instead of jumping back to the pre-disable step. The sampling
 * keeps running so the published state still shows the device level.
 */
void CPerceive_Main::setThermalEnabledLocked(const bool enabled)
{
    m_thermal_enabled = enabled;
    if (!enabled)
    {
        m_thermal_reset_pending = true;
        m_thermal_paused = false;
        m_applied_frame_stride = m_base_frame_stride;

        if (m_backend != nullptr)
        {
            m_backend->setFrameStride(m_base_frame_stride);
            if (m_detecting)
            {
                m_backend->detect();    // release the governor's hold
            }
        }
    }
    else
    {
        // sample now, not at the next poll boundary
        m_thermal_kick = true;
    }
}

void CPerceive_Main::setThermalPauseFromLocked(const int pause_from)
{
    m_thermal_pause_from = de::perceive::clampThermalPauseFrom(pause_from);
    m_thermal_governor.setPauseFrom(m_thermal_pause_from);

    // sample now, not at the next poll boundary; the next update uses
    // the new threshold
    m_thermal_kick = true;
}

void CPerceive_Main::setThermalPauseFrom(const int pause_from)
{
    const int applied_pause_from = de::perceive::clampThermalPauseFrom(pause_from);
    {
        std::lock_guard<std::mutex> lock(m_perceive_config_mutex);
        setThermalPauseFromLocked(applied_pause_from);
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "thermal pause_from="
              << _INFO_CONSOLE_BOLD_TEXT << applied_pause_from
              << _LOG_CONSOLE_BOLD_TEXT << " by perceive.configure"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    publishPerceiveState();
}

void CPerceive_Main::setThermalEnabled(const bool enabled)
{
    {
        std::lock_guard<std::mutex> lock(m_perceive_config_mutex);
        setThermalEnabledLocked(enabled);
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "thermal governor "
              << _INFO_CONSOLE_BOLD_TEXT << (enabled ? "enabled" : "disabled")
              << _LOG_CONSOLE_BOLD_TEXT << " by perceive.configure"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    publishPerceiveState();
}
