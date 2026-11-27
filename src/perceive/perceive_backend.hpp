#ifndef PERCEIVE_BACKEND_H
#define PERCEIVE_BACKEND_H

/**
 * @brief Perceiver backend contract: OBSERVATIONS OUT.
 *
 * A backend turns whatever its sensor provides (V4L2 frames through an
 * inference engine, UDP detections from an AI camera, thermal frames ...)
 * into de::ai::ObservationFrame messages (helpers/obs.hpp) and hands them
 * to an IObservationSink. How the data is captured is a private detail of
 * the backend: nothing in this header exposes an image type, so a backend
 * that never sees a video frame fits the same contract.
 *
 * A backend is stateless per frame: it reports every detection it makes,
 * it does not pick a best one and it does not smooth over time (that is
 * the track layer's job).
 */

#include <string>
#include <vector>

#include "../de_common/de_libs/obs.hpp"
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace perceive
{

class IObservationSink
{
public:
    virtual ~IObservationSink() = default;

    // one call per processed frame; an empty frame means "nothing seen"
    virtual void onObservations(const de::ai::ObservationFrame& frame) = 0;

    // TrackingTarget_STATUS_AI_Recognition_* transitions
    virtual void onDetectionStatus(const int& status) = 0;

    // display only: [{x,y,w,h normalized top-left [0..1], label}] for de_camera's overlay
    virtual void onOverlayDetections(const Json_de overlay_detections) = 0;
    virtual void onOverlayRemove() = 0;
};

struct BackendConfig
{
    std::string cam_id;                         // stamped on every observation frame
    std::string source_video_device;            // backends that read V4L2 frames
    std::string output_video_device;
    // Unix socket the frames arrive on instead of V4L2. On Android: the
    // frame-bus producer socket (the v4l2loopback replacement, DISC-05
    // D2). On Linux (CA-0066): a de_capture channel socket, set by
    // source=framebus - empty means the V4L2 path. Replaces the
    // source/output devices either way.
    std::string frame_bus_socket;
    std::string model_path;
    std::vector<std::string> class_names;       // index -> label
    int frame_stride = 1;                       // process every Nth captured frame
    int overlay_frames_between_updates = 5;     // de_camera overlay refresh cadence
    bool de_camera_draw = false;
    int external_ai_feed_port = 12347;          // imx500_udp: UDP port carrying detection packets
    bool use_gpu = true;                        // litert: request the GPU accelerator (falls back to CPU)
};

class IPerceiveBackend
{
public:
    virtual ~IPerceiveBackend() = default;

    virtual std::string name() const = 0;
    virtual bool init(const BackendConfig& config, IObservationSink* sink) = 0;
    virtual bool uninit() = 0;

    // blocking capture/inference loop; returns after stop()
    virtual int run() = 0;
    virtual void stop() = 0;

    // detection on/off (perceive.configure / perceive.restore)
    virtual void detect() = 0;
    virtual void pause() = 0;

    // empty selection = every class
    virtual void loadAllowedClassIndices(const Json_de& json_array) = 0;

    // AN-0202: the thermal governor adjusts the captured-frame skip at
    // run time. Backends that read frames store it atomically (the
    // governor thread writes while the capture loop reads); backends
    // with no frames to stride keep the no-op.
    virtual void setFrameStride(const int frame_stride) { }

    // the backend's own fixed score threshold: detections below it are
    // dropped before the track stage, so a perceive min_conf under it has
    // no extra effect. 0 = no backend-side threshold (e.g. imx500_udp,
    // where the camera applies its own).
    virtual double confidenceFloor() const { return 0.0; }
};

}
}

#endif
