#ifndef PERCEIVE_TRACKING_SINK_H
#define PERCEIVE_TRACKING_SINK_H

/**
 * @brief The track stage of de_perceive: sits between every backend and the
 * message bus. A backend reports everything it sees each frame; this sink
 * runs the track manager (de_common helpers/track_manager.hpp) so what goes
 * downstream is only confirmed observations that carry a stable "trk".
 * This is the single temporal filter of the module.
 */

#include <mutex>

#include "perceive_backend.hpp"
#include "../de_common/helpers/track_manager.hpp"

namespace de
{
namespace perceive
{

class CTrackingSink : public IObservationSink
{
public:
    explicit CTrackingSink(IObservationSink* downstream) : m_downstream(downstream) {}

    void configure(const de::ai::TrackManagerConfig& config)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_tracker.setConfig(config);
    }

    // detection paused or restarted: forget the tracks (ids keep counting up)
    void reset()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_tracker.reset();
    }

    void onObservations(const de::ai::ObservationFrame& frame) override
    {
        de::ai::ObservationFrame tracked;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            tracked = m_tracker.update(frame);
        }
        m_downstream->onObservations(tracked);
    }

    void onDetectionStatus(const int& status) override { m_downstream->onDetectionStatus(status); }
    void onOverlayDetections(const Json_de overlay_detections) override { m_downstream->onOverlayDetections(overlay_detections); }
    void onOverlayRemove() override { m_downstream->onOverlayRemove(); }

private:
    IObservationSink* m_downstream;
    std::mutex m_mutex;
    de::ai::TrackManager m_tracker;
};

}
}

#endif
