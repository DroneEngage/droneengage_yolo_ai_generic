#ifndef STABILITY_DETECTOR_H
#define STABILITY_DETECTOR_H

#include <map>
#include <set>
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include "../helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de {
namespace yolo_generic {

class CStabilityDetector {
public:
    struct DetectionCandidate {
        std::string class_name;
        int class_id;
        float sum_confidence;
        int consecutive_frames;
        cv::Rect last_bbox;
        int frames_since_last_seen;
        float stability_score;
    };

    struct HeatMapCell {
        float heat_value = 0.0f;
        int frame_count = 0;
        cv::Point2f last_position;
    };

public:
    CStabilityDetector() {
        // Initialize heat grid
        m_heat_grid.resize(m_heat_grid_size);
        for (int i = 0; i < m_heat_grid_size; i++) {
            m_heat_grid[i].resize(m_heat_grid_size);
        }
    }

public:
    // Configuration methods
    void setFrameDimensions(int width, int height);
    void setStabilityWindow(int window);
    void setAdvancedTrackingParameters(int frames_to_skip_between_messages, int frame_to_skip_between_track_process);
    void loadAllowedClassIndices(const Json_de& json_array);
    
    // Main detection methods
    void updateDetectionCandidates(const std::vector<Json_de>& detections);
    Json_de getBestStableCandidate() const;
    void cleanupOldCandidates();
    
    // Heat map methods
    void initializeHeatMap(int frame_width, int frame_height);
    void updateHeatMap(const std::vector<Json_de>& detections);
    float calculatePositionScore(const cv::Rect& bbox) const;

private:
    // Detection candidates storage
    std::map<int, DetectionCandidate> m_detection_candidates;
    std::set<int> m_allowed_class_indices;
    
    // Configuration parameters
    int m_stability_window = 5;
    float m_position_tolerance = 50.0f;
    int m_max_frames_without_detection = 30;
    int m_frames_to_skip_between_messages = 15;
    int m_frame_to_skip_between_track_process = 5;
    
    // Frame dimensions for coordinate normalization
    int m_frame_width = 640;
    int m_frame_height = 480;

    // Heat map components
    cv::Mat m_heat_map;
    std::vector<std::vector<HeatMapCell>> m_heat_grid;
    int m_heat_grid_size = 20;  // 20x20 grid
    float m_center_preference_weight = 0.3f;  // Weight for center preference
    float m_heat_decay_rate = 0.95f;  // Heat decay per frame
    cv::Rect m_center_region;  // Define center region
};

} // namespace yolo_generic
} // namespace de

#endif // STABILITY_DETECTOR_H