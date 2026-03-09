#include "stability_detector.hpp"
#include <algorithm>

using namespace de::yolo_generic;

void CStabilityDetector::setFrameDimensions(int width, int height)
{
    m_frame_width = width;
    m_frame_height = height;
}

void CStabilityDetector::setStabilityWindow(int window)
{
    m_stability_window = window;
}

void CStabilityDetector::setAdvancedTrackingParameters(int frames_to_skip_between_messages, int frame_to_skip_between_track_process)
{
    m_frames_to_skip_between_messages = frames_to_skip_between_messages;
    m_frame_to_skip_between_track_process = frame_to_skip_between_track_process;
    m_max_frames_without_detection = m_frames_to_skip_between_messages * 2;
    m_stability_window = std::max(5, m_frames_to_skip_between_messages / 10);
}

void CStabilityDetector::loadAllowedClassIndices(const Json_de& json_array)
{
    m_allowed_class_indices.clear();
    for (const auto& element : json_array) {
        if (element.is_number_integer()) {
            m_allowed_class_indices.insert(element.get<int>());
        }
    }
}

void CStabilityDetector::updateDetectionCandidates(const std::vector<Json_de>& detections)
{
    std::set<int> seen_classes;
    
    // Update heat map with current detections
    updateHeatMap(detections);
    
    for (const auto& detection : detections) {
        if (!detection.contains("class_id") || !detection.contains("confidence")) continue;
        
        int class_id = detection["class_id"].get<int>();
        float confidence = detection["confidence"].get<float>();
        
        // Skip if not in allowed classes (if filter is set)
        if (!m_allowed_class_indices.empty() && (m_allowed_class_indices.count(class_id) == 0)) continue;
        
        seen_classes.insert(class_id);
        
        // Extract bounding box coordinates
        cv::Rect bbox;
        if (detection.contains("x") && detection.contains("y") && 
            detection.contains("w") && detection.contains("h")) {
            float nx = detection["x"].get<float>();
            float ny = detection["y"].get<float>();
            float nw = detection["w"].get<float>();
            float nh = detection["h"].get<float>();

            bbox.x = static_cast<int>(nx * static_cast<float>(m_frame_width));
            bbox.y = static_cast<int>(ny * static_cast<float>(m_frame_height));
            bbox.width = static_cast<int>(nw * static_cast<float>(m_frame_width));
            bbox.height = static_cast<int>(nh * static_cast<float>(m_frame_height));
        }
        
        // Update or create detection candidate
        auto it = m_detection_candidates.find(class_id);
        if (it != m_detection_candidates.end()) {
            // Update existing candidate
            DetectionCandidate& candidate = it->second;
            
            // Check if this detection is close to the previous one
            if (bbox.width > 0 && bbox.height > 0) {
                float distance = std::sqrt(
                    std::pow(candidate.last_bbox.x - bbox.x, 2) + 
                    std::pow(candidate.last_bbox.y - bbox.y, 2)
                );
                
                if (distance <= m_position_tolerance) {
                    candidate.consecutive_frames++;
                    candidate.sum_confidence += confidence;
                    candidate.frames_since_last_seen = 0;
                    candidate.last_bbox = bbox;
                    
                    float avg_confidence = candidate.sum_confidence / candidate.consecutive_frames;
                    float stability_factor = std::min(1.0f, candidate.consecutive_frames / (float)m_stability_window);
                    
                    // Calculate position score using heat map
                    float position_score = 0.0f;
                    if (bbox.width > 0 && bbox.height > 0) {
                        position_score = calculatePositionScore(bbox);
                    }
                    
                    // Updated stability score: 40% stability, 30% avg confidence, 30% position
                    candidate.stability_score = stability_factor * 0.4f + avg_confidence * 0.3f + position_score * 0.3f;
                } else {
                    candidate.consecutive_frames = 1;
                    candidate.sum_confidence = confidence;
                    candidate.frames_since_last_seen = 0;
                    candidate.last_bbox = bbox;
                    
                    // For new positions, include position score
                    float position_score = 0.0f;
                    if (bbox.width > 0 && bbox.height > 0) {
                        position_score = calculatePositionScore(bbox);
                    }
                    
                    candidate.stability_score = confidence * 0.3f + position_score * 0.3f;
                }
            } else {
                candidate.consecutive_frames = 1;
                candidate.sum_confidence = confidence;
                candidate.frames_since_last_seen = 0;
                candidate.last_bbox = bbox;
                candidate.stability_score = confidence * 0.3f;
            }
        } else {
            // Create new candidate
            DetectionCandidate new_candidate;
            new_candidate.class_id = class_id;
            new_candidate.class_name = detection.contains("class_name") ? detection["class_name"].get<std::string>() : "unknown";
            new_candidate.sum_confidence = confidence;
            new_candidate.consecutive_frames = 1;
            new_candidate.frames_since_last_seen = 0;
            new_candidate.last_bbox = bbox;
            
            // Include position score for new candidates
            float position_score = 0.0f;
            if (bbox.width > 0 && bbox.height > 0) {
                position_score = calculatePositionScore(bbox);
            }
            
            new_candidate.stability_score = confidence * 0.3f + position_score * 0.3f;
            m_detection_candidates[class_id] = new_candidate;
        }
    }
    
    // Increment frames_since_last_seen for candidates that weren't detected
    for (auto& [class_id, candidate] : m_detection_candidates) {
        if (seen_classes.find(class_id) == seen_classes.end()) {
            candidate.frames_since_last_seen++;
        }
    }
    
    // Clean up old candidates
    cleanupOldCandidates();
}

Json_de CStabilityDetector::getBestStableCandidate() const
{
    const DetectionCandidate* best = nullptr;
    float best_score = -1.0f;
    const DetectionCandidate* previous_best = nullptr;
    float previous_best_score = -1.0f;
    
    // Find current best and previous best (if any)
    for (const auto& [class_id, candidate] : m_detection_candidates) {
        if (candidate.consecutive_frames >= m_stability_window && 
            candidate.stability_score > best_score) {
            previous_best_score = best_score;
            previous_best = best;
            best_score = candidate.stability_score;
            best = &candidate;
        }
    }
    
    // If we have a previous best object, check if we should prevent jumping to boundary
    if (previous_best != nullptr && best != nullptr && previous_best != best) {
        // Check if previous best was in center and current best is at boundary
        cv::Point prev_center(previous_best->last_bbox.x + previous_best->last_bbox.width/2,
                           previous_best->last_bbox.y + previous_best->last_bbox.height/2);
        cv::Point curr_center(best->last_bbox.x + best->last_bbox.width/2,
                           best->last_bbox.y + best->last_bbox.height/2);
        
        bool prev_in_center = m_center_region.contains(prev_center);
        bool curr_at_boundary = !m_center_region.contains(curr_center);
        
        // If previous was in center and current is at boundary, apply penalty
        if (prev_in_center && curr_at_boundary) {
            // Calculate how much better the new candidate needs to be to override
            float center_penalty = 0.2f;  // 20% penalty for leaving center
            float adjusted_new_score = best_score - center_penalty;
            
            // If after penalty the previous center object is still competitive, keep it
            if (previous_best_score >= adjusted_new_score) {
                best = previous_best;
                best_score = previous_best_score;
            }
        }
    }
    
    if (best != nullptr) {
        Json_de result;
        result["class_id"] = best->class_id;
        result["class_name"] = best->class_name;
        result["confidence"] = best->sum_confidence / best->consecutive_frames;
        result["stability_score"] = best->stability_score;
        result["consecutive_frames"] = best->consecutive_frames;
        
        if (best->last_bbox.width > 0 && best->last_bbox.height > 0) {
            // Normalize pixel coordinates to 0.0-1.0 range for tracker
            float nx = static_cast<float>(best->last_bbox.x) / static_cast<float>(m_frame_width);
            float ny = static_cast<float>(best->last_bbox.y) / static_cast<float>(m_frame_height);
            float nw = static_cast<float>(best->last_bbox.width) / static_cast<float>(m_frame_width);
            float nh = static_cast<float>(best->last_bbox.height) / static_cast<float>(m_frame_height);
            
            result["x"] = nx;
            result["y"] = ny;
            result["w"] = nw;
            result["h"] = nh;
            
            // Add position information for debugging
            cv::Point center(best->last_bbox.x + best->last_bbox.width/2,
                           best->last_bbox.y + best->last_bbox.height/2);
            result["center_x"] = center.x;
            result["center_y"] = center.y;
            result["in_center"] = m_center_region.contains(center);
        }
        
        return result;
    }
    
    return Json_de();
}

void CStabilityDetector::cleanupOldCandidates()
{
    auto it = m_detection_candidates.begin();
    while (it != m_detection_candidates.end()) {
        if (it->second.frames_since_last_seen > m_max_frames_without_detection) {
            it = m_detection_candidates.erase(it);
        } else {
            ++it;
        }
    }
}

void CStabilityDetector::initializeHeatMap(int frame_width, int frame_height)
{
    // Initialize heat grid
    m_heat_grid.resize(m_heat_grid_size);
    for (int i = 0; i < m_heat_grid_size; i++) {
        m_heat_grid[i].resize(m_heat_grid_size);
    }
    
    // Define center region (central 50% of frame)
    int center_x = frame_width / 4;
    int center_y = frame_height / 4;
    int center_w = frame_width / 2;
    int center_h = frame_height / 2;
    m_center_region = cv::Rect(center_x, center_y, center_w, center_h);
    
    // Initialize heat map visualization
    m_heat_map = cv::Mat::zeros(frame_height, frame_width, CV_32F);
}

void CStabilityDetector::updateHeatMap(const std::vector<Json_de>& detections)
{
    // Decay existing heat
    for (auto& row : m_heat_grid) {
        for (auto& cell : row) {
            cell.heat_value *= m_heat_decay_rate;
        }
    }
    
    // Update heat based on current detections
    for (const auto& detection : detections) {
        if (!detection.contains("x") || !detection.contains("y") || 
            !detection.contains("w") || !detection.contains("h")) continue;
        
        const float nx = detection["x"].get<float>();
        const float ny = detection["y"].get<float>();
        const float nw = detection["w"].get<float>();
        const float nh = detection["h"].get<float>();

        int x = static_cast<int>(nx * static_cast<float>(m_frame_width));
        int y = static_cast<int>(ny * static_cast<float>(m_frame_height));
        int w = static_cast<int>(nw * static_cast<float>(m_frame_width));
        int h = static_cast<int>(nh * static_cast<float>(m_frame_height));
        
        cv::Point center(x + w/2, y + h/2);
        
        // Map to grid coordinates
        int grid_x = (center.x * m_heat_grid_size) / std::max(1, m_frame_width);
        int grid_y = (center.y * m_heat_grid_size) / std::max(1, m_frame_height);
        
        grid_x = std::max(0, std::min(m_heat_grid_size - 1, grid_x));
        grid_y = std::max(0, std::min(m_heat_grid_size - 1, grid_y));
        
        // Update heat cell
        m_heat_grid[grid_y][grid_x].heat_value += 1.0f;
        m_heat_grid[grid_y][grid_x].frame_count++;
        m_heat_grid[grid_y][grid_x].last_position = cv::Point2f(center.x, center.y);
    }
}

float CStabilityDetector::calculatePositionScore(const cv::Rect& bbox) const
{
    cv::Point center(bbox.x + bbox.width/2, bbox.y + bbox.height/2);
    
    // Check if object is in center region
    bool in_center = m_center_region.contains(center);
    float center_bonus = in_center ? m_center_preference_weight : 0.0f;
    
    // Get heat at this position
    int grid_x = (center.x * m_heat_grid_size) / std::max(1, m_frame_width);
    int grid_y = (center.y * m_heat_grid_size) / std::max(1, m_frame_height);
    
    grid_x = std::max(0, std::min(m_heat_grid_size - 1, grid_x));
    grid_y = std::max(0, std::min(m_heat_grid_size - 1, grid_y));
    
    float heat_score = m_heat_grid[grid_y][grid_x].heat_value / 10.0f;  // Normalize
    heat_score = std::min(1.0f, heat_score);
    
    return center_bonus + heat_score * 0.2f;  // Heat contributes 20% to position score
}