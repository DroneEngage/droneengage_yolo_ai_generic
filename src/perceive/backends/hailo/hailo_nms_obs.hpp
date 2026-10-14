#ifndef PERCEIVE_HAILO_NMS_OBS_H
#define PERCEIVE_HAILO_NMS_OBS_H

/**
 * @brief Pure parsing/building helpers for the "hailo" backend, split out so
 * they compile and run on hosts without HailoRT (x86 unit tests).
 *
 * HailoRT NMS-on-chip output layout (one float tensor, class-major):
 *   per class: [box_count (as float)] then box_count * [ymin, xmin, ymax, xmax, confidence]
 *   coordinates normalized [0..1]. num_classes = output tensor shape.height.
 *
 * This mirrors the parsing loop ported from droneengage_yolo_ai yolo_ai.cpp.
 */

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include <set>
#include <algorithm>

#include "../../../de_common/helpers/obs.hpp"

namespace de
{
namespace perceive
{
namespace hailo
{

struct HailoNmsDetection
{
    size_t class_index;
    float ymin, xmin, ymax, xmax;   // normalized [0..1]
    float confidence;
};

/**
 * Parses the Hailo NMS output buffer into detections.
 * @param buffer            raw NMS output bytes (float tensor)
 * @param buffer_size_bytes byte size of the NMS output frame
 * @param num_classes       classes in the tensor (shape.height)
 * @param allowed_class_indices  empty = every class
 * @param confidence_threshold   boxes below this are dropped
 * @param detections        out: parsed detections (class order preserved)
 * @param err               out: populated when the buffer is malformed
 * @return false when the buffer is truncated/malformed
 */
inline bool parseHailoNmsOutput(const uint8_t* buffer, const size_t buffer_size_bytes,
                                const size_t num_classes,
                                const std::set<size_t>& allowed_class_indices,
                                const float confidence_threshold,
                                std::vector<HailoNmsDetection>& detections,
                                std::string& err)
{
    detections.clear();
    err.clear();

    if (buffer == nullptr || buffer_size_bytes == 0)
    {
        err = "empty NMS output";
        return false;
    }

    const size_t total_floats = buffer_size_bytes / sizeof(float);
    size_t current_idx = 0;

    auto read_float = [&](size_t idx) -> float
    {
        float v;
        std::memcpy(&v, buffer + idx * sizeof(float), sizeof(float));
        return v;
    };

    for (size_t class_index = 0; class_index < num_classes; ++class_index)
    {
        if (current_idx >= total_floats)
        {
            err = "NMS output truncated (class count - " + std::to_string(class_index) + ")";
            return false;
        }

        const size_t num_boxes = static_cast<size_t>(read_float(current_idx++));

        const bool class_allowed = allowed_class_indices.empty() ||
            allowed_class_indices.find(class_index) != allowed_class_indices.end();

        if (!class_allowed)
        {
            // skip this class' boxes without reading them
            if (current_idx + num_boxes * 5 > total_floats)
            {
                err = "NMS output truncated (skipped class " + std::to_string(class_index) + ")";
                return false;
            }
            current_idx += num_boxes * 5;
            continue;
        }

        for (size_t i = 0; i < num_boxes; ++i)
        {
            if (current_idx + 4 >= total_floats)
            {
                err = "NMS output truncated (box " + std::to_string(i) +
                      " of class " + std::to_string(class_index) + ")";
                return false;
            }

            const float ymin = read_float(current_idx);
            const float xmin = read_float(current_idx + 1);
            const float ymax = read_float(current_idx + 2);
            const float xmax = read_float(current_idx + 3);
            const float confidence = read_float(current_idx + 4);
            current_idx += 5;

            if (confidence < confidence_threshold) continue;

            detections.push_back({class_index, ymin, xmin, ymax, xmax, confidence});
        }
    }

    return true;
}

/**
 * Appends detections as observations to the frame (cam_id/tm_capture already
 * stamped by the caller). ymin/xmin/ymax/xmax are converted to the obs
 * top-left [x,y,w,h] box and clamped into [0..1]; cls resolves through
 * class_names ("unknown" when the id is out of range).
 */
inline void hailoNmsToObservations(const std::vector<HailoNmsDetection>& detections,
                                   const std::vector<std::string>& class_names,
                                   de::ai::ObservationFrame& frame)
{
    for (const HailoNmsDetection& detection : detections)
    {
        de::ai::Observation o;

        const double x = std::max(0.0, std::min(1.0, (double) detection.xmin));
        const double y = std::max(0.0, std::min(1.0, (double) detection.ymin));
        const double xmax = std::max(0.0, std::min(1.0, (double) detection.xmax));
        const double ymax = std::max(0.0, std::min(1.0, (double) detection.ymax));

        if (xmax <= x || ymax <= y) continue;

        o.x = x;
        o.y = y;
        o.w = xmax - x;
        o.h = ymax - y;

        o.conf = std::max(0.0, std::min(1.0, (double) detection.confidence));

        o.has_cls_id = true;
        o.cls_id = (int) detection.class_index;
        o.cls = (o.cls_id >= 0 && (size_t) o.cls_id < class_names.size())
                    ? class_names[o.cls_id] : std::string("unknown");

        frame.obs.push_back(o);
    }
}

}
}
}

#endif // PERCEIVE_HAILO_NMS_OBS_H
