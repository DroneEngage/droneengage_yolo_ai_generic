#include "yolo_generic_detector_26.hpp"
using namespace de::yolo_generic;

#ifdef ONNX_RUNTIME_AVAILABLE
std::vector<Json_de> CYOLOGenericDetector26::postprocessOutput(OrtValue** outputs, int output_count, int original_width, int original_height)
{
    std::vector<Json_de> detections;
    
    // Get ONNX Runtime API - return if unavailable
    const OrtApi* ort_api = OrtGetApiBase()->GetApi(ORT_API_VERSION);
    if (ort_api == nullptr) {
        return detections;  // Error: API unavailable
    }
    
    // Validate output - return if no output data
    if (output_count == 0 || outputs[0] == nullptr) {
        return detections;  // Error: Invalid output
    }
    
    // Get output data - return with cleanup if failed
    float* output_data = nullptr;
    OrtStatus* status = ort_api->GetTensorMutableData(outputs[0], (void**)&output_data);
    if (status != nullptr || output_data == nullptr) {
        ort_api->ReleaseStatus(status);  // Cleanup status before return
        return detections;  // Error: Failed to get tensor data
    }
    
    // Get tensor shape info - return with cleanup if failed
    OrtTensorTypeAndShapeInfo* tensor_info;
    status = ort_api->GetTensorTypeAndShape(outputs[0], &tensor_info);
    if (status != nullptr) {
        ort_api->ReleaseStatus(status);  // Cleanup status before return
        return detections;  // Error: Failed to get tensor info
    }
    
    // Get dimensions count - return with cleanup if failed
    size_t num_dims;
    status = ort_api->GetDimensionsCount(tensor_info, &num_dims);
    if (status != nullptr) {
        ort_api->ReleaseTensorTypeAndShapeInfo(tensor_info);  // Cleanup tensor info
        ort_api->ReleaseStatus(status);  // Cleanup status
        return detections;  // Error: Failed to get dimensions count
    }
    
    // Get actual dimensions - return with cleanup if failed
    std::vector<int64_t> output_shape(num_dims);
    status = ort_api->GetDimensions(tensor_info, output_shape.data(), num_dims);
    if (status != nullptr) {
        ort_api->ReleaseTensorTypeAndShapeInfo(tensor_info);  // Cleanup tensor info
        ort_api->ReleaseStatus(status);  // Cleanup status
        return detections;  // Error: Failed to get dimensions data
    }
    
    // Release tensor info (no longer needed)
    ort_api->ReleaseTensorTypeAndShapeInfo(tensor_info);
    
    // Parse YOLO26 output format: [1, 300, 6] - direct bbox format
    // Each row: [x1, y1, x2, y2, confidence, class_id]
    if (output_shape.size() >= 3 && output_shape[1] == 300 && output_shape[2] == 6) {
        std::vector<cv::Rect> boxes;
        std::vector<float> scores;
        std::vector<int> class_ids;

        for (int i = 0; i < 300; ++i) {
            float x1 = output_data[i * 6 + 0];
            float y1 = output_data[i * 6 + 1];
            float x2 = output_data[i * 6 + 2];
            float y2 = output_data[i * 6 + 3];
            float confidence = output_data[i * 6 + 4];
            int class_id = static_cast<int>(output_data[i * 6 + 5]);

            if (confidence < m_confidence_threshold) continue;
            if (!m_allowed_class_indices.empty() && (m_allowed_class_indices.count(class_id) == 0)) continue;

            // Scale to original image size
            int x = static_cast<int>(x1 * original_width / static_cast<float>(m_input_width));
            int y = static_cast<int>(y1 * original_height / static_cast<float>(m_input_height));
            int width = static_cast<int>((x2 - x1) * original_width / static_cast<float>(m_input_width));
            int height = static_cast<int>((y2 - y1) * original_height / static_cast<float>(m_input_height));

            x = std::max(0, std::min(x, original_width - 1));
            y = std::max(0, std::min(y, original_height - 1));
            if (x + width >= original_width) width = original_width - x - 1;
            if (y + height >= original_height) height = original_height - y - 1;
            if (width <= 1 || height <= 1) continue;

            boxes.push_back(cv::Rect(x, y, width, height));
            scores.push_back(confidence);
            class_ids.push_back(class_id);
        }
        
        // Apply Non-Maximum Suppression
        std::vector<int> indices = nmsBoxes(boxes, scores, m_nms_threshold);
        
        // Create detection JSON objects
        for (int idx : indices) {
            Json_de detection;
            const float nx = static_cast<float>(boxes[idx].x) / static_cast<float>(original_width);
            const float ny = static_cast<float>(boxes[idx].y) / static_cast<float>(original_height);
            const float nw = static_cast<float>(boxes[idx].width) / static_cast<float>(original_width);
            const float nh = static_cast<float>(boxes[idx].height) / static_cast<float>(original_height);

            detection["x"] = nx;
            detection["y"] = ny;
            detection["w"] = nw;
            detection["h"] = nh;
            detection["px"] = boxes[idx].x;
            detection["py"] = boxes[idx].y;
            detection["pw"] = boxes[idx].width;
            detection["ph"] = boxes[idx].height;
            detection["confidence"] = scores[idx];
            detection["class_id"] = class_ids[idx];
            
            if (static_cast<size_t>(class_ids[idx]) < m_class_names.size()) {
                detection["class_name"] = m_class_names[class_ids[idx]];
            } else {
                detection["class_name"] = "unknown";
            }
            
            detections.push_back(detection);
        }
    }
    
    // Normal return path - successful processing with detections
    return detections;  // Success: Return processed detections
}
#endif
