# YOLO AI Generic with ONNX Runtime Support

This module provides real-time YOLO object detection capabilities using ONNX Runtime for inference. It supports YOLOv8 models and provides video input/output with detection visualization.

## Features

- **ONNX Runtime Integration**: Uses ONNX Runtime for efficient YOLO model inference
- **Real-time Detection**: Processes video frames in real-time with configurable confidence and NMS thresholds
- **Video I/O**: Supports camera input and virtual device output (v4l2loopback)
- **Class Filtering**: Allows filtering detections by specific class indices
- **Visualization**: Draws bounding boxes and labels on detected objects
- **Callback System**: Provides callbacks for tracking and best object detection

## Installation

### Prerequisites

- OpenCV 4.5 or higher
- CMake 3.10 or higher
- GCC with C++17 support
- ONNX Runtime 1.16.3 or higher

### Install ONNX Runtime

Use the provided installation script:

```bash
cd /home/mhefny/TDisk/public_versions/drone_engage/drone_engage_yolo_ai_generic
./install_onnx_runtime.sh
```

Or install manually:

1. Download ONNX Runtime from [GitHub releases](https://github.com/microsoft/onnxruntime/releases)
2. Extract to `/opt/onnxruntime`
3. Create symlinks:
   ```bash
   sudo ln -sf /opt/onnxruntime/lib/libonnxruntime.so /usr/local/lib/libonnxruntime.so
   sudo ln -sf /opt/onnxruntime/include/onnxruntime_c_api.h /usr/local/include/onnxruntime_c_api.h
   sudo ldconfig
   ```

### Build the Module

```bash
cd /home/mhefny/TDisk/public_versions/drone_engage/drone_engage_yolo_ai_generic
mkdir build && cd build
cmake ..
make
```

## Usage

### Configuration

The module is configured via the `de_yolo_ai_generic.config.module.json` file:

```json
{
  "camera_path": "/dev/video0",
  "onnx_model_path": "/path/to/yolov8n.onnx",
  "virtual_device_path": "/dev/video2",
  "class_names": ["person", "bicycle", "car", "motorcycle", ...],
  "confidence_threshold": 0.5,
  "nms_threshold": 0.4,
  "allowed_class_indices": [0, 2, 3]  // Optional: filter specific classes
}
```

### Model Requirements

- **Format**: ONNX (.onnx)
- **Architecture**: YOLOv8
- **Input**: [1, 3, 640, 640] (batch, channels, height, width)
- **Output**: [1, 84, anchors] where 84 = 4 (bbox) + 80 (classes for COCO)

### Supported Models

- YOLOv8n (nano)
- YOLOv8s (small)
- YOLOv8m (medium)
- YOLOv8l (large)
- YOLOv8x (extra large)

### Running the Module

```bash
# Load the module
./bin/de_yolo_generic

# The module will:
# 1. Initialize camera and virtual device
# 2. Load ONNX model
# 3. Start real-time detection
# 4. Output processed video with detections
```

## API Reference

### Callback Interface

```cpp
class CCallBack_YOLOGeneric {
public:
    virtual void onTrack(const Json_de targets) = 0;           // All detections
    virtual void onBestObject(const Json_de targets) = 0;      // Best detection
    virtual void onTrackStatusChanged(const int& status) = 0;  // Status updates
};
```

### Detection Output Format

```json
{
  "x": 100,              // Bounding box top-left X
  "y": 150,              // Bounding box top-left Y
  "w": 200,              // Bounding box width
  "h": 250,              // Bounding box height
  "confidence": 0.85,     // Detection confidence
  "class_id": 0,         // Class index
  "class_name": "person" // Class name
}
```

### Status Codes

- `TrackingTarget_STATUS_AI_Recognition_ENABLED` (2): Detection enabled
- `TrackingTarget_STATUS_AI_Recognition_DETECTED` (1): Objects detected
- `TrackingTarget_STATUS_AI_Recognition_DISABLED` (3): Detection disabled

## Performance Optimization

### GPU Acceleration

For NVIDIA GPUs, install CUDA-enabled ONNX Runtime:

```bash
# Download CUDA version
wget https://github.com/microsoft/onnxruntime/releases/download/v1.16.3/onnxruntime-linux-x64-gpu-1.16.3.tgz

# Install with CUDA libraries
./install_cuda_ort.sh
```

### Memory Optimization

- Use smaller models (YOLOv8n/s) for real-time performance
- Adjust confidence and NMS thresholds to reduce false positives
- Limit allowed class indices to reduce processing

### Troubleshooting

#### ONNX Runtime Not Found

```bash
# Check installation
pkg-config --exists onnxruntime && echo "Found" || echo "Not found"

# Check library
ldconfig -p | grep onnxruntime

# Reinstall if needed
./install_onnx_runtime.sh
```

#### Model Loading Issues

- Verify ONNX model format and compatibility
- Check model input/output shapes
- Ensure model file is readable

#### Camera Issues

- Check camera device permissions: `sudo usermod -a -G video $USER`
- Verify camera is not in use by another application
- Test with different camera indices

#### Performance Issues

- Reduce input resolution in model
- Increase confidence threshold
- Use GPU acceleration if available
- Check CPU usage and thermal throttling

## Integration with DroneEngage

This module integrates with the DroneEngage system through:

1. **UDP Databus**: Communicates with other modules via UDP
2. **JSON Messages**: Uses standardized JSON format for detections
3. **Status Updates**: Provides real-time status changes
4. **Virtual Output**: Allows other modules to access processed video

The module follows DroneEngage coding standards and architecture patterns.

## License

This module is part of the DroneEngage project and follows the same licensing terms.
