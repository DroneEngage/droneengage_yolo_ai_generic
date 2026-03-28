# Performance Optimization Summary

## Changes Applied

### 1. Camera Resolution Optimization
**File**: `src/yolo_generic/yolo_generic_detector.cpp:91-95`

Configured camera to capture at optimal resolution:
- **Format**: MJPEG (hardware-accelerated compression)
- **Resolution**: 640x480 (instead of 1280x960 or higher)
- **Frame Rate**: 30 FPS

**Impact**: 
- Reduces data transfer from camera by ~75%
- Reduces preprocessing overhead (resize operation is smaller)
- Camera can sustain 30 FPS at this resolution

### 2. GPU Acceleration (Previously Applied)
- CUDA GPU acceleration enabled
- CPU threads increased from 1 to 4
- ONNX Runtime GPU provider configured

## Expected Performance

### Before Optimization:
- High resolution input (1280x960 or 1920x1080)
- CPU-only inference
- **Result**: 5-10 FPS

### After Optimization:
- 640x480 MJPEG input @ 30 FPS
- GPU-accelerated inference (GTX 1660)
- **Expected**: 25-35 FPS

## Testing

Run the application and check the startup messages:
```bash
./bin/de_yolo_generic.so
```

Look for:
1. `CUDA GPU acceleration enabled` (or CPU fallback message)
2. `Camera configured: 640x480 @ 30 FPS`

Monitor GPU usage:
```bash
watch -n 1 nvidia-smi
```

## Further Optimizations (If Needed)

If you still don't reach 30 FPS:

### 1. Use a smaller YOLO model
- YOLOv8n (nano) - fastest, ~80 classes
- YOLOv8s (small) - balanced
- Current: Check your model size

### 2. Reduce inference resolution
Edit `src/yolo_generic/yolo_generic_detector.hpp`:
```cpp
const int INPUT_WIDTH = 416;   // Instead of 640
const int INPUT_HEIGHT = 416;  // Instead of 640
```

### 3. Skip frames
Process every 2nd or 3rd frame if real-time isn't critical

### 4. Increase confidence threshold
Edit `src/yolo_generic/yolo_generic_detector.hpp`:
```cpp
const float CONF_THRESHOLD = 0.6f;  // Instead of 0.5f
```
Reduces post-processing time for low-confidence detections.

## Verification Checklist

- [x] Camera configured to 640x480 @ 30 FPS
- [x] CUDA GPU acceleration code added
- [x] ONNX Runtime GPU library installed
- [ ] Verify "CUDA GPU acceleration enabled" message on startup
- [ ] Verify "Camera configured: 640x480 @ 30 FPS" message
- [ ] Monitor GPU utilization with nvidia-smi
- [ ] Measure actual FPS performance
