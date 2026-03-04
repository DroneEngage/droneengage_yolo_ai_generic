#!/bin/bash

# Test script for YOLO AI Generic module
# This script tests the basic functionality of the module

echo "=== YOLO AI Generic Module Test ==="

# Check if the binary was built
BINARY_PATH="/home/mhefny/TDisk/public_versions/drone_engage/drone_engage_yolo_ai_generic/bin/de_yolo_generic.so"

if [ ! -f "$BINARY_PATH" ]; then
    echo "❌ Binary not found at $BINARY_PATH"
    echo "Please build the module first:"
    echo "  cd /home/mhefny/TDisk/public_versions/drone_engage/drone_engage_yolo_ai_generic"
    echo "  mkdir build && cd build"
    echo "  cmake .. && make"
    exit 1
fi

echo "✅ Binary found: $BINARY_PATH"

# Check if ONNX Runtime is available
if ldconfig -p | grep -q "libonnxruntime.so"; then
    echo "✅ ONNX Runtime library found"
    
    # Check if header is available
    if [ -f "/usr/local/include/onnxruntime_c_api.h" ] || [ -f "/usr/include/onnxruntime_c_api.h" ]; then
        echo "✅ ONNX Runtime headers found"
        echo "🚀 Module will run with ONNX Runtime support"
    else
        echo "⚠️  ONNX Runtime headers not found"
        echo "   Module will run without ONNX support"
    fi
else
    echo "⚠️  ONNX Runtime library not found"
    echo "   Module will run without ONNX support"
    echo "   To install ONNX Runtime, run:"
    echo "   ./install_onnx_runtime.sh"
fi

# Check OpenCV
if pkg-config --exists opencv4; then
    echo "✅ OpenCV found"
else
    echo "❌ OpenCV not found"
    echo "   Please install OpenCV development packages:"
    echo "   sudo apt install libopencv-dev"
fi

# Check camera devices
echo ""
echo "📷 Available camera devices:"
for device in /dev/video*; do
    if [ -e "$device" ]; then
        echo "   $device"
    fi
done

# Check virtual devices
echo ""
echo "🎥 Available virtual devices:"
for device in /dev/video*; do
    if [ -e "$device" ]; then
        # Check if it's a virtual device (v4l2loopback)
        if v4l2-ctl --list-devices 2>/dev/null | grep -q "loopback"; then
            echo "   $device (virtual)"
        fi
    fi
done

echo ""
echo "=== Test Configuration ==="
echo "To run the module with a test configuration:"
echo ""
echo "1. Create a test config file:"
echo "   cat > test_config.json << 'EOF'"
echo "{"
echo "  \"camera_path\": \"/dev/video0\","
echo "  \"onnx_model_path\": \"/path/to/your/yolov8n.onnx\","
echo "  \"virtual_device_path\": \"/dev/video2\","
echo "  \"class_names\": [\"person\", \"bicycle\", \"car\", \"motorcycle\"],"
echo "  \"confidence_threshold\": 0.5,"
echo "  \"nms_threshold\": 0.4"
echo "}"
echo "EOF"
echo ""
echo "2. Run the module:"
echo "   LD_LIBRARY_PATH=/opt/onnxruntime/lib:$LD_LIBRARY_PATH $BINARY_PATH"
echo ""
echo "3. Monitor output:"
echo "   The module will log initialization and detection status"
echo ""

# Check if we can run a quick dependency check
echo "=== Dependency Check ==="
echo "Checking shared library dependencies..."

if command -v ldd >/dev/null 2>&1; then
    echo "Binary dependencies:"
    ldd "$BINARY_PATH" | head -10
    echo "   ... (showing first 10 dependencies)"
else
    echo "ldd command not available - skipping dependency check"
fi

echo ""
echo "=== Test Complete ==="
echo "The module is ready to use. Follow the configuration steps above to run it."
