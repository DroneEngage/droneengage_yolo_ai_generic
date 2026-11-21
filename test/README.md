# Test Binaries

This directory contains test programs for the DroneEngage YOLO AI Generic module.

## Build Options

### Option 1: Standalone Makefile (Recommended for testing)
```bash
cd test
make all              # Build all test binaries
make test_cuda        # Build CUDA test only
make check_version    # Build version check only
make clean            # Remove built binaries
make run-all          # Build and run all tests
```

### Option 2: CMake Integration
```bash
# Build main project with tests
./build_with_tests.sh --with-tests

# Or manually:
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DUSE_ONNX_GPU=ON -DBUILD_TESTS=ON
make
```

### Option 3: Direct CMake
```bash
mkdir -p build && cd build
cmake .. -DBUILD_TESTS=ON
make test_cuda check_version
```

## Test Programs

### test_cuda
Tests ONNX Runtime CUDA provider initialization and configuration.
- Verifies CUDA provider can be registered
- Tests optimal CUDA configuration for YOLO inference
- Useful for validating GPU setup

### check_version
Displays ONNX Runtime version information.
- Simple version check
- Confirms library linkage

### test_model_package
Unit test for the model package loader (`model_path` = a directory
with `manifest.json`). Pure C++ - no ONNX Runtime, no camera.
- Parses and validates manifests, verifies sha256, checks the model
  format against the backend
- Verifies the shipped `models/yolo11n` package and its classes in the
  perceive advert
- Build: `make run-model-package`, or directly:
  `g++ -std=c++17 -DPERCEIVE_SOURCE_DIR=\"<repo-root>\" -o test_model_package test_model_package.cpp ../src/de_common/de_databus/cap_schema.cpp`

## Requirements

- ONNX Runtime GPU 1.18.1 installed at `/opt/onnxruntime-gpu-1.18.1`
- CUDA 11.8 compatible GPU and drivers
- g++ compiler with C++17 support

## Environment Variables

```bash
# Override ONNX Runtime location (if different)
ONNXRUNTIME_ROOT=/path/to/onnxruntime

# Disable CUDA support (CPU only)
USE_CUDA=0 make test_cuda
```

## Troubleshooting

1. **Library not found**: Ensure ONNX Runtime is installed at the expected path
2. **CUDA errors**: Check GPU drivers and CUDA installation
3. **Permission denied**: Make sure binaries have execute permissions

Use the standalone Makefile for quick testing without affecting the main build.
