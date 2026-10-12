#!/bin/bash

# Build script with optional test compilation
# Usage: ./build_with_tests.sh [--with-tests] [--debug] [--help]

WITH_TESTS=0
BUILD_TYPE="Release"

# Parse arguments
for arg in "$@"; do
    case $arg in
        --with-tests)
            WITH_TESTS=1
            shift
            ;;
        --debug)
            BUILD_TYPE="Debug"
            shift
            ;;
        --help)
            echo "Usage: $0 [--with-tests] [--debug]"
            echo "  --with-tests  Build test binaries alongside main project"
            echo "  --debug       Build in Debug mode (default: Release)"
            echo "  --help        Show this help"
            exit 0
            ;;
        *)
            echo "Unknown option: $arg"
            echo "Use --help for usage information"
            exit 1
            ;;
    esac
done

echo "Building DroneEngage YOLO AI Generic..."
echo "Build Type: $BUILD_TYPE"
echo "With Tests: $([ $WITH_TESTS -eq 1 ] && echo "Yes" || echo "No")"
echo ""

# Create build directory
mkdir -p build
cd build

# Configure CMake
CMAKE_ARGS="-DCMAKE_BUILD_TYPE=$BUILD_TYPE -DUSE_ONNX_GPU=ON"

if [ $WITH_TESTS -eq 1 ]; then
    CMAKE_ARGS="$CMAKE_ARGS -DBUILD_TESTS=ON"
fi

echo "Configuring with: cmake .. $CMAKE_ARGS"
cmake .. $CMAKE_ARGS

if [ $? -ne 0 ]; then
    echo "❌ CMake configuration failed!"
    exit 1
fi

# Build
echo ""
echo "Building with make -j$(nproc)..."
make -j$(nproc)

if [ $? -eq 0 ]; then
    echo ""
    echo "✅ Build completed successfully!"
    
    if [ $WITH_TESTS -eq 1 ]; then
        echo ""
        echo "📋 Test binaries available in ../test/:"
        echo "  - test_cuda (CUDA provider test)"
        echo "  - check_version (ONNX Runtime version check)"
        echo "  - test_perceive_obs (observation contract; needs models/yolo11n.onnx)"
        echo ""
        echo "Run tests:"
        echo "  cd ../test && ./test_cuda"
        echo "  cd ../test && ./check_version"
    fi
    
    echo ""
    echo "📦 Main binary available in ../bin/de_perceive"
else
    echo "❌ Build failed!"
    exit 1
fi
