#!/bin/bash

set -e

BUILD_TYPE="DEBUG"
BUILD_DIR="build/rknn"
JOBS="$(nproc)"
REQUIRE_RKNN_SDK="OFF"
BUILD_TESTS="OFF"

usage() {
    echo "Usage: $0 [options]"
    echo ""
    echo "Options:"
    echo "  --release           Build with CMAKE_BUILD_TYPE=RELEASE"
    echo "  --debug             Build with CMAKE_BUILD_TYPE=DEBUG (default)"
    echo "  --clean             Remove build directory before configure"
    echo "  --jobs <N>          Parallel build jobs (default: nproc)"
    echo "  --require-rknn      Fail if RKNN SDK is not found"
    echo "  --tests             Also build the test binaries (test_perceive_rknn_obs)"
    echo "  --help              Show this help"
}

CLEAN_BUILD="0"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --release)
            BUILD_TYPE="RELEASE"
            shift
            ;;
        --debug)
            BUILD_TYPE="DEBUG"
            shift
            ;;
        --clean)
            CLEAN_BUILD="1"
            shift
            ;;
        --jobs)
            JOBS="$2"
            shift 2
            ;;
        --require-rknn)
            REQUIRE_RKNN_SDK="ON"
            shift
            ;;
        --tests)
            BUILD_TESTS="ON"
            shift
            ;;
        --help|-h)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1"
            usage
            exit 1
            ;;
    esac
done

if [[ "$CLEAN_BUILD" == "1" ]]; then
    rm -rf "$BUILD_DIR"
fi

mkdir -p "$BUILD_DIR"

# The RKNN build targets de_perceive with the 'rknn' backend. ONNX Runtime is
# skipped entirely, so the onnx backend cannot be part of it.
cmake -S . -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
    -DPERCEIVE_BACKEND_RKNN=ON \
    -DREQUIRE_RKNN_SDK="$REQUIRE_RKNN_SDK" \
    -DPERCEIVE_BACKEND_ONNX=OFF \
    -DTEST_MODE=OFF \
    -DBUILD_TESTS="$BUILD_TESTS"

cmake --build "$BUILD_DIR" --target de_perceive -j"$JOBS"
if [[ "$BUILD_TESTS" == "ON" ]]; then
    cmake --build "$BUILD_DIR" --target test_perceive_rknn_obs -j"$JOBS"
fi

echo ""
echo "RKNN build completed: bin/de_perceive (backend: rknn)"
