# Makefile for CUDA test binaries
# Usage: make all, make test_cuda, make check_version, make clean

# ──────────────────────────────────────────────────────────────
# Configuration
# ──────────────────────────────────────────────────────────────
CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -O2

# ONNX Runtime paths (adjust if installed elsewhere)
ONNXRUNTIME_ROOT = /opt/onnxruntime-gpu-1.18.1
ONNX_INCLUDE = $(ONNXRUNTIME_ROOT)/include
ONNX_LIB = $(ONNXRUNTIME_ROOT)/lib

# Required libraries
LIBS = -L$(ONNX_LIB) -lonnxruntime -lonnxruntime_providers_cuda
INCLUDES = -I$(ONNX_INCLUDE)

# CUDA support (set to 0 if no CUDA available)
USE_CUDA ?= 1

ifeq ($(USE_CUDA),1)
    CXXFLAGS += -DUSE_ONNX_GPU
    LIBS += -lonnxruntime_providers_cuda
endif

# ──────────────────────────────────────────────────────────────
# Targets
# ──────────────────────────────────────────────────────────────
TARGETS = test_cuda check_version test_model_package test_perceive_thermal

.PHONY: all clean test_cuda check_version test_model_package test_perceive_thermal help

all: $(TARGETS)

test_cuda: test_cuda.cpp
	@echo "Building CUDA test..."
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $< $(LIBS)
	@echo "✓ test_cuda built successfully"

# Pure test - no ONNX Runtime, no camera.
test_model_package: test_model_package.cpp
	@echo "Building model package test..."
	$(CXX) $(CXXFLAGS) -DPERCEIVE_SOURCE_DIR=\"$(abspath ..)\" \
		-o $@ test_model_package.cpp ../src/de_common/de_databus/cap_schema.cpp
	@echo "✓ test_model_package built successfully"

check_version: check_version.cpp
	@echo "Building version check..."
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $< $(LIBS)
	@echo "✓ check_version built successfully"

# Pure test - no device, no backend: thermal levels in, stride steps +
# degraded-fact edges out.
test_perceive_thermal: test_perceive_thermal.cpp ../src/perceive/thermal_governor.cpp
	@echo "Building thermal governor test..."
	$(CXX) $(CXXFLAGS) -o $@ test_perceive_thermal.cpp \
		../src/perceive/thermal_governor.cpp \
		../src/de_common/de_databus/cap_schema.cpp
	@echo "✓ test_perceive_thermal built successfully"

clean:
	@echo "Cleaning test binaries..."
	rm -f $(TARGETS)
	@echo "✓ Clean complete"

help:
	@echo "Available targets:"
	@echo "  all           - Build all test binaries"
	@echo "  test_cuda     - Build CUDA test only"
	@echo "  check_version - Build version check only"
	@echo "  clean         - Remove built binaries"
	@echo "  help          - Show this help"
	@echo ""
	@echo "Environment variables:"
	@echo "  USE_CUDA=0    - Disable CUDA support"
	@echo "  CXX=g++       - Override compiler"

# Run targets
run-test: test_cuda
	@echo "Running CUDA test..."
	./test_cuda

run-model-package: test_model_package
	@echo "Running model package test..."
	./test_model_package

run-version: check_version
	@echo "Running version check..."
	./check_version

run-all: test_cuda check_version
	@echo "Running all tests..."
	@echo "--- CUDA Test ---"
	./test_cuda
	@echo "--- Version Check ---"
	./check_version
