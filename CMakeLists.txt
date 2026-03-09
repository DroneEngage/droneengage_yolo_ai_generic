cmake_minimum_required(VERSION 3.16...3.30)

# ──────────────────────────────────────────────────────────────
# Colors (keep your style)
# ──────────────────────────────────────────────────────────────
if(NOT WIN32)
    string(ASCII 27 Esc)
    set(ColourReset "${Esc}[m")
    set(ColourBold  "${Esc}[1m")
    set(Red         "${Esc}[31m")
    set(Green       "${Esc}[32m")
    set(Yellow      "${Esc}[33m")
    set(Blue        "${Esc}[34m")
    set(Magenta     "${Esc}[35m")
    set(Cyan        "${Esc}[36m")
    set(White       "${Esc}[37m")
    set(BoldRed     "${Esc}[1;31m")
    set(BoldGreen   "${Esc}[1;32m")
    set(BoldYellow  "${Esc}[1;33m")
    set(BoldBlue    "${Esc}[1;34m")
    set(BoldMagenta "${Esc}[1;35m")
    set(BoldCyan    "${Esc}[1;36m")
    set(BoldWhite   "${Esc}[1;37m")
endif()

# Prevent in-source builds
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_BINARY_DIR)
    message(FATAL_ERROR "${Red}In-source builds not allowed! Create a build directory.${ColourReset}")
endif()

# ──────────────────────────────────────────────────────────────
# Project & C++ standard
# ──────────────────────────────────────────────────────────────
project(DE_YOLO_AI_GENERIC VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD          17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS        OFF)

# ──────────────────────────────────────────────────────────────
# Options
# ──────────────────────────────────────────────────────────────
option(USE_ONNX_GPU "Enable ONNX Runtime CUDA support" ON)
option(DDEBUG       "Enable detailed debug output"     OFF)
option(BUILD_TESTS  "Build test binaries"             OFF)

# ──────────────────────────────────────────────────────────────
# Dependencies
# ──────────────────────────────────────────────────────────────
find_package(Threads REQUIRED)
find_package(OpenCV 4 REQUIRED)

message(STATUS "OpenCV version: ${OpenCV_VERSION}")
message(STATUS "OpenCV include dirs: ${OpenCV_INCLUDE_DIRS}")

# ──────────────────────────────────────────────────────────────
# ONNX Runtime (force 1.18.1 GPU for CUDA 11.8)
# ──────────────────────────────────────────────────────────────
set(ONNXRUNTIME_ROOT "/opt/onnxruntime-gpu-1.18.1")

find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_c_api.h
    PATHS ${ONNXRUNTIME_ROOT}/include
    NO_DEFAULT_PATH
)

find_library(ONNXRUNTIME_LIBRARY NAMES onnxruntime
    PATHS ${ONNXRUNTIME_ROOT}/lib
    NO_DEFAULT_PATH
)

find_library(ONNXRUNTIME_PROVIDERS_CUDA
    NAMES onnxruntime_providers_cuda
    PATHS ${ONNXRUNTIME_ROOT}/lib
    NO_DEFAULT_PATH
)

if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY AND ONNXRUNTIME_PROVIDERS_CUDA)
    set(ONNXRUNTIME_FOUND TRUE)
    add_compile_definitions(ONNX_RUNTIME_AVAILABLE USE_ONNX_GPU)
    message(STATUS "Using ONNX Runtime GPU 1.18.1 at: ${ONNXRUNTIME_ROOT}")
    message(STATUS "  Include: ${ONNXRUNTIME_INCLUDE_DIR}")
    message(STATUS "  Lib:     ${ONNXRUNTIME_LIBRARY}")
    message(STATUS "  CUDA EP: ${ONNXRUNTIME_PROVIDERS_CUDA}")
else()
    message(FATAL_ERROR "ONNX Runtime 1.18.1 GPU not found in ${ONNXRUNTIME_ROOT}")
endif()

# ──────────────────────────────────────────────────────────────
# Sources (non-recursive GLOB – fast & reliable)
# ──────────────────────────────────────────────────────────────
file(GLOB SOURCES
    "src/*.cpp"
    "src/helpers/*.cpp"
    "src/de_common/de_databus/*.cpp"
    "src/yolo_generic/*.cpp"
    "src/yolo_generic/yolo_detectors/*.cpp"
)

# ──────────────────────────────────────────────────────────────
# Target – SHARED library (.so)
# ──────────────────────────────────────────────────────────────
add_executable(de_yolo_generic ${SOURCES})

target_include_directories(de_yolo_generic
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
        ${ONNXRUNTIME_INCLUDE_DIR}
)

# Link them (very important – providers_cuda must be explicit)
target_link_libraries(de_yolo_generic PRIVATE
    ${ONNXRUNTIME_LIBRARY}
    ${ONNXRUNTIME_PROVIDERS_CUDA}
    ${OpenCV_LIBS}
    Threads::Threads
)

# Critical for runtime library finding
set_target_properties(de_yolo_generic PROPERTIES
    BUILD_RPATH   "${ONNXRUNTIME_ROOT}/lib"
    INSTALL_RPATH "${ONNXRUNTIME_ROOT}/lib"
)

# ──────────────────────────────────────────────────────────────
# Compile & optimization flags
# ──────────────────────────────────────────────────────────────
target_compile_definitions(de_yolo_generic
    PRIVATE
        $<$<BOOL:${DDEBUG}>:DDEBUG>
        $<$<CONFIG:DEBUG>:DEBUG>
        $<$<CONFIG:RELEASE>:RELEASE>
        __APP__VERSION__=\"${PROJECT_VERSION}\"
)

target_compile_options(de_yolo_generic
    PRIVATE
        -Wall -Wextra
        -Wno-unused-parameter
        $<$<CONFIG:DEBUG>:-g3 -Og>
        $<$<CONFIG:RELEASE>:-O3 -march=native -mtune=native>
)

# Output directory = bin/
set_target_properties(de_yolo_generic PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/bin"
)

# Copy config
configure_file(
    de_yolo_ai_generic.config.module.json
    "${PROJECT_SOURCE_DIR}/bin/de_yolo_ai_generic.config.module.json"
    COPYONLY
)

# ──────────────────────────────────────────────────────────────
# Optional Test Targets
# ──────────────────────────────────────────────────────────────
if(BUILD_TESTS)
    message(STATUS "Building test binaries...")
    
    # Test CUDA binary
    add_executable(test_cuda test/test_cuda.cpp)
    target_include_directories(test_cuda PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(test_cuda PRIVATE 
        ${ONNXRUNTIME_LIBRARY}
        ${ONNXRUNTIME_PROVIDERS_CUDA}
    )
    target_compile_definitions(test_cuda PRIVATE USE_ONNX_GPU)
    set_target_properties(test_cuda PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
        BUILD_RPATH "${ONNXRUNTIME_ROOT}/lib"
    )
    
    # Check version binary
    add_executable(check_version test/check_version.cpp)
    target_include_directories(check_version PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(check_version PRIVATE ${ONNXRUNTIME_LIBRARY})
    set_target_properties(check_version PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
        BUILD_RPATH "${ONNXRUNTIME_ROOT}/lib"
    )
    
    message(STATUS "Test binaries will be built in test/ directory")
endif()

# ──────────────────────────────────────────────────────────────
# Summary
# ──────────────────────────────────────────────────────────────
message(STATUS "")
message(STATUS "${Yellow}===================================================${ColourReset}")
message(STATUS "Build type           : ${CMAKE_BUILD_TYPE}")
message(STATUS "ONNX Runtime support : ${ONNXRUNTIME_FOUND} (GPU=${USE_ONNX_GPU})")
message(STATUS "OpenCV               : ${OpenCV_VERSION}")
message(STATUS "${Yellow}===================================================${ColourReset}")