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
# Auto-increment version on each build
# ──────────────────────────────────────────────────────────────
set(VERSION_FILE "${CMAKE_SOURCE_DIR}/.version")

# Manually set major, minor, and bugfix versions (you can change these)
set(MAJOR_VERSION 1)
set(MINOR_VERSION 0)
set(BUGFIX_VERSION 2)

if(EXISTS ${VERSION_FILE})
    file(READ ${VERSION_FILE} CURRENT_VERSION)
    string(STRIP "${CURRENT_VERSION}" CURRENT_VERSION)
    # Extract current version components
    string(REPLACE "." ";" VERSION_LIST ${CURRENT_VERSION})
    list(LENGTH VERSION_LIST LIST_LENGTH)
    if(LIST_LENGTH EQUAL 4)
        list(GET VERSION_LIST 0 STORED_MAJOR)
        list(GET VERSION_LIST 1 STORED_MINOR)
        list(GET VERSION_LIST 2 STORED_BUGFIX)
        list(GET VERSION_LIST 3 STORED_BUILD)
        
        # Check if major, minor, or bugfix version changed
        if(NOT (${STORED_MAJOR} EQUAL ${MAJOR_VERSION} AND ${STORED_MINOR} EQUAL ${MINOR_VERSION} AND ${STORED_BUGFIX} EQUAL ${BUGFIX_VERSION}))
            set(BUILD_VERSION 0)  # Reset build when major/minor/bugfix changes
            message(STATUS "Version changed from ${STORED_MAJOR}.${STORED_MINOR}.${STORED_BUGFIX}.${STORED_BUILD} to ${MAJOR_VERSION}.${MINOR_VERSION}.${BUGFIX_VERSION}, resetting build to 0")
        else()
            set(BUILD_VERSION ${STORED_BUILD})  # Continue with existing build
        endif()
    else()
        set(BUILD_VERSION 0)  # Default build version
    endif()
else()
    set(BUILD_VERSION 0)  # Default build version
endif()

# Increment build version only for RELEASE builds
IF(CMAKE_BUILD_TYPE MATCHES RELEASE)
    math(EXPR BUILD_VERSION "${BUILD_VERSION} + 1")
    message(STATUS "Incrementing build version for RELEASE build")
ELSE()
    message(STATUS "Non-release build - keeping current build version")
ENDIF()

# Create new version string
set(__APP__VERSION__ "${MAJOR_VERSION}.${MINOR_VERSION}.${BUGFIX_VERSION}.${BUILD_VERSION}")

message(STATUS "Building version: ${__APP__VERSION__}")
message(STATUS "To change major/minor/bugfix versions, edit MAJOR_VERSION, MINOR_VERSION, and BUGFIX_VERSION above")

SET (__APP__VERSION__ "${__APP__VERSION__}")
add_definitions( -D__APP__VERSION__="${__APP__VERSION__}")

# ──────────────────────────────────────────────────────────────
# Project & C++ standard
# ──────────────────────────────────────────────────────────────
project(DE_YOLO_AI_GENERIC VERSION "${__APP__VERSION__}" LANGUAGES CXX)

set(CMAKE_CXX_STANDARD          17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS        OFF)

# ──────────────────────────────────────────────────────────────
# Options
# ──────────────────────────────────────────────────────────────
option(USE_ONNX_GPU "Enable ONNX Runtime CUDA support" ON)
option(DDEBUG       "Enable detailed debug output"     OFF)
option(BUILD_TESTS  "Build test binaries"             OFF)
option(BUILD_RKNN_APP "Build separate RKNN app target" ON)
option(REQUIRE_RKNN_SDK "Fail build when RKNN SDK is missing" OFF)

# ──────────────────────────────────────────────────────────────
# Dependencies
# ──────────────────────────────────────────────────────────────
find_package(Threads REQUIRED)
find_package(OpenCV 4 REQUIRED)

message(STATUS "OpenCV version: ${OpenCV_VERSION}")
message(STATUS "OpenCV include dirs: ${OpenCV_INCLUDE_DIRS}")

# ──────────────────────────────────────────────────────────────
# ONNX Runtime (force 1.18.1 GPU for CUDA 11.8) - only for ONNX app
# ──────────────────────────────────────────────────────────────
if(NOT BUILD_RKNN_APP)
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
else()
    message(STATUS "Skipping ONNX Runtime for RKNN build")
endif()

# ──────────────────────────────────────────────────────────────
# Sources (non-recursive GLOB – fast & reliable)
# -------------------------------------------------
file(GLOB ALL_SOURCES
    "src/*.cpp"
    "src/de_common/de_databus/*.cpp"
    "src/de_common/helpers/*.cpp"
    "src/perceive/*.cpp"
    "src/perceive/backends/onnx/*.cpp"
)

# src/helpers/* are stale copies of de_common helpers - the de_common
# versions above win (newer: unix-socket fallback, monotonic clock)
list(FILTER ALL_SOURCES EXCLUDE REGEX ".*src/helpers/.*\\.cpp$")

# Exclude RKNN-specific files for regular ONNX build
list(FILTER ALL_SOURCES EXCLUDE REGEX ".*main_rknn\\.cpp$")
list(FILTER ALL_SOURCES EXCLUDE REGEX ".*yolo_generic_rknn.*\\.cpp$")

set(SOURCES ${ALL_SOURCES})

# ──────────────────────────────────────────────────────────────
# Target – SHARED library (.so)
# ──────────────────────────────────────────────────────────────
# Generic ONNX executable (only when not building RKNN app)
# ──────────────────────────────────────────────────────────────
if(NOT BUILD_RKNN_APP)
add_executable(de_perceive ${SOURCES})

target_include_directories(de_perceive
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
        ${ONNXRUNTIME_INCLUDE_DIR}
)

# Link them (very important – providers_cuda must be explicit)
target_link_libraries(de_perceive PRIVATE
    ${ONNXRUNTIME_LIBRARY}
    ${ONNXRUNTIME_PROVIDERS_CUDA}
    ${OpenCV_LIBS}
    Threads::Threads
)

# Critical for runtime library finding
set_target_properties(de_perceive PROPERTIES
    BUILD_RPATH   "${ONNXRUNTIME_ROOT}/lib"
    INSTALL_RPATH "${ONNXRUNTIME_ROOT}/lib"
)

# ──────────────────────────────────────────────────────────────
# Compile & optimization flags
# ──────────────────────────────────────────────────────────────
target_compile_definitions(de_perceive
    PRIVATE
        $<$<BOOL:${DDEBUG}>:DDEBUG>
        $<$<CONFIG:DEBUG>:DEBUG>
        $<$<CONFIG:RELEASE>:RELEASE>
        __APP__VERSION__=\"${__APP__VERSION__}\"
)

target_compile_options(de_perceive
    PRIVATE
        -Wall -Wextra
        -Wno-unused-parameter
        $<$<CONFIG:DEBUG>:-g3 -Og>
        $<$<CONFIG:RELEASE>:-O3 -march=native -mtune=native>
)

# Output directory = bin/
set_target_properties(de_perceive PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/bin"
)

# Copy config
configure_file(
    de_perceive.config.module.json
    "${PROJECT_SOURCE_DIR}/bin/de_perceive.config.module.json"
    COPYONLY
)
else()
    message(STATUS "Skipping de_perceive target for RKNN build")
endif()

if(BUILD_RKNN_APP)
    set(RKNN_SOURCES
        "src/main_rknn.cpp"
        "src/de_common/de_databus/*.cpp"
        "src/de_common/helpers/*.cpp"
        "src/perceive/video.cpp"
        "src/yolo_generic_rknn/*.cpp"
    )

    file(GLOB RKNN_APP_SOURCES ${RKNN_SOURCES})

    add_executable(de_yolo_generic_rknn ${RKNN_APP_SOURCES})

    target_include_directories(de_yolo_generic_rknn
        PUBLIC
            ${CMAKE_CURRENT_SOURCE_DIR}/src
            ${OpenCV_INCLUDE_DIRS}
    )

    target_compile_definitions(de_yolo_generic_rknn
        PRIVATE
            $<$<BOOL:${DDEBUG}>:DDEBUG>
            $<$<CONFIG:DEBUG>:DEBUG>
            $<$<CONFIG:RELEASE>:RELEASE>
            __APP__VERSION__=\"${__APP__VERSION__}\"
    )

    target_compile_options(de_yolo_generic_rknn
        PRIVATE
            -Wall -Wextra
            -Wno-unused-parameter
            $<$<CONFIG:DEBUG>:-g3 -Og>
            $<$<CONFIG:RELEASE>:-O3 -march=native -mtune=native>
    )

    target_link_libraries(de_yolo_generic_rknn PRIVATE
        ${OpenCV_LIBS}
        Threads::Threads
    )

    find_path(RKNN_INCLUDE_DIR rknn_api.h
        PATHS /usr/include /usr/local/include /opt/rknpu2/include
    )

    find_library(RKNN_RUNTIME_LIBRARY NAMES rknnrt
        PATHS /usr/lib /usr/local/lib /usr/lib/aarch64-linux-gnu /opt/rknpu2/lib
    )

    if(RKNN_INCLUDE_DIR AND RKNN_RUNTIME_LIBRARY)
        target_compile_definitions(de_yolo_generic_rknn PRIVATE RKNN_RUNTIME_AVAILABLE)
        target_include_directories(de_yolo_generic_rknn PRIVATE ${RKNN_INCLUDE_DIR})
        target_link_libraries(de_yolo_generic_rknn PRIVATE ${RKNN_RUNTIME_LIBRARY})
        message(STATUS "RKNN SDK detected for de_yolo_generic_rknn")
        message(STATUS "  RKNN Include: ${RKNN_INCLUDE_DIR}")
        message(STATUS "  RKNN Library: ${RKNN_RUNTIME_LIBRARY}")
    else()
        message(WARNING "RKNN SDK not detected. de_yolo_generic_rknn will build in mock mode (no RKNN runtime).")
        if(REQUIRE_RKNN_SDK)
            message(FATAL_ERROR "REQUIRE_RKNN_SDK is ON but RKNN SDK was not found.")
        endif()
    endif()

    set_target_properties(de_yolo_generic_rknn PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/bin"
    )

    configure_file(
        de_yolo_ai_generic_rknn.config.module.json
        "${PROJECT_SOURCE_DIR}/bin/de_yolo_ai_generic_rknn.config.module.json"
        COPYONLY
    )
endif()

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
    
    # Observation-contract integration test: ONNX backend + yolo11n.onnx
    add_executable(test_perceive_obs
        test/test_perceive_obs.cpp
        src/perceive/backends/onnx/yolo_generic_detector_base.cpp
        src/perceive/backends/onnx/yolo_generic_detector_11.cpp
        src/perceive/backends/onnx/yolo_generic_detector_26.cpp
        src/perceive/backends/onnx/onnx_backend_factory.cpp
        src/de_common/helpers/helpers.cpp
    )
    target_include_directories(test_perceive_obs PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
        ${ONNXRUNTIME_INCLUDE_DIR}
    )
    target_compile_definitions(test_perceive_obs PRIVATE
        PERCEIVE_SOURCE_DIR=\"${PROJECT_SOURCE_DIR}\"
        __APP__VERSION__=\"${__APP__VERSION__}\"
    )
    target_link_libraries(test_perceive_obs PRIVATE
        ${ONNXRUNTIME_LIBRARY}
        ${ONNXRUNTIME_PROVIDERS_CUDA}
        ${OpenCV_LIBS}
        Threads::Threads
    )
    set_target_properties(test_perceive_obs PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
        BUILD_RPATH "${ONNXRUNTIME_ROOT}/lib"
    )
    add_custom_target(run_perceive_tests COMMAND test_perceive_obs DEPENDS test_perceive_obs)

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
message(STATUS "Version              : ${__APP__VERSION__}")
message(STATUS "Build RKNN app       : ${BUILD_RKNN_APP}")
message(STATUS "${Yellow}===================================================${ColourReset}")

# ──────────────────────────────────────────────────────────────
# Build success script and version management
# ──────────────────────────────────────────────────────────────
set(BUILD_SUCCESS_SCRIPT "${CMAKE_BINARY_DIR}/build_success.cmake")
file(WRITE "${BUILD_SUCCESS_SCRIPT}" "")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E echo \"\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"=========================================================================\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"BUILD COMPLETED SUCCESSFULLY\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Version: ${__APP__VERSION__}\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Build Number: ${BUILD_VERSION}\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"=========================================================================\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E echo \"\")\n")

# Write version file directly for RELEASE builds
IF(CMAKE_BUILD_TYPE MATCHES RELEASE)
    file(WRITE "${VERSION_FILE}" "${__APP__VERSION__}")
    message(STATUS "Version written to ${VERSION_FILE}: ${__APP__VERSION__}")
ENDIF()