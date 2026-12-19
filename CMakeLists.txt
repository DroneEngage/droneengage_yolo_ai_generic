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
set(MAJOR_VERSION 2)
set(MINOR_VERSION 0)
set(BUGFIX_VERSION 6)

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
option(DE_ANDROID   "Build de_perceive as an Android shared library" OFF)
option(USE_ONNX_GPU "Enable ONNX Runtime CUDA support" ON)
option(DDEBUG       "Enable detailed debug output"     OFF)
option(BUILD_TESTS  "Build test binaries"             OFF)
option(REQUIRE_RKNN_SDK "Fail build when RKNN SDK is missing" OFF)
# TEST_MODE: hardware/external-feed backends compiled out. Defaults ON on
# non-ARM hosts (x86 dev machines) like the old module's TEST_MODE_NO_HAILO_LINK.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm)")
    set(TEST_MODE_DEFAULT OFF)
else()
    set(TEST_MODE_DEFAULT ON)
endif()
option(TEST_MODE "Compile out the hailo + imx500_udp + rknn perceive backends" ${TEST_MODE_DEFAULT})
option(PERCEIVE_BACKEND_ONNX "Build the onnx backend (needs ONNX Runtime)" ON)
# AN-0203: the litert backend compiles always - LiteRT headers are vendored
# under src/perceive/backends/litert/include and libLiteRt.so is dlopen'd at
# run time, so hosts without LiteRT still build and start the module.
option(PERCEIVE_BACKEND_LITERT "Build the litert backend (LiteRT C API, dlopen'd)" ON)
option(PERCEIVE_BACKEND_IMX500_UDP "Build the imx500_udp backend (UDP detections in, no video)" ON)
option(PERCEIVE_BACKEND_HAILO "Build the hailo backend (auto-skipped when HailoRT is absent)" ON)
option(REQUIRE_HAILO_RT "Fail build when HailoRT (hailo backend) is missing" OFF)
option(PERCEIVE_BACKEND_RKNN "Build the rknn backend (auto-skipped when the RKNN SDK is absent)" ON)
option(DE_SIM_BUILD "Also build de_perceive_sim, the sim-mode perceive module" OFF)

# CA-0107: an ARM release build must run on every supported board, and
# Pi 4 (Cortex-A72) is the oldest - target it instead of the build host.
# -march=native on the Pi 5 build host emits ARMv8.1 LSE atomics
# (ldaddal) that SIGILL on Pi 4; -mno-outline-atomics also keeps gcc
# from calling libgcc's LSE-dispatch helpers, so no LSE encoding ships
# in the binary at all. Non-ARM release binaries only ever run where
# they were built, so -march=native stays there.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm)")
    set(DE_RELEASE_ARCH_FLAGS -mcpu=cortex-a72 -mno-outline-atomics)
else()
    set(DE_RELEASE_ARCH_FLAGS -march=native -mtune=native)
endif()

# ──────────────────────────────────────────────────────────────
# Android shared-library build (AN-0200)
# ──────────────────────────────────────────────────────────────
# Gradle drives this file through deNative/src/main/cpp/CMakeLists.txt with
# -DDE_ANDROID=ON -DDE_THIRDPARTY_DIR=<deNative third_party out>/<abi>. The
# phone build is onnx-only: frames arrive over the frame bus, the other
# backends are compiled out via TEST_MODE.
if(DE_ANDROID)
    set(DE_THIRDPARTY_DIR "" CACHE PATH "deNative third_party out/<abi> directory")
    if(NOT DE_THIRDPARTY_DIR)
        message(FATAL_ERROR "${Red}DE_ANDROID requires -DDE_THIRDPARTY_DIR=<third_party out>/<abi>${ColourReset}")
    endif()
    set(OpenCV_DIR ${DE_THIRDPARTY_DIR}/opencv/sdk/native/jni/abi-${ANDROID_ABI})
    set(ONNXRUNTIME_ROOT ${DE_THIRDPARTY_DIR} CACHE PATH "ONNX Runtime install root" FORCE)
    # The NDK toolchain restricts find_path/find_library to the sysroot, so
    # seed the results directly (the same way deNative seeds curl/OpenSSL).
    set(ONNXRUNTIME_INCLUDE_DIR ${DE_THIRDPARTY_DIR}/include CACHE PATH "" FORCE)
    set(ONNXRUNTIME_LIBRARY ${DE_THIRDPARTY_DIR}/lib/libonnxruntime.so CACHE FILEPATH "" FORCE)
    # AN-0203: LiteRT from the Google Maven AARs vendored by
    # deNative/third_party/build_deps.sh (litert + litert-gpu, version in
    # versions.env; headers stay vendored in src/perceive/backends/litert).
    set(LITERT_LIBRARY ${DE_THIRDPARTY_DIR}/lib/libLiteRt.so CACHE FILEPATH "" FORCE)
    set(LITERT_GPU_ACCELERATOR_LIBRARY ${DE_THIRDPARTY_DIR}/lib/libLiteRtClGlAccelerator.so CACHE FILEPATH "" FORCE)
    set(TEST_MODE ON)
    set(USE_ONNX_GPU OFF)
endif()

# ──────────────────────────────────────────────────────────────
# Perceive backend availability
# ──────────────────────────────────────────────────────────────
# TEST_MODE forces the hardware/external-feed backends out so the module
# builds on x86 and test hosts.
if(TEST_MODE)
    set(PERCEIVE_BACKEND_IMX500_UDP OFF)
    set(PERCEIVE_BACKEND_HAILO OFF)
    set(PERCEIVE_BACKEND_RKNN OFF)
    message(STATUS "${Yellow}TEST_MODE: hailo + imx500_udp + rknn backends compiled out.${ColourReset}")
else()
    # imx500_udp is portable (plain UDP sockets); default ON.
    # hailo compiles only when HailoRT headers+lib are present; the
    # PERCEIVE_BACKEND_HAILO switch can still force it off even then.
    if(PERCEIVE_BACKEND_HAILO)
        find_path(HAILORT_INCLUDE_DIR hailo/hailort.hpp)
        find_library(HAILORT_LIBRARY NAMES hailort)
    endif()

    if(PERCEIVE_BACKEND_HAILO AND HAILORT_INCLUDE_DIR AND HAILORT_LIBRARY)
        message(STATUS "HailoRT found - 'hailo' backend enabled")
        message(STATUS "  Include: ${HAILORT_INCLUDE_DIR}")
        message(STATUS "  Lib:     ${HAILORT_LIBRARY}")
    else()
        set(PERCEIVE_BACKEND_HAILO OFF)
        message(STATUS "HailoRT not found - 'hailo' backend excluded")
        if(REQUIRE_HAILO_RT)
            message(FATAL_ERROR "REQUIRE_HAILO_RT is ON but HailoRT was not found.")
        endif()
    endif()

    # rknn compiles only when the RKNN SDK (rknn_api.h + librknnrt) is
    # present; the PERCEIVE_BACKEND_RKNN switch can still force it off.
    # RKNN_SDK_ROOT (cache var or env) points at a non-standard SDK install
    # (e.g. an SDK copied next to the repo for a syntax check).
    if(PERCEIVE_BACKEND_RKNN)
        if(NOT RKNN_SDK_ROOT AND DEFINED ENV{RKNN_SDK_ROOT})
            set(RKNN_SDK_ROOT "$ENV{RKNN_SDK_ROOT}")
        endif()
        find_path(RKNN_INCLUDE_DIR rknn_api.h
            PATHS ${RKNN_SDK_ROOT}/include /usr/include /usr/local/include /opt/rknpu2/include
        )
        find_library(RKNN_RUNTIME_LIBRARY NAMES rknnrt
            PATHS ${RKNN_SDK_ROOT}/lib /usr/lib /usr/local/lib /usr/lib/aarch64-linux-gnu /opt/rknpu2/lib
        )
    endif()

    if(PERCEIVE_BACKEND_RKNN AND RKNN_INCLUDE_DIR AND RKNN_RUNTIME_LIBRARY)
        message(STATUS "RKNN SDK found - 'rknn' backend enabled")
        message(STATUS "  Include: ${RKNN_INCLUDE_DIR}")
        message(STATUS "  Lib:     ${RKNN_RUNTIME_LIBRARY}")
    else()
        set(PERCEIVE_BACKEND_RKNN OFF)
        message(STATUS "RKNN SDK not found - 'rknn' backend excluded")
        if(REQUIRE_RKNN_SDK)
            message(FATAL_ERROR "REQUIRE_RKNN_SDK is ON but the RKNN SDK was not found.")
        endif()
    endif()
endif()

# ──────────────────────────────────────────────────────────────
# Dependencies
# ──────────────────────────────────────────────────────────────
# Hosts on CMake >=3.27 lose FindCUDA (CMP0146=NEW) while the installed
# OpenCVConfig.cmake still calls find_package(CUDA). Keep the legacy
# module reachable so the Linux build configures; no effect where the
# policy does not exist (old cmake) or on the Android build (no CUDA).
if(POLICY CMP0146)
    cmake_policy(SET CMP0146 OLD)
endif()
find_package(Threads REQUIRED)
find_package(OpenCV 4 REQUIRED)

message(STATUS "OpenCV version: ${OpenCV_VERSION}")
message(STATUS "OpenCV include dirs: ${OpenCV_INCLUDE_DIRS}")

# ──────────────────────────────────────────────────────────────
# ONNX Runtime (force 1.18.1 GPU for CUDA 11.8) - only for ONNX app
# ──────────────────────────────────────────────────────────────
if(PERCEIVE_BACKEND_ONNX)
set(ONNXRUNTIME_ROOT "/opt/onnxruntime-gpu-1.18.1" CACHE PATH "ONNX Runtime install root")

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

if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
    set(ONNXRUNTIME_FOUND TRUE)
    add_compile_definitions(ONNX_RUNTIME_AVAILABLE)
    if(ONNXRUNTIME_PROVIDERS_CUDA)
        add_compile_definitions(USE_ONNX_GPU)
        message(STATUS "  CUDA EP: ${ONNXRUNTIME_PROVIDERS_CUDA}")
    endif()
    message(STATUS "Using ONNX Runtime at: ${ONNXRUNTIME_ROOT}")
    message(STATUS "  Include: ${ONNXRUNTIME_INCLUDE_DIR}")
    message(STATUS "  Lib:     ${ONNXRUNTIME_LIBRARY}")
else()
    message(FATAL_ERROR "ONNX Runtime not found in ${ONNXRUNTIME_ROOT} (set ONNXRUNTIME_ROOT or PERCEIVE_BACKEND_ONNX=OFF)")
endif()
else()
    message(STATUS "Skipping ONNX Runtime ('onnx' backend disabled)")
endif()

# ──────────────────────────────────────────────────────────────
# Sources (non-recursive GLOB – fast & reliable)
# -------------------------------------------------
file(GLOB ALL_SOURCES
    "src/*.cpp"
    "src/de_common/de_databus/*.cpp"
    "src/de_common/de_framebus/*.cpp"
    "src/de_common/helpers/*.cpp"
    "src/perceive/*.cpp"
)

# main_sim.cpp is the sim-only entry point; the production file list must
# not see it (its DE_EXPECT_SIM(true) marks the boundary if it is).
# frame_bus_test_producer.cpp is a standalone CLI - it carries its own
# main() and must stay out of the module link.
# The glob may store the path in a form list(REMOVE_ITEM) does not match
# literally, so filter on the file name suffix.
list(FILTER ALL_SOURCES EXCLUDE REGEX "main_sim\\.cpp$")
list(FILTER ALL_SOURCES EXCLUDE REGEX "frame_bus_test_producer\\.cpp$")
file(GLOB DE_SIM_SOURCES "src/de_common/de_sim/*.cpp")

if(PERCEIVE_BACKEND_ONNX)
    file(GLOB ONNX_SOURCES "src/perceive/backends/onnx/*.cpp")
    list(APPEND ALL_SOURCES ${ONNX_SOURCES})
endif()

if(PERCEIVE_BACKEND_LITERT)
    file(GLOB LITERT_SOURCES "src/perceive/backends/litert/*.cpp")
    list(APPEND ALL_SOURCES ${LITERT_SOURCES})
endif()

# Perceive backends gated by availability/TEST_MODE
if(PERCEIVE_BACKEND_IMX500_UDP)
    file(GLOB IMX500_UDP_SOURCES "src/perceive/backends/imx500_udp/*.cpp")
    list(APPEND ALL_SOURCES ${IMX500_UDP_SOURCES})
endif()
if(PERCEIVE_BACKEND_HAILO)
    file(GLOB HAILO_SOURCES "src/perceive/backends/hailo/*.cpp")
    list(APPEND ALL_SOURCES ${HAILO_SOURCES})
endif()
if(PERCEIVE_BACKEND_RKNN)
    file(GLOB RKNN_SOURCES "src/perceive/backends/rknn/*.cpp")
    list(APPEND ALL_SOURCES ${RKNN_SOURCES})
endif()

# src/helpers/* are stale copies of de_common helpers - the de_common
# versions above win (newer: unix-socket fallback, monotonic clock)
list(FILTER ALL_SOURCES EXCLUDE REGEX ".*src/helpers/.*\\.cpp$")

set(SOURCES ${ALL_SOURCES})

# ──────────────────────────────────────────────────────────────
# Target – SHARED library (.so)
# ──────────────────────────────────────────────────────────────
# de_perceive: built whenever at least one perceive backend is enabled.
# ──────────────────────────────────────────────────────────────
if(PERCEIVE_BACKEND_ONNX OR PERCEIVE_BACKEND_LITERT OR PERCEIVE_BACKEND_IMX500_UDP OR PERCEIVE_BACKEND_HAILO OR PERCEIVE_BACKEND_RKNN)
if(DE_ANDROID)
# AN-0200: on Android the module is a shared library libde_perceive.so.
# libde_host dlopen's it inside the :de_perceive process and drives it
# through de_module_main / de_module_request_stop (src/main.cpp) - the
# same hosting contract de_comm / de_mavlink use.
add_library(de_perceive SHARED ${SOURCES})
set_target_properties(de_perceive PROPERTIES CXX_VISIBILITY_PRESET hidden)
else()
add_executable(de_perceive ${SOURCES})
endif()

target_include_directories(de_perceive
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
        ${ONNXRUNTIME_INCLUDE_DIR}
)

# Link them (very important – providers_cuda must be explicit)
target_link_libraries(de_perceive PRIVATE
    ${OpenCV_LIBS}
    Threads::Threads
)
if(PERCEIVE_BACKEND_ONNX)
    # DE-0130: libonnxruntime is dlopen'd at run time by the onnx backend
    # (onnx_runtime_loader.cpp), never linked - the module must start on
    # units that run hailo/rknn/imx500_udp without ONNX Runtime installed.
    # DE_ONNXRUNTIME_LIB sets an explicit library path on such hosts.
    target_link_libraries(de_perceive PRIVATE ${CMAKE_DL_LIBS})
    if(DE_ANDROID)
        # On Android the ONNX Runtime Mobile .so must be packaged into the
        # APK - a DT_NEEDED entry is how Gradle picks it up. The loader's
        # dlopen("libonnxruntime.so") then resolves the already-loaded
        # library, so run-time behavior stays identical.
        target_link_libraries(de_perceive PRIVATE ${ONNXRUNTIME_LIBRARY})
    endif()
endif()

if(DE_ANDROID)
    target_link_libraries(de_perceive PRIVATE log)
    # pthread_setschedprio needs API 28; minSdk is lower - no-op it the same
    # way de_comm and de_mavlink do.
    target_compile_options(de_perceive PRIVATE "-Dpthread_setschedprio(t,p)=0")
endif()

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
        $<$<BOOL:${TEST_MODE}>:TEST_MODE>
        $<$<BOOL:${PERCEIVE_BACKEND_ONNX}>:PERCEIVE_BACKEND_ONNX>
        $<$<BOOL:${PERCEIVE_BACKEND_LITERT}>:PERCEIVE_BACKEND_LITERT>
        $<$<BOOL:${PERCEIVE_BACKEND_IMX500_UDP}>:PERCEIVE_BACKEND_IMX500_UDP>
        $<$<BOOL:${PERCEIVE_BACKEND_HAILO}>:PERCEIVE_BACKEND_HAILO>
        $<$<BOOL:${PERCEIVE_BACKEND_RKNN}>:PERCEIVE_BACKEND_RKNN>
        $<$<BOOL:${DE_ANDROID}>:DE_ANDROID>
        __APP__VERSION__=\"${__APP__VERSION__}\"
)

if(PERCEIVE_BACKEND_LITERT)
    # Vendored LiteRT C API headers (Apache-2.0, see the dir README).
    target_include_directories(de_perceive PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/perceive/backends/litert/include
    )
    target_link_libraries(de_perceive PRIVATE ${CMAKE_DL_LIBS})
    if(DE_ANDROID)
        # The litert backend dlopen's libLiteRt.so; the DT_NEEDED entry is
        # what makes Gradle package it into the APK (same as
        # libonnxruntime). The GPU accelerator is itself dlopen'd by
        # libLiteRt when kLiteRtHwAcceleratorGpu is requested - it has no
        # referenced symbols, so --no-as-needed keeps its DT_NEEDED entry
        # and the APK carries it too.
        target_link_libraries(de_perceive PRIVATE
            ${LITERT_LIBRARY}
            -Wl,--no-as-needed
            ${LITERT_GPU_ACCELERATOR_LIBRARY}
            -Wl,--as-needed
        )
    endif()
endif()

if(PERCEIVE_BACKEND_HAILO)
    target_include_directories(de_perceive PRIVATE ${HAILORT_INCLUDE_DIR})
    target_link_libraries(de_perceive PRIVATE ${HAILORT_LIBRARY})
endif()

if(PERCEIVE_BACKEND_RKNN)
    target_include_directories(de_perceive PRIVATE ${RKNN_INCLUDE_DIR})
    target_link_libraries(de_perceive PRIVATE ${RKNN_RUNTIME_LIBRARY})
endif()

target_compile_options(de_perceive
    PRIVATE
        -Wall -Wextra
        -Wno-unused-parameter
        $<$<CONFIG:DEBUG>:-g3 -Og>
        $<$<CONFIG:RELEASE>:-O3>
        "$<$<AND:$<CONFIG:RELEASE>,$<NOT:$<BOOL:${DE_ANDROID}>>>:${DE_RELEASE_ARCH_FLAGS}>"
)

# Output directory = bin/ (Linux only - Gradle owns Android outputs)
if(NOT DE_ANDROID)
set_target_properties(de_perceive PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/bin"
)

# Copy config
configure_file(
    de_perceive.config.module.json
    "${PROJECT_SOURCE_DIR}/bin/de_perceive.config.module.json"
    COPYONLY
)
endif()

# ──────────────────────────────────────────────────────────────
# Target – de_perceive_sim (DE-0271)
# ──────────────────────────────────────────────────────────────
# The sim build: same sources plus the sim entry point and the de_common
# sim layer, with DE_SIM_BUILD=1 and PERCEIVE_BACKEND_SIM scoped to this
# target only. Linux only - Gradle owns the Android build.
if(DE_SIM_BUILD AND NOT DE_ANDROID)

add_executable(de_perceive_sim
    ${SOURCES}
    ${DE_SIM_SOURCES}
    "${CMAKE_CURRENT_SOURCE_DIR}/src/main_sim.cpp"
)

target_include_directories(de_perceive_sim
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
        ${ONNXRUNTIME_INCLUDE_DIR}
)

target_link_libraries(de_perceive_sim PRIVATE
    ${OpenCV_LIBS}
    Threads::Threads
    # libonnxruntime and libLiteRt are dlopen'd at run time, never linked.
    ${CMAKE_DL_LIBS}
)

if(PERCEIVE_BACKEND_LITERT)
    target_include_directories(de_perceive_sim PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/perceive/backends/litert/include
    )
endif()

if(PERCEIVE_BACKEND_HAILO)
    target_include_directories(de_perceive_sim PRIVATE ${HAILORT_INCLUDE_DIR})
    target_link_libraries(de_perceive_sim PRIVATE ${HAILORT_LIBRARY})
endif()

if(PERCEIVE_BACKEND_RKNN)
    target_include_directories(de_perceive_sim PRIVATE ${RKNN_INCLUDE_DIR})
    target_link_libraries(de_perceive_sim PRIVATE ${RKNN_RUNTIME_LIBRARY})
endif()

target_compile_definitions(de_perceive_sim
    PRIVATE
        DE_SIM_BUILD=1
        PERCEIVE_BACKEND_SIM
        $<$<BOOL:${DDEBUG}>:DDEBUG>
        $<$<CONFIG:DEBUG>:DEBUG>
        $<$<CONFIG:RELEASE>:RELEASE>
        $<$<BOOL:${TEST_MODE}>:TEST_MODE>
        $<$<BOOL:${PERCEIVE_BACKEND_ONNX}>:PERCEIVE_BACKEND_ONNX>
        $<$<BOOL:${PERCEIVE_BACKEND_LITERT}>:PERCEIVE_BACKEND_LITERT>
        $<$<BOOL:${PERCEIVE_BACKEND_IMX500_UDP}>:PERCEIVE_BACKEND_IMX500_UDP>
        $<$<BOOL:${PERCEIVE_BACKEND_HAILO}>:PERCEIVE_BACKEND_HAILO>
        $<$<BOOL:${PERCEIVE_BACKEND_RKNN}>:PERCEIVE_BACKEND_RKNN>
        __APP__VERSION__=\"${__APP__VERSION__}\"
)

target_compile_options(de_perceive_sim
    PRIVATE
        -Wall -Wextra
        -Wno-unused-parameter
        $<$<CONFIG:DEBUG>:-g3 -Og>
        $<$<CONFIG:RELEASE>:-O3>
        "$<$<CONFIG:RELEASE>:${DE_RELEASE_ARCH_FLAGS}>"
)

set_target_properties(de_perceive_sim PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/bin"
    BUILD_RPATH   "${ONNXRUNTIME_ROOT}/lib"
    INSTALL_RPATH "${ONNXRUNTIME_ROOT}/lib"
)

endif()
else()
    message(STATUS "Skipping de_perceive target (no perceive backend enabled)")
endif()

# The rknn variant config is still copied next to the binary when the rknn
# backend is built; it is a de_perceive config with "backend": "rknn".
if(PERCEIVE_BACKEND_RKNN)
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

if(PERCEIVE_BACKEND_ONNX)
    if(ONNXRUNTIME_PROVIDERS_CUDA)
    # Test CUDA binary (only meaningful when the CUDA provider lib exists)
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
    endif()
    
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
        src/perceive/backends/onnx/onnx_runtime_loader.cpp
        src/perceive/video.cpp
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
    # dlopen'd like de_perceive - the obs test exercises the same
    # lazy-load path instead of linking libonnxruntime directly.
    target_link_libraries(test_perceive_obs PRIVATE
        ${OpenCV_LIBS}
        Threads::Threads
        ${CMAKE_DL_LIBS}
    )
    set_target_properties(test_perceive_obs PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
        BUILD_RPATH "${ONNXRUNTIME_ROOT}/lib"
    )
    add_custom_target(run_perceive_tests COMMAND test_perceive_obs DEPENDS test_perceive_obs)
endif() # PERCEIVE_BACKEND_ONNX

if(PERCEIVE_BACKEND_ONNX AND PERCEIVE_BACKEND_LITERT)
    # AN-0203: onnx/litert parity test - same classes and boxes (IoU>=0.9)
    # on test-image-640x640, plus the tflite package load. libLiteRt.so is
    # dlopen'd; DE_LITERT_LIB points it at the ai-edge-litert wheel's lib.
    add_executable(test_perceive_litert_obs
        test/test_perceive_litert_obs.cpp
        src/perceive/backends/onnx/yolo_generic_detector_base.cpp
        src/perceive/backends/onnx/yolo_generic_detector_11.cpp
        src/perceive/backends/onnx/yolo_generic_detector_26.cpp
        src/perceive/backends/onnx/onnx_backend_factory.cpp
        src/perceive/backends/onnx/onnx_runtime_loader.cpp
        src/perceive/backends/litert/litert_backend.cpp
        src/perceive/backends/litert/litert_runtime_loader.cpp
        src/perceive/video.cpp
        src/de_common/helpers/helpers.cpp
    )
    target_include_directories(test_perceive_litert_obs PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_CURRENT_SOURCE_DIR}/src/perceive/backends/litert/include
        ${OpenCV_INCLUDE_DIRS}
        ${ONNXRUNTIME_INCLUDE_DIR}
    )
    target_compile_definitions(test_perceive_litert_obs PRIVATE
        PERCEIVE_SOURCE_DIR=\"${PROJECT_SOURCE_DIR}\"
        __APP__VERSION__=\"${__APP__VERSION__}\"
    )
    target_link_libraries(test_perceive_litert_obs PRIVATE
        ${OpenCV_LIBS}
        Threads::Threads
        ${CMAKE_DL_LIBS}
    )
    set_target_properties(test_perceive_litert_obs PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
        BUILD_RPATH "${ONNXRUNTIME_ROOT}/lib"
    )
endif() # PERCEIVE_BACKEND_ONNX AND PERCEIVE_BACKEND_LITERT

if(PERCEIVE_BACKEND_RKNN)
    # Observation-contract integration test: rknn backend + a .rknn model.
    # Hardware-gated: needs the Rockchip NPU driver + librknnrt at runtime.
    add_executable(test_perceive_rknn_obs
        test/test_perceive_rknn_obs.cpp
        src/perceive/backends/rknn/rknn_backend.cpp
        src/de_common/helpers/helpers.cpp
    )
    target_include_directories(test_perceive_rknn_obs PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
        ${RKNN_INCLUDE_DIR}
    )
    target_compile_definitions(test_perceive_rknn_obs PRIVATE
        PERCEIVE_BACKEND_RKNN
        PERCEIVE_SOURCE_DIR=\"${PROJECT_SOURCE_DIR}\"
        __APP__VERSION__=\"${__APP__VERSION__}\"
    )
    target_link_libraries(test_perceive_rknn_obs PRIVATE
        ${RKNN_RUNTIME_LIBRARY}
        ${OpenCV_LIBS}
        Threads::Threads
    )
    set_target_properties(test_perceive_rknn_obs PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
    )
endif() # PERCEIVE_BACKEND_RKNN

    # GL-0477: repeated Android START state reset (pure - no backend, no device)
    add_executable(test_module_run_state
        test/test_module_run_state.cpp
    )
    target_include_directories(test_module_run_state PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    set_target_properties(test_module_run_state PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
    )

    # hailo NMS-output -> obs builder test (pure header path, no HailoRT needed)
    add_executable(test_perceive_hailo_obs
        test/test_perceive_hailo_obs.cpp
    )
    target_include_directories(test_perceive_hailo_obs PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    target_compile_definitions(test_perceive_hailo_obs PRIVATE
        __APP__VERSION__=\"${__APP__VERSION__}\"
    )
    set_target_properties(test_perceive_hailo_obs PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
    )

    # imx500_udp backend test: recorded wire packet -> obs (loopback socket)
    add_executable(test_perceive_imx500_udp
        test/test_perceive_imx500_udp.cpp
        src/perceive/backends/imx500_udp/imx500_udp_receiver.cpp
        src/perceive/backends/imx500_udp/imx500_udp_backend.cpp
        src/de_common/helpers/helpers.cpp
    )
    target_include_directories(test_perceive_imx500_udp PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
    )
    target_compile_definitions(test_perceive_imx500_udp PRIVATE
        __APP__VERSION__=\"${__APP__VERSION__}\"
    )
    target_link_libraries(test_perceive_imx500_udp PRIVATE
        Threads::Threads
    )
    set_target_properties(test_perceive_imx500_udp PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
    )

    # MP-0215: the perceive advert + configure/restore contract (pure -
    # no backend, no ONNX)
    add_executable(test_perceive_capabilities
        test/test_perceive_capabilities.cpp
        src/de_common/de_databus/cap_schema.cpp
    )
    target_include_directories(test_perceive_capabilities PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    target_compile_definitions(test_perceive_capabilities PRIVATE
        __APP__VERSION__=\"${__APP__VERSION__}\"
    )
    set_target_properties(test_perceive_capabilities PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
    )

    # AN-0202: the thermal governor step/hysteresis logic + the degraded
    # fact against the advert's event schema (pure - no device)
    add_executable(test_perceive_thermal
        test/test_perceive_thermal.cpp
        src/perceive/thermal_governor.cpp
        src/de_common/de_databus/cap_schema.cpp
    )
    target_include_directories(test_perceive_thermal PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    target_compile_definitions(test_perceive_thermal PRIVATE
        __APP__VERSION__=\"${__APP__VERSION__}\"
    )
    set_target_properties(test_perceive_thermal PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_SOURCE_DIR}/test"
    )

    foreach(perceive_test test_perceive_capabilities test_perceive_thermal)
        add_custom_command(TARGET ${perceive_test} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_FILE:${perceive_test}>
                ${CMAKE_BINARY_DIR}/${perceive_test}
        )
    endforeach()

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
message(STATUS "TEST_MODE            : ${TEST_MODE}")
message(STATUS "DE_SIM_BUILD         : ${DE_SIM_BUILD}")
message(STATUS "Backend litert       : ${PERCEIVE_BACKEND_LITERT}")
message(STATUS "Backend imx500_udp   : ${PERCEIVE_BACKEND_IMX500_UDP}")
message(STATUS "Backend hailo        : ${PERCEIVE_BACKEND_HAILO}")
message(STATUS "Backend rknn         : ${PERCEIVE_BACKEND_RKNN}")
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