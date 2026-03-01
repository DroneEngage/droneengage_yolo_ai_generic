cmake_minimum_required(VERSION 3.10.0)

if(NOT WIN32)
  string(ASCII 27 Esc)
  SET(ColourReset "${Esc}[m")
  SET(ColourBold  "${Esc}[1m")
  SET(Red         "${Esc}[31m")
  SET(Green       "${Esc}[32m")
  SET(Yellow      "${Esc}[33m")
  SET(Blue        "${Esc}[34m")
  SET(Magenta     "${Esc}[35m")
  SET(Cyan        "${Esc}[36m")
  SET(White       "${Esc}[37m")
  SET(BoldRed     "${Esc}[1;31m")
  SET(BoldGreen   "${Esc}[1;32m")
  SET(BoldYellow  "${Esc}[1;33m")
  SET(BoldBlue    "${Esc}[1;34m")
  SET(BoldMagenta "${Esc}[1;35m")
  SET(BoldCyan    "${Esc}[1;36m")
  SET(BoldWhite   "${Esc}[1;37m")
endif()

if ( ${CMAKE_SOURCE_DIR} STREQUAL ${CMAKE_BINARY_DIR} )
message ("${Red} In-source builds not allowed! Create a build directory and run CMake from there.  ${ColourReset}")
message( FATAL_ERROR "In-source builds not allowed! Create a build directory and run CMake from there. " )
exit(1)
endif()

SET (__APP__VERSION__ "1.0.0")
add_definitions( -D__APP__VERSION__="${__APP__VERSION__}")
project(DE_YOLO_AI_GENERIC VERSION ${__APP__VERSION__})

SET (CMAKE_C_COMPILER /usr/bin/gcc)
SET (CMAKE_CXX_COMPILER /usr/bin/g++)

SET(CMAKE_CXX_STANDARD 17)
SET(CMAKE_CXX_STANDARD_REQUIRED True)

find_package(Threads REQUIRED)

find_package(OpenCV 4.5 REQUIRED)
message(STATUS "OpenCV_INCLUDE_DIRS found: ${OpenCV_INCLUDE_DIRS}")

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
SET(CMAKE_BUILD_TYPE DEBUG)
ENDIF()

message ("${Yellow}=========================================================================${ColourReset}")
message ("CMAKE_C_COMPILER: "  ${CMAKE_C_COMPILER})
message ("CMAKE_CXX_COMPILER: " ${CMAKE_CXX_COMPILER})

IF(CMAKE_BUILD_TYPE MATCHES DEBUG)
message("CMAKE_BUILD_TYPE: ${BoldYellow} DEBUG ${ColourReset}")
ELSEIF (CMAKE_BUILD_TYPE MATCHES RELEASE)
message("CMAKE_BUILD_TYPE: ${BoldGreen} RELEASE ${ColourReset}")
ENDIF()

add_compile_options(
  -Wno-return-type 
  -Wno-address-of-packed-member
  -Werror=unused-variable
  -Werror=unused-result
  $<$<CONFIG:DEBUG>:-g3>
  $<$<CONFIG:DEBUG>:-Og>
  $<$<CONFIG:RELEASE>:-O2>
  $<$<CONFIG:RELEASE>:-Werror=parentheses>
)

add_compile_definitions(
    $<$<CONFIG:DEBUG>:DEBUG>
    $<$<CONFIG:RELEASE>:RELEASE>
)

set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--no-export-dynamic")

SET(OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/bin)
file(MAKE_DIRECTORY ${OUTPUT_DIRECTORY})
SET(EXECUTABLE_OUTPUT_PATH ${OUTPUT_DIRECTORY})

file(GLOB folder_src "./src/*.cpp")
file(GLOB folder_helpers "./src/helpers/*.cpp")
file(GLOB folder_common "./src/de_common/de_databus/*.cpp")
file(GLOB folder_yolo_generic "./src/yolo_generic/*.cpp")

option(DDEBUG "Detailed Debug" OFF)

set(files ${folder_src} ${folder_common} ${folder_yolo_generic} ${folder_helpers})

include_directories(${OpenCV_INCLUDE_DIRS})

set(ONNXRUNTIME_ROOT_PATH "/home/mhefny/TDisk_6T/Work/ai_yolo/lib/onnxruntime")
include_directories(${ONNXRUNTIME_ROOT_PATH}/include)
link_directories(${ONNXRUNTIME_ROOT_PATH}/lib)

add_executable(de_yolo_generic ${files})

target_compile_definitions(de_yolo_generic PRIVATE
    $<$<BOOL:${DDEBUG}>:DDEBUG>
)

target_link_libraries(de_yolo_generic ${OpenCV_LIBS})
target_link_libraries(de_yolo_generic Threads::Threads)
target_link_libraries(de_yolo_generic onnxruntime)

set_target_properties(de_yolo_generic 
                PROPERTIES 
                    OUTPUT_NAME "de_yolo_generic"
                    SUFFIX ".so"
                )

target_compile_options(de_yolo_generic
    PRIVATE
        -Wall
        -Wno-return-type-c-linkage
)

if (DDEBUG)
    message(STATUS "${Red}Option DDEBUG is ENABLED.${ColourReset}")
endif()

configure_file(de_yolo_ai_generic.config.module.json ${OUTPUT_DIRECTORY}/de_yolo_ai_generic.config.module.json COPYONLY)

message ("${Yellow}=========================================================================${ColourReset}")
