###########################################################
##                                                       ##
##                        .                 .:-:         ##
##                       :-:              :-::           ##
##                      -----          .:---.            ##
##                    .-------.     .:-----:             ##
##                   :---------. .:-------.              ##
##                  :--------------------.               ##
##                ---------------------                  ##
##               .-------:. :---------:                  ##
##              :-----:.     .-------.                   ##
##             .:---:         .-----.                    ##
##            .:-:.             :-:                      ##
##          .-:.                 .                       ##
##         .:                                            ##
##                                                       ##
##    ███╗   ██╗███████╗██╗  ██╗████████╗    ███████╗    ##
##    ████╗  ██║██╔════╝╚██╗██╔╝╚══██╔══╝    ██╔════╝    ##
##    ██╔██╗ ██║█████╗   ╚███╔╝    ██║       █████╗      ##
##    ██║╚██╗██║██╔══╝   ██╔██╗    ██║       ██╔══╝      ##
##    ██║ ╚████║███████╗██╔╝ ██╗   ██║       ███████╗    ##
##    ╚═╝  ╚═══╝╚══════╝╚═╝  ╚═╝   ╚═╝       ╚══════╝    ##
##                                                       ##
###########################################################
##                                                       ##
## Copyright (c) 2026 XAUT NEXT-E. All Rights Reserved.  ##
## Author: ziyedeyuu@163.com (Zhaoyu Chen)               ##
## License: GPL License                                  ##
##                                                       ##
###########################################################

# Description:
# NE_HIK_DRIVER
# Hardware driver for Hikvision (MVS SDK) cameras.

cmake_minimum_required(VERSION 3.22.1)
project(ne_hik_driver)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

###################
# Find MVS SDK    #
###################

set(MVS_SDK_ROOT "/opt/MVS" CACHE PATH "Path to Hikvision MVS SDK root")

find_path(MVS_INCLUDE_DIR
    NAMES MvCameraControl.h
    PATHS "${MVS_SDK_ROOT}/include"
    REQUIRED
)

find_library(MVS_LIBRARY
    NAMES MvCameraControl
    PATHS "${MVS_SDK_ROOT}/lib/64"
          "${MVS_SDK_ROOT}/lib/aarch64"
          "${MVS_SDK_ROOT}/lib"
    REQUIRED
)

message(STATUS "[ne_hik_driver] MVS include: ${MVS_INCLUDE_DIR}")
message(STATUS "[ne_hik_driver] MVS library: ${MVS_LIBRARY}")

find_package(OpenCV REQUIRED)

###################################
# Add all source and header files #
###################################

file(GLOB_RECURSE NE_HIK_DRIVER_SOURCES
    "src/*.cpp" "src/*.c"
)

file(GLOB_RECURSE NE_HIK_DRIVER_HEADERS
    "include/*.hpp" "include/*.h"
)

foreach(file ${NE_HIK_DRIVER_SOURCES} ${NE_HIK_DRIVER_HEADERS})
    message(STATUS "[ne_hik_driver] Adding source/header file: ${file}")
endforeach()

#####################
# Build the library #
#####################

add_library(ne_hik_driver STATIC ${NE_HIK_DRIVER_SOURCES} ${NE_HIK_DRIVER_HEADERS})
target_link_libraries(ne_hik_driver PUBLIC ne_vision ${MVS_LIBRARY} ${OpenCV_LIBS})
target_compile_features(ne_hik_driver PUBLIC cxx_std_20)
target_include_directories(ne_hik_driver
    PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
    PRIVATE "${MVS_INCLUDE_DIR}"
)

# Configure the SDK install runtime path here, including downstream adapters.
# CMake infers build runtime paths from the linked SDK library.
if(APPLE)
    set(MVS_RUNTIME_DIR "/Library/Frameworks")
    if(MVS_LIBRARY MATCHES "^(.*)/[^/]+\\.framework(/.*)?$")
        set(MVS_RUNTIME_DIR "${CMAKE_MATCH_1}")
    else()
        get_filename_component(MVS_RUNTIME_DIR "${MVS_LIBRARY}" DIRECTORY)
    endif()
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    get_filename_component(MVS_RUNTIME_DIR "${MVS_LIBRARY}" DIRECTORY)
endif()

if(DEFINED MVS_RUNTIME_DIR)
    list(APPEND CMAKE_INSTALL_RPATH "${MVS_RUNTIME_DIR}")
    list(REMOVE_DUPLICATES CMAKE_INSTALL_RPATH)
    set(CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_RPATH}" PARENT_SCOPE)
endif()

#####################################
# Build and install test executable #
#####################################

message(STATUS "[ne_hik_driver] Building test executable")
add_executable(ne_hik_driver_test test/ne_hik_driver_test.cpp)
target_link_libraries(ne_hik_driver_test PRIVATE ne_hik_driver)
target_compile_features(ne_hik_driver_test PRIVATE cxx_std_20)

install(TARGETS ne_hik_driver_test RUNTIME DESTINATION bin)

install(TARGETS ${PROJECT_NAME} EXPORT ne_visionTargets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
