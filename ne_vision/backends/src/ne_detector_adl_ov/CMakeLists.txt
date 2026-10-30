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
# All Deep Learning detector backend accelerated by OpenVINO.

cmake_minimum_required(VERSION 3.22.1)
project(ne_detector_adl_ov)

###################################
# Add all source and header files #
###################################

file(GLOB_RECURSE NE_DETECTOR_ADL_OV_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/*.c"
)
file(GLOB_RECURSE NE_DETECTOR_ADL_OV_HEADERS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/*.h"
)

if(NOT NE_DETECTOR_ADL_OV_SOURCES)
    message(FATAL_ERROR
        "[ne_detector_adl_ov] No implementation sources found in
        ${CMAKE_CURRENT_SOURCE_DIR}")
endif()

foreach(file ${NE_DETECTOR_ADL_OV_SOURCES} ${NE_DETECTOR_ADL_OV_HEADERS})
    message(STATUS "[ne_detector_adl_ov] Adding source/header file: ${file}")
endforeach()

#####################
# Find dependencies #
#####################

find_package(OpenVINO REQUIRED COMPONENTS Runtime)

############################
# Add backend to ne_vision #
############################

# 后端与核心共用一个编译目标，直接使用其公共头文件和参数、日志系统。
target_sources(ne_vision PRIVATE
    ${NE_DETECTOR_ADL_OV_SOURCES}
    ${NE_DETECTOR_ADL_OV_HEADERS}
)
target_include_directories(ne_vision PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(ne_vision PRIVATE
    openvino::runtime
)
