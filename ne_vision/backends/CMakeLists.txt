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
# Select the detector backend to compile into ne_vision.

cmake_minimum_required(VERSION 3.22.1)
project(ne_vision_backends)

####################
# Add some options #
####################

# 后端完整名称与 READEME.md 中的目录保持一致，新增后端时在此注册。
set(NE_VISION_DETECTOR_BACKENDS
    ne_detector_default
    ne_detector_adl_ov
    ne_detector_adl_trt
    ne_detector_adl_rknn
)

# 设置构建什么后端，默认使用不依赖推理框架的 ne_detector_default。
# 建议在preset里设置，更加方便
set(NE_VISION_DETECTOR_BACKEND
    "ne_detector_default"
    CACHE STRING
    "Detector backend to build (see backends/READEME.md)")

# 这个变量用于在 CMake GUI 中显示可选的后端列表，没啥用
set_property(
    CACHE
    NE_VISION_DETECTOR_BACKEND
    PROPERTY
    STRINGS
    ${NE_VISION_DETECTOR_BACKENDS})

# 看看对不对
if(NOT NE_VISION_DETECTOR_BACKEND IN_LIST NE_VISION_DETECTOR_BACKENDS)
    message(
        FATAL_ERROR
        "[ne_vision_backends] Unknown detector backend: '
        ${NE_VISION_DETECTOR_BACKEND}'. Available backends:
        ${NE_VISION_DETECTOR_BACKENDS}")
endif()

##############################
# Build the selected backend #
##############################

set(NE_VISION_BACKEND_SOURCE_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/src/${NE_VISION_DETECTOR_BACKEND}")

if(NOT EXISTS "${NE_VISION_BACKEND_SOURCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR
        "[ne_vision_backends]
        Backend CMakeLists.txt not found: ${NE_VISION_BACKEND_SOURCE_DIR}")
endif()

message(STATUS "[ne_vision_backends]
    Detector backend [${NE_VISION_DETECTOR_BACKEND}] enabled")
add_subdirectory("src/${NE_VISION_DETECTOR_BACKEND}")
