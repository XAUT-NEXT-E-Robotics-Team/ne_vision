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
# All Deep Learning detector backend for Rockchip NPU (RKNN, RK3576).
#
# 需要 rknpu2 运行时（librknnrt.so + rknn_api.h），版本与转换模型的 rknn-toolkit2 一致（2.3.0）。
# RKNN_API_ROOT 可以指向：
#   - 板子上的系统路径：/usr（include/rknn_api.h，lib/librknnrt.so）
#   - rknpu2 SDK 目录：<rknpu2>/runtime/Linux/librknn_api（include/，aarch64/librknnrt.so）

cmake_minimum_required(VERSION 3.22.1)
project(ne_detector_adl_rknn)

###################################
# Add all source and header files #
###################################

# 逐个列出，不用 GLOB_RECURSE：避免把目录里的测试代码等编进 ne_vision。
set(NE_DETECTOR_ADL_RKNN_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/ne_detector_adl_rknn.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/ne_rknn_decode.cpp"
)
set(NE_DETECTOR_ADL_RKNN_HEADERS
    "${CMAKE_CURRENT_SOURCE_DIR}/ne_detector_adl_rknn.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/ne_rknn_decode.hpp"
)

#####################
# Find dependencies #
#####################

set(RKNN_API_ROOT "/usr" CACHE PATH
    "rknpu2 runtime root containing rknn_api.h and librknnrt.so")

find_path(RKNN_API_INCLUDE_DIR rknn_api.h
    HINTS "${RKNN_API_ROOT}/include" "${RKNN_API_ROOT}"
    NO_DEFAULT_PATH)
find_library(RKNN_RT_LIBRARY rknnrt
    HINTS
        "${RKNN_API_ROOT}/lib"
        "${RKNN_API_ROOT}/aarch64"
        "${RKNN_API_ROOT}/lib/aarch64-linux-gnu"
        "${RKNN_API_ROOT}"
    NO_DEFAULT_PATH)

if(NOT RKNN_API_INCLUDE_DIR OR NOT RKNN_RT_LIBRARY)
    message(FATAL_ERROR
        "[ne_detector_adl_rknn] rknn_api.h / librknnrt.so not found under
        RKNN_API_ROOT=${RKNN_API_ROOT}. Set -DRKNN_API_ROOT=<dir>
        (e.g. /usr on the board, or <rknpu2>/runtime/Linux/librknn_api).")
endif()

message(STATUS "[ne_detector_adl_rknn] rknn_api.h: ${RKNN_API_INCLUDE_DIR}")
message(STATUS "[ne_detector_adl_rknn] librknnrt:  ${RKNN_RT_LIBRARY}")

############################
# Add backend to ne_vision #
############################

# 后端与核心共用一个编译目标。
target_sources(ne_vision PRIVATE
    ${NE_DETECTOR_ADL_RKNN_SOURCES}
    ${NE_DETECTOR_ADL_RKNN_HEADERS}
)
target_include_directories(ne_vision PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${RKNN_API_INCLUDE_DIR}"
)
# ne_vision 是静态库，直接用库文件的完整路径，下游目标（适配器）链接时也能找到。
target_link_libraries(ne_vision PRIVATE "${RKNN_RT_LIBRARY}")

# 可选：RGA 硬件做 letterbox 缩放 + BGR->RGB（librga，板子上是 librga-dev）。
# 找不到时只用 OpenCV 预处理。
find_path(RGA_INCLUDE_DIR rga/im2d.hpp HINTS "${RKNN_API_ROOT}/include")
find_library(RGA_LIBRARY rga HINTS "${RKNN_API_ROOT}/lib")
if(RGA_INCLUDE_DIR AND RGA_LIBRARY)
    message(STATUS "[ne_detector_adl_rknn] librga: ${RGA_LIBRARY} (RGA preprocessing enabled)")
    target_compile_definitions(ne_vision PRIVATE NE_RKNN_WITH_RGA)
    target_include_directories(ne_vision PRIVATE "${RGA_INCLUDE_DIR}")
    target_link_libraries(ne_vision PRIVATE "${RGA_LIBRARY}")
else()
    message(STATUS "[ne_detector_adl_rknn] librga not found, OpenCV preprocessing only")
endif()
