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
# All Deep Learning detector backend for TensorRT.

cmake_minimum_required(VERSION 3.24)
project(ne_detector_adl_trt)

###################################
# Add all source and header files #
###################################

file(GLOB_RECURSE NE_DETECTOR_ADL_TRT_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/*.c"
)
file(GLOB_RECURSE NE_DETECTOR_ADL_TRT_HEADERS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/*.h"
)

if(NOT NE_DETECTOR_ADL_TRT_SOURCES)
    message(FATAL_ERROR
        "[ne_detector_adl_trt] No implementation sources found in
        ${CMAKE_CURRENT_SOURCE_DIR}")
endif()

foreach(file ${NE_DETECTOR_ADL_TRT_SOURCES} ${NE_DETECTOR_ADL_TRT_HEADERS})
    message(STATUS "[ne_detector_adl_trt] Adding source/header file: ${file}")
endforeach()

##################################
# CUDA and TensorRT dependencies #
##################################

# 加载TRT，这里使用了 CMake 的模块模式，查找模块位于 cmake/FindTensorRT.cmake。
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(TensorRT MODULE REQUIRED)

# 加载cuda
find_package(CUDAToolkit REQUIRED)

####################
# Build CUDA along #
####################

# CUDA 编译器未必支持所有的 C++ 标准，最好单独编译
# OBJECT 这里不真实生产一个库，而是直接将编译结果链接到 ne_vision 目标中。
add_library(ne_detector_adl_trt_cuda OBJECT
    "${CMAKE_CURRENT_SOURCE_DIR}/preprocess.cu"
)

set_target_properties(ne_detector_adl_trt_cuda PROPERTIES
    CUDA_STANDARD 17
    CUDA_STANDARD_REQUIRED ON
    CUDA_ARCHITECTURES native # 自动检测CUDA架构
    POSITION_INDEPENDENT_CODE ON
)

#添加必要的头文件依赖
target_include_directories(ne_detector_adl_trt_cuda PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    ${OpenCV_INCLUDE_DIRS}
)

# 添加CUDA
target_link_libraries(ne_detector_adl_trt_cuda PRIVATE_HEADER
    CUDA::cudart
)

############################
# Add backend to ne_vision #
############################

# 后端与核心共用一个编译目标。
target_sources(ne_vision PRIVATE
    ${NE_DETECTOR_ADL_TRT_SOURCES}
    ${NE_DETECTOR_ADL_TRT_HEADERS}
    $<TARGET_OBJECTS:ne_detector_adl_trt_cuda>
)

target_include_directories(ne_vision PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")

target_link_libraries(ne_vision PRIVATE 
    TensorRT::nvinfer
    CUDA::cudart
)