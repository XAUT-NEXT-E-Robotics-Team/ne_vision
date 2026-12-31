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
# NE_VISION_BULDER 
# Just a building manager.

cmake_minimum_required(VERSION 3.22.1)
project(ne_vision_builder)

if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
  set(CMAKE_INSTALL_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/install" CACHE PATH
      "Installation prefix" FORCE)
endif()

#######################
# Some basic settings #
#######################
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

####################
# Add some options #
####################

# 是否开启以下这些内容的编译

option(DRIVER_ENABLE_NE_SERIAL_DRIVER "Enable serial driver" OFF)
option(DRIVER_ENABLE_NE_HIK_DRIVER "Enable Hikvision camera driver (requires MVS SDK)" OFF)

option(ADAPTER_ENABLE_NE_VISION_GD "Enable Godot Extension adapter" OFF)
option(ADAPTER_ENABLE_NE_VISION_REALITY "Enable Reality hardware adapter" OFF)
option(NV_ENABLE_RERUN "Enable Rerun debug backend" ON)

#####################################
# Enable CUDA If it can be compiled #
#####################################

include(CheckLanguage)

# 探测当前环境能否启用 CUDA。
check_language(CUDA)

if(CMAKE_CUDA_COMPILER)
    enable_language(CUDA)
    message(STATUS
        "[ne_vision_builder] CUDA enabled: ${CMAKE_CUDA_COMPILER}"
    )
else()
    message(STATUS
        "[ne_vision_builder] CUDA compiler unavailable, skipping CUDA"
    )
endif()

##############################
# Build ne_vision main model #
##############################
message(STATUS "[ne_vision_builder] Adding ne_vision core library")
add_subdirectory(ne_vision)

#################
# Build drivers #
#################

if(DRIVER_ENABLE_NE_SERIAL_DRIVER)
    message(STATUS "[ne_vision_builder] Driver [ne_serial_driver] enabled")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/drivers/ne_serial_driver/CMakeLists.txt")
        add_subdirectory(drivers/ne_serial_driver)
    else()
        message(WARNING "[ne_vision_builder] drivers/ne_serial_driver directory not found, skipping...")
    endif()
endif()

if(DRIVER_ENABLE_NE_HIK_DRIVER)
    message(STATUS "[ne_vision_builder] Driver [ne_hik_driver] enabled")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/drivers/ne_hik_driver/CMakeLists.txt")
        add_subdirectory(drivers/ne_hik_driver)
    else()
        message(WARNING "[ne_vision_builder] drivers/ne_hik_driver directory not found, skipping...")
    endif()
endif()

##################
# Build adapters #
##################
if(ADAPTER_ENABLE_NE_VISION_GD)
    message(STATUS "[ne_vision_builder] Adapter [ne_vision_gd] enabled")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/adapters/ne_vision_gd/CMakeLists.txt")
        add_subdirectory(adapters/ne_vision_gd)
    else()
        message(WARNING "[ne_vision_builder] adapters/ne_vision_gd directory not found, skipping...")
    endif()
endif()

if(ADAPTER_ENABLE_NE_VISION_REALITY)
    message(STATUS "[ne_vision_builder] Adapter [ne_vision_reality] enabled")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/adapters/ne_vision_reality/CMakeLists.txt")
        add_subdirectory(adapters/ne_vision_reality)
    else()
        message(WARNING "[ne_vision_builder] adapters/ne_vision_reality directory not found, skipping...")
    endif()
endif()

# 导出静态库及传递依赖，复用 Rerun 和 yaml-cpp 各自的安装目标。
include(CMakePackageConfigHelpers)
set(config_dir lib/cmake/ne_vision)
configure_package_config_file(cmake/ne_visionConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/ne_visionConfig.cmake"
    INSTALL_DESTINATION "${config_dir}")
install(EXPORT ne_visionTargets NAMESPACE ne_vision:: DESTINATION "${config_dir}")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/ne_visionConfig.cmake" DESTINATION "${config_dir}")
if(NE_VISION_DETECTOR_BACKEND STREQUAL "ne_detector_adl_trt")
    install(FILES ne_vision/backends/src/ne_detector_adl_trt/cmake/FindTensorRT.cmake
            DESTINATION "${config_dir}")
endif()

# 按需构建无硬件的网页调试协议测试程序。
add_executable(nv_web_probe EXCLUDE_FROM_ALL web/tests/producer.cpp)
target_link_libraries(nv_web_probe PRIVATE ne_vision)

# === [AI实现] 开始 ===
# 离线回归测试按需启用，默认构建不依赖 GTest。
option(NV_BUILD_TRACKING_TESTS "Build offline tracking tests" OFF)
if(NV_BUILD_TRACKING_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)
    add_executable(nv_tracking_tests tests/test_tracking.cpp)
    target_link_libraries(nv_tracking_tests PRIVATE ne_vision GTest::gtest_main)
    if(TARGET ne_hik_driver)
        target_link_libraries(nv_tracking_tests PRIVATE ne_hik_driver)
        target_include_directories(nv_tracking_tests PRIVATE "${MVS_INCLUDE_DIR}")
        target_compile_definitions(nv_tracking_tests PRIVATE NV_TEST_HIK)
    endif()
    add_test(NAME tracking COMMAND nv_tracking_tests)
    set_tests_properties(tracking PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
endif()
# === [AI实现] 结束 ===
