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
# Main CMakeLists.txt for ne_vision module.

cmake_minimum_required(VERSION 3.22.1)

project(ne_vision)

#####################
# Find dependencies #
#####################

find_package(OpenCV REQUIRED)
find_package(spdlog REQUIRED)
find_package(Eigen3 REQUIRED)

#################################
# Build basic ne_vision library #
#################################

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

file(GLOB_RECURSE NE_VISION_SOURCES CONFIGURE_DEPENDS src/*.cpp src/*.c)
if(NOT NV_ENABLE_RERUN)
    list(FILTER NE_VISION_SOURCES EXCLUDE REGEX "ne_rerun_toolkit.cpp$")
endif()
file(GLOB_RECURSE NE_VISION_HEADERS include/*.h include/*.hpp)

foreach(source_file ${NE_VISION_SOURCES})
    message(STATUS "[ne_vision] Source file: ${source_file}")
endforeach()
foreach(header_file ${NE_VISION_HEADERS})
    message(STATUS "[ne_vision] Header file: ${header_file}")
endforeach()

add_library(
    ${PROJECT_NAME}
    STATIC
    ${NE_VISION_SOURCES}
    ${NE_VISION_HEADERS}
)

target_include_directories(${PROJECT_NAME} PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
    ${OpenCV_INCLUDE_DIRS}
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)

set(YAML_CPP_INSTALL ON)
add_subdirectory(3rds/yaml-cpp)

find_package(nlohmann_json 3.7 QUIET)
if(nlohmann_json_FOUND)
    target_link_libraries(${PROJECT_NAME} PRIVATE nlohmann_json::nlohmann_json)
else()
    target_include_directories(${PROJECT_NAME} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/3rds")
endif()
if(NV_ENABLE_RERUN)
    target_compile_definitions(${PROJECT_NAME} PRIVATE NV_ENABLE_RERUN=1)
    message(STATUS "[ne_vision] Rerun debug is enabled.
        Rerun SDK will be integrated for enhanced debugging capabilities.")
    message(STATUS "[ne_vision] Please wait for download.")
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    include(FetchContent)
    FetchContent_Declare(
        rerun_sdk
        URL
        https://github.com/rerun-io/rerun/releases/latest/download/rerun_cpp_sdk.zip)

    # Ensure rerun_sdk is built with -fPIC
    # so it can be linked into our shared library
    set(CMAKE_POSITION_INDEPENDENT_CODE ON)
    set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
    FetchContent_MakeAvailable(rerun_sdk)
    target_link_libraries(${PROJECT_NAME} PUBLIC rerun_sdk)
endif()

target_link_libraries(
    ${PROJECT_NAME}
    PUBLIC
    ${OpenCV_LIBS}
    spdlog::spdlog
    Eigen3::Eigen
    yaml-cpp
)

# 后端，目前只有识别器，这里主要处理一些与平台相关且可能会修改的部分
# 后端直接向ne_vision添加依赖
add_subdirectory(backends)

############
# Optimize #
############

file(GLOB_RECURSE
    NE_VISION_UTILS_HEADERS
    include/ne_vision/utils/*.h include/ne_vision/utils/*.hpp)

target_precompile_headers(
    ${PROJECT_NAME}
    PRIVATE
    ${NE_VISION_UTILS_HEADERS}
)

###########
# Install #
###########

include(${CMAKE_SOURCE_DIR}/cmake/install_resource.cmake)

# Install library
install(TARGETS ${PROJECT_NAME} EXPORT ne_visionTargets
        RUNTIME DESTINATION bin
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        COMPONENT runtime)

# Install headers
install(DIRECTORY include/ DESTINATION include)

# Model
install_resource(
    SOURCE ${CMAKE_CURRENT_SOURCE_DIR}/model/
    DESTINATION share/${PROJECT_NAME}
)

# install(PROGRAMS ${CMAKE_SOURCE_DIR}/scripts/setup.sh DESTINATION .)

#############################
# Build interfaces and test #
#############################

# if(ENABLE_BUILD_GDEXTENSION)
#     message(STATUS "[ne_vision] GDExtension build is enabled.")
#     message(STATUS "[ne_vision] Start building GDExtension for godot sim...")
#     include(cmake/build_gdextension.cmake)
# endif()
