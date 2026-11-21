cmake_minimum_required(VERSION 3.22)
project(ne_task_tests LANGUAGES CXX)

# Standalone: cmake -S ne_vision/test -B build/task-tests
find_package(Threads REQUIRED)
find_package(GTest REQUIRED)
find_package(spdlog REQUIRED)
enable_testing()
add_executable(ne_task_test ne_task_test.cpp ../src/ne_task.cpp ../src/ne_log.cpp)
target_compile_features(ne_task_test PRIVATE cxx_std_20)
target_include_directories(ne_task_test PRIVATE ../include)
target_link_libraries(ne_task_test PRIVATE GTest::gtest_main spdlog::spdlog Threads::Threads)
add_test(NAME ne_task_stop COMMAND ne_task_test)
set_tests_properties(ne_task_stop PROPERTIES TIMEOUT 30)

# Isla 角度连续化和输出状态测试。
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
add_executable(ne_isla_planner_test ne_isla_planner_test.cpp ../src/ne_isla_planner.cpp)
target_compile_features(ne_isla_planner_test PRIVATE cxx_std_20)
target_include_directories(ne_isla_planner_test PRIVATE ../include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ne_isla_planner_test PRIVATE GTest::gtest_main Eigen3::Eigen ${OpenCV_LIBS})
add_test(NAME ne_isla_planner_angles COMMAND ne_isla_planner_test)
set_tests_properties(ne_isla_planner_angles PROPERTIES TIMEOUT 30)

# NeDMat：通道里传图的共享/拷贝语义。
add_executable(ne_d_mat_test ne_d_mat_test.cpp)
target_compile_features(ne_d_mat_test PRIVATE cxx_std_20)
target_include_directories(ne_d_mat_test PRIVATE ../include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ne_d_mat_test PRIVATE GTest::gtest_main ${OpenCV_LIBS})
add_test(NAME ne_d_mat COMMAND ne_d_mat_test)
set_tests_properties(ne_d_mat PROPERTIES TIMEOUT 30)

# RKNN 后端的纯 CPU 后处理（解码、NMS、letterbox 还原），不需要 NPU 和 RKNN 运行时。
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn)
add_executable(ne_rknn_decode_test
    ne_rknn_decode_test.cpp
    ../backends/src/ne_detector_adl_rknn/ne_rknn_decode.cpp)
target_compile_features(ne_rknn_decode_test PRIVATE cxx_std_20)
target_include_directories(ne_rknn_decode_test PRIVATE
    ../include ../backends/src/ne_detector_adl_rknn ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ne_rknn_decode_test PRIVATE GTest::gtest_main Eigen3::Eigen ${OpenCV_LIBS})
add_test(NAME ne_rknn_decode COMMAND ne_rknn_decode_test)
set_tests_properties(ne_rknn_decode PROPERTIES TIMEOUT 30)

# RKNN 后端性能测试：只在能找到 rknpu2 运行时（板子上）时编译，不加入 ctest。
# 用法见 ne_rknn_bench.cpp 开头的说明。
set(RKNN_API_ROOT "/usr" CACHE PATH "rknpu2 runtime root (rknn_api.h, librknnrt.so)")
find_path(RKNN_API_INCLUDE_DIR rknn_api.h
    HINTS "${RKNN_API_ROOT}/include" "${RKNN_API_ROOT}" NO_DEFAULT_PATH)
find_library(RKNN_RT_LIBRARY rknnrt
    HINTS "${RKNN_API_ROOT}/lib" "${RKNN_API_ROOT}/aarch64"
          "${RKNN_API_ROOT}/lib/aarch64-linux-gnu" "${RKNN_API_ROOT}" NO_DEFAULT_PATH)
if(RKNN_API_INCLUDE_DIR AND RKNN_RT_LIBRARY)
    if(NOT TARGET yaml-cpp)
        add_subdirectory(../3rds/yaml-cpp ${CMAKE_CURRENT_BINARY_DIR}/yaml-cpp EXCLUDE_FROM_ALL)
    endif()
    find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio)
    add_executable(ne_rknn_bench
        ne_rknn_bench.cpp
        ../backends/src/ne_detector_adl_rknn/ne_detector_adl_rknn.cpp
        ../backends/src/ne_detector_adl_rknn/ne_rknn_decode.cpp
        ../src/ne_log.cpp)
    target_compile_features(ne_rknn_bench PRIVATE cxx_std_20)
    target_include_directories(ne_rknn_bench PRIVATE
        ../include ../backends/src/ne_detector_adl_rknn
        ${RKNN_API_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(ne_rknn_bench PRIVATE
        "${RKNN_RT_LIBRARY}" yaml-cpp spdlog::spdlog Eigen3::Eigen ${OpenCV_LIBS})
    find_path(RGA_INCLUDE_DIR rga/im2d.hpp HINTS "${RKNN_API_ROOT}/include")
    find_library(RGA_LIBRARY rga HINTS "${RKNN_API_ROOT}/lib")
    if(RGA_INCLUDE_DIR AND RGA_LIBRARY)
        target_compile_definitions(ne_rknn_bench PRIVATE NE_RKNN_WITH_RGA)
        target_include_directories(ne_rknn_bench PRIVATE "${RGA_INCLUDE_DIR}")
        target_link_libraries(ne_rknn_bench PRIVATE "${RGA_LIBRARY}")
    endif()
else()
    message(STATUS "rknn_api.h / librknnrt.so not found under RKNN_API_ROOT=${RKNN_API_ROOT}, "
                   "skipping ne_rknn_bench")
endif()
