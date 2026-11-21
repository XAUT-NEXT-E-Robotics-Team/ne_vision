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
