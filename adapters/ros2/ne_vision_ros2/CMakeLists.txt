cmake_minimum_required(VERSION 3.22)
project(ne_vision_ros2)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies(REQUIRED rclcpp rclcpp_components ne_vision_interfaces geometry_msgs std_msgs ament_index_cpp)
find_package(ne_vision REQUIRED CONFIG)

file(GLOB sources CONFIGURE_DEPENDS src/*.cpp)
ament_auto_add_library(${PROJECT_NAME} SHARED ${sources})
target_link_libraries(${PROJECT_NAME} ne_vision::ne_hik_driver)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_20)
set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "ne_vision_ros2::NeVisionNode"
  EXECUTABLE ${PROJECT_NAME}_node
)
ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
