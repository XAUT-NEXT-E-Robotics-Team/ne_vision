cmake_minimum_required(VERSION 3.22)
project(ne_vision_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AutoaimToDown.msg"
  "msg/DownToAutoaim.msg"
  "msg/AutoaimToNav.msg"
  "msg/NavToAutoaim.msg"
  "msg/NavToDown.msg"
  "msg/DownToNav.msg"
  DEPENDENCIES std_msgs geometry_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
