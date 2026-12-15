# ROS2 (Jazzy) port of the MARSIM message package.
#
# The ROS1 MARSIM simulator itself (OpenGL sensing node, rviz plugins, ...) is
# not part of this port, so only the message used by the ROG-Map examples
# (`quadrotor_msgs/PositionCommand`, published by keyboard_control.py) is
# generated here. The remaining .msg files of the original package are kept for
# reference only.
cmake_minimum_required(VERSION 3.8)
project(quadrotor_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PositionCommand.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
