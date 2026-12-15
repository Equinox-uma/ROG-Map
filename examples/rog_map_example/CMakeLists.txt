cmake_minimum_required(VERSION 3.16)
project(rog_map_example)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

add_compile_options(-O3 -Wall -g -fPIC)
add_compile_options(-Werror=return-type)

add_definitions(-DORIGIN_AT_CORNER)
#add_definitions(-DORIGIN_AT_CENTER)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rog_map REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

add_library(kdtree include/utils/kdtree.c)

# libdw is used by the backward-cpp header for symbolic stack traces. It is
# optional: without it the examples still build and run.
find_library(DW_LIBRARY NAMES dw)
if(DW_LIBRARY)
    set(THIRD_PARTY_EXTRA ${DW_LIBRARY})
else()
    set(THIRD_PARTY_EXTRA "")
endif()

set(EXAMPLE_DEPS
        rog_map::rog_map
        rclcpp::rclcpp
        std_msgs::std_msgs
        geometry_msgs::geometry_msgs
        nav_msgs::nav_msgs
        visualization_msgs::visualization_msgs
        tf2_ros::tf2_ros
        ${PCL_LIBRARIES}
        ${THIRD_PARTY_EXTRA})

add_executable(rrt_example_node Apps/rrt_example_node.cpp)
target_include_directories(rrt_example_node PRIVATE include ${PCL_INCLUDE_DIRS} ${Eigen3_INCLUDE_DIRS})
target_link_libraries(rrt_example_node ${EXAMPLE_DEPS} kdtree)

add_executable(astar_example_node Apps/astar_example_node.cpp)
target_include_directories(astar_example_node PRIVATE include ${PCL_INCLUDE_DIRS} ${Eigen3_INCLUDE_DIRS})
target_link_libraries(astar_example_node ${EXAMPLE_DEPS})

add_executable(marsim_example_node Apps/marsim_example_node.cpp)
target_include_directories(marsim_example_node PRIVATE include ${PCL_INCLUDE_DIRS} ${Eigen3_INCLUDE_DIRS})
target_link_libraries(marsim_example_node ${EXAMPLE_DEPS})

install(TARGETS rrt_example_node astar_example_node marsim_example_node
        DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS Apps/keyboard_control.py
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config PCD
        DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_dependencies(rog_map rclcpp)
ament_package()
