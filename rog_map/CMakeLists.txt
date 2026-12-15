cmake_minimum_required(VERSION 3.16)
project(rog_map)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

add_compile_options(-O3 -fPIC)
add_compile_options(-Werror=return-type)

# The log files written by ROG-Map are put in <source>/log by default and can be
# redirected at runtime through the ROG_MAP_LOG_DIR environment variable.
add_definitions(-DROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/")

add_definitions(-DORIGIN_AT_CORNER)
#add_definitions(-DORIGIN_AT_CENTER)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

file(GLOB_RECURSE srcs CONFIGURE_DEPENDS src/*.cpp include/*.h include/*.hpp include/*.cpp)
add_library(rog_map STATIC ${srcs})

target_include_directories(rog_map PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${pcl_conversions_INCLUDE_DIRS}
        ${Eigen3_INCLUDE_DIRS}
        ${PCL_INCLUDE_DIRS})

target_link_libraries(rog_map PUBLIC
        rclcpp::rclcpp
        std_msgs::std_msgs
        geometry_msgs::geometry_msgs
        nav_msgs::nav_msgs
        visualization_msgs::visualization_msgs
        tf2_ros::tf2_ros
        ${PCL_LIBRARIES})

install(TARGETS rog_map
        EXPORT export_rog_map
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_rog_map HAS_LIBRARY_TARGET)
ament_export_libraries(rog_map)
ament_export_include_directories(include ${pcl_conversions_INCLUDE_DIRS})
ament_export_dependencies(
        rclcpp
        std_msgs
        geometry_msgs
        nav_msgs
        visualization_msgs
        pcl_conversions
        tf2_ros
        Eigen3
        PCL)

ament_package()
