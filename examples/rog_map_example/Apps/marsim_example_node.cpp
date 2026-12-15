#include "rog_map/rog_map.h"

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <thread>

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto nh = std::make_shared<rclcpp::Node>("marsim_example_node");

    pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);

    /* 1. Creat a ROGMap ptr*/
    rog_map::ROGMap::Ptr rog_map_ptr = std::make_shared<rog_map::ROGMap>(nh);

    /* Publisher and subcriber */
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(nh);
    std::thread spinner([&executor]() { executor.spin(); });

    spinner.join();
    rclcpp::shutdown();
    return 0;
}
