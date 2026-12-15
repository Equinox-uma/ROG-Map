#include "rog_astar/rog_astar.hpp"

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <memory>
#include <thread>

using namespace std::chrono_literals;

namespace {
    void publishPointWithText(const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr &mkr_pub,
                              const rog_map::Vec3f &p,
                              const std::string &text,
                              const rog_map::Color &c = rog_map::Color::Green()) {
        visualization_msgs::msg::Marker point_marker;
        point_marker.header.frame_id = "world";
        point_marker.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
        point_marker.ns = text + "_pos";
        point_marker.id = 0;
        point_marker.type = visualization_msgs::msg::Marker::SPHERE;
        point_marker.action = visualization_msgs::msg::Marker::ADD;
        point_marker.pose.position.x = p(0);
        point_marker.pose.position.y = p(1);
        point_marker.pose.position.z = p(2);
        point_marker.pose.orientation.w = 1.0;
        point_marker.scale.x = 0.2;
        point_marker.scale.y = 0.2;
        point_marker.scale.z = 0.2;
        point_marker.color = c;
        point_marker.color.a = 1.0;

        visualization_msgs::msg::Marker text_marker;
        text_marker.header.frame_id = "world";
        text_marker.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
        text_marker.ns = text;
        text_marker.id = 1;
        text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text_marker.action = visualization_msgs::msg::Marker::ADD;
        text_marker.pose.position.x = p(0);
        text_marker.pose.position.y = p(1);
        text_marker.pose.position.z = p(2) + 0.3;
        text_marker.pose.orientation.w = 1.0;
        text_marker.scale.z = 0.5;
        text_marker.color = c;
        text_marker.color.a = 1.0;
        text_marker.text = text;

        visualization_msgs::msg::MarkerArray marker_array;
        marker_array.markers.push_back(point_marker);
        marker_array.markers.push_back(text_marker);
        mkr_pub->publish(marker_array);
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto nh = std::make_shared<rclcpp::Node>("astar_example_node");

    pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);

    /* 1. Creat a ROGMap ptr*/
    rog_map::ROGMap::Ptr rog_map_ptr = std::make_shared<rog_map::ROGMap>(nh);

    /* 2. Creat a path search module and input the map ptr*/
    auto rog_astar_ptr = std::make_shared<rog_astar::AStar>(nh, rog_map_ptr);

    /* 3. Creat some interactive nodes */
    auto mkr_pub = nh->create_publisher<visualization_msgs::msg::MarkerArray>(
            "visualization_marker_array", 10);

    auto rviz_click_sub = nh->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal", 10,
            [rog_astar_ptr, mkr_pub, nh](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                RCLCPP_INFO(nh->get_logger(), "Note, the click height is set to 1.0 to ease the user interaction.");
                RCLCPP_INFO(nh->get_logger(), "x: %f, y: %f, z: %f",
                            msg->pose.position.x, msg->pose.position.y, 1.0);
                static rog_map::Vec3f start_pos, goal_pos;
                static bool is_start = true;

                /// NOTE the click heigh is set to 1.0 to ease the user interaction in Rviz
                if (is_start) {
                    start_pos = rog_map::Vec3f(msg->pose.position.x, msg->pose.position.y, 1.0);
                    is_start = false;
                    publishPointWithText(mkr_pub, start_pos, "start", rog_map::Color::Orange());
                } else {
                    goal_pos = rog_map::Vec3f(msg->pose.position.x, msg->pose.position.y, 1.0);

                    /* Two points got, start one plan */
                    publishPointWithText(mkr_pub, goal_pos, "goal", rog_map::Color::Green());
                    /* 1) set the searching settings */
                    int flag = rog_astar::UNKNOWN_AS_FREE | rog_astar::ON_INF_MAP;
                    const auto ret = rog_astar_ptr->pathSearch(start_pos, goal_pos, 2.0, flag);
                    if (ret) {
                        RCLCPP_INFO(nh->get_logger(), "Path found");
                    } else {
                        RCLCPP_ERROR(nh->get_logger(), "Path not found");
                    }

                    is_start = true;
                }
            });

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(nh);
    std::thread spinner([&executor]() { executor.spin(); });

    rclcpp::sleep_for(1s);

    /* Run an example first*/
    rog_astar::Vec3f start, goal;
    rog_astar_ptr->getExampleStartGoal(start, goal);

    publishPointWithText(mkr_pub, start, "start", rog_map::Color::Orange());
    publishPointWithText(mkr_pub, goal, "goal", rog_map::Color::Green());

    const auto ret = rog_astar_ptr->runExample();
    if (ret) {
        RCLCPP_INFO(nh->get_logger(), "Path found");
    } else {
        RCLCPP_ERROR(nh->get_logger(), "Path not found");
    }

    /// Keep the node alive (map updates, rviz clicks) until the process is interrupted.
    spinner.join();
    rclcpp::shutdown();
    return 0;
}
