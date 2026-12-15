#ifndef ROG_RRT_CONFIG_HPP
#define ROG_RRT_CONFIG_HPP

#include <rog_map/rog_map.h>
#include <utils/param_loader.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace rog_rrt {
    using std::string;
    using std::vector;
    using Vec3f = Eigen::Vector3d;
    typedef pcl::PointXYZINormal PclPoint;
    typedef pcl::PointCloud<PclPoint> PointCloud;

    /**
     * RRT* parameters. In ROS2 they live in the node's parameter namespace
     * "rrt_star", i.e. the ROS1 parameter "rrt_star/steer_length" becomes
     * "rrt_star.steer_length".
     */
    class Config {
    private:
        rog_map::ParamLoader param_loader_;

    public:
        double steer_length;
        double search_radius;
        double search_time;
        int max_tree_node_nums;
        bool use_informed_sampling;
        bool use_GUILD_sampling;
        bool visualize_process_en;

        Vec3f example_start;
        Vec3f example_goal;

        Config(const rclcpp::Node::SharedPtr &nh)
                : param_loader_(nh, "rrt_star"),
                  steer_length(0.5), search_radius(0.5), search_time(1.0),
                  max_tree_node_nums(10000),
                  use_informed_sampling(false), use_GUILD_sampling(false),
                  visualize_process_en(false),
                  example_start(-10.0, -10.0, 1.0), example_goal(10.0, 10.0, 1.0) {
            param_loader_.load("visualize_process_en", visualize_process_en, false);
            param_loader_.load("steer_length", steer_length, 0.5);
            param_loader_.load("search_radius", search_radius, 0.5);
            param_loader_.load("max_tree_node_nums", max_tree_node_nums, 10000);
            param_loader_.load("use_informed_sampling", use_informed_sampling, false);
            param_loader_.load("use_GUILD_sampling", use_GUILD_sampling, false);

            vector<double> tmp;
            tmp = {example_start(0), example_start(1), example_start(2)};
            param_loader_.load("example_start", tmp, tmp);
            if (tmp.size() == 3) {
                example_start = Vec3f(tmp[0], tmp[1], tmp[2]);
                tmp.clear();
            }
            tmp = {example_goal(0), example_goal(1), example_goal(2)};
            param_loader_.load("example_goal", tmp, tmp);
            if (tmp.size() == 3) {
                example_goal = Vec3f(tmp[0], tmp[1], tmp[2]);
                tmp.clear();
            }
        }
    };
}

#endif
