#ifndef ROG_ASTAR_CONFIG_HPP
#define ROG_ASTAR_CONFIG_HPP

#include <rog_map/rog_map.h>
#include <utils/param_loader.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace rog_astar {
    using std::string;
    using std::vector;
    using Vec3f = Eigen::Vector3d;
    using Vec3i = Eigen::Vector3i;
    typedef pcl::PointXYZINormal PclPoint;
    typedef pcl::PointCloud<PclPoint> PointCloud;

    /**
     * A* parameters. In ROS2 they live in the node's parameter namespace
     * "astar", i.e. the ROS1 parameter "astar/map_voxel_num" becomes
     * "astar.map_voxel_num".
     */
    class Config {
    private:
        rog_map::ParamLoader param_loader_;

    public:
        bool visualize_process_en;
        bool allow_diag;
        Vec3i map_voxel_num, map_size_i;
        int heu_type;

        Vec3f example_start;
        Vec3f example_goal;

        explicit Config(const rclcpp::Node::SharedPtr &nh)
                : param_loader_(nh, "astar"),
                  visualize_process_en(false), allow_diag(false),
                  map_voxel_num(200, 200, 100), map_size_i(100, 100, 50), heu_type(0),
                  example_start(-10.0, -10.0, 1.0), example_goal(10.0, 10.0, 1.0) {
            param_loader_.load("visualize_process_en", visualize_process_en, false);

            vector<int> vox{200, 200, 100};
            param_loader_.load("map_voxel_num", vox, vox);
            if (vox.size() == 3) {
                map_voxel_num = Vec3i(vox[0], vox[1], vox[2]);
                vox.clear();
            } else {
                RCLCPP_WARN(nh->get_logger(), "[A*] astar.map_voxel_num should have 3 elements, using default");
            }

            param_loader_.load("allow_diag", allow_diag, false);
            param_loader_.load("heu_type", heu_type, 0);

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

            map_size_i = map_voxel_num / 2;
            map_voxel_num = map_size_i * 2 + rog_map::Vec3i::Constant(1);
        }
    };
}

#endif
