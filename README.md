> 中文使用文档：[docs/README.zh-CN.md](docs/README.zh-CN.md)（含对外接口与二次开发指南）

<div align="center">
    <h2>ROG-Map: An Efficient Robocentric Occupancy Grid Map for Large-scene and High-resolution LiDAR-based Motion Planning</h2>
    <strong>IROS 2024</strong>
    <br>
        <a href="https://github.com/RENyunfan" target="_blank">Yunfan REN</a>,
        <a href="https://github.com/Ecstasy-EC" target="_blank">Yixi Cai</a>,
        <a href="https://github.com/zfc-zfc" target="_blank">Fangcheng Zhu</a>,
        <a href="https://github.com/stdcat" target="_blank">Siqi Liang</a>, and
        <a href="https://mars.hku.hk/people.html" target="_blank">Fu Zhang</a>
    <p>
        <h45>
           <img src='./misc/mars_logo.svg' alt='HKU MaRS Lab'>
            <br>
        </h5>
    </p>
    <a href='https://arxiv.org/pdf/2302.14819.pdf'><img src='./misc/arXiv-rog-blue.svg' alt='arxiv'></a>
    <a href="https://www.bilibili.com/video/BV1wv4y1h7sa/"><img alt="Bilibili" src="./misc/Video-Bilibili-blue.svg"/></a>
    <a href="https://youtu.be/eDkwGXCea7w?si=IKCW5O0otU0bObbC"><img alt="Youtube" src="./misc/Video-Youtube-red.svg"/></a>
</div>

## Updates

* **Dec. 2026** - Ported to **ROS2 Jazzy**. The `rog_map` core, the `rog_map_example` package (A*, RRT*, MARSIM-style mapping example), the parameter files and the launch files are now ROS2; see [ROS1 → ROS2 migration notes](#ros1--ros2-migration-notes). The ROS1 version remains available in the upstream repository / history.

* **January 29, 2025** - The ROS2 version of ROG-Map is now available in [SUPER ](https://github.com/hku-mars/SUPER)🛸, our open-source MAV navigation system recently accepted by *Science Robotics*. Check it out!

* **Aug. 30, 2024** - Released the preview version of ROG-Map, including examples on:
  * Path planning with RRT* with [rrt_example.launch.py](./examples/rog_map_example/launch/rrt_example.launch.py) and A* algorithom with  [astar_example.launch.py](./examples/rog_map_example/launch/astar_example.launch.py)
  * Keyboard control and integration with [MARSIM](https://github.com/hku-mars/MARSIM) with [marsim_example.launch.py](./examples/rog_map_example/launch/marsim_example.launch.py)
* **Jun. 30, 2024** - Our paper was accepted by [IEEE/RSJ IROS 204](https://iros2024-abudhabi.org/)

If our repository supports your academic projects, please cite our paper. Thank you!

```
@article{ren2023rogmap,
    title={ROG-Map: An Efficient Robocentric Occupancy Grid Map for Large-scene and High-resolution LiDAR-based Motion Planning},
    author={Yunfan Ren and Yixi Cai and Fangcheng Zhu and Siqi Liang and Fu Zhang},
    journal={arXiv preprint arXiv:2302.14819},
    year={2023}
}
```

Click for the video demo.

[![Video Demo](./misc/out.png)](https://www.youtube.com/watch?v=eDkwGXCea7w)

## Build Instructions

The code in this repository targets **ROS2 Jazzy** (Ubuntu 24.04). The ROS1
(Melodic/Noetic) version of this repository is not built by these instructions;
see the [migration notes](#ros1--ros2-migration-notes).

```bash
# ROS2 Jazzy must be installed and sourced
source /opt/ros/jazzy/setup.bash

# dependencies
sudo apt-get install -y \
    ros-jazzy-rviz2 ros-jazzy-pcl-conversions ros-jazzy-tf2-ros \
    libeigen3-dev libpcl-dev libdw-dev
# Eigen [tested versions: 3.3.7-2, 3.4.1]
# libdw is used by the backward-cpp based stack trace

# create the workspace and clone
mkdir -p rog_ws/src && cd rog_ws/src
git clone https://github.com/hku-mars/ROG-Map.git
cd ..

# build (Release is important for performance)
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
```

The workspace contains three packages:

| package | contents |
| --- | --- |
| `rog_map` | the mapping library and the `ROGMap` class (no `main()`) |
| `rog_map_example` | A*/RRT*/mapping example nodes, configs, launch files |
| `quadrotor_msgs` | the single MARSIM message used by the examples (`PositionCommand`) |

**Report issue**

When encountering build issues, please include the output from the version check script [./scripts/check_version.sh](./scripts/check_version.sh) when submitting your issue.

```bash
cd src/ROG-Map/scripts
bash check_version.sh
```

Example:

```
=== GCC Version ===
gcc (Ubuntu 13.3.0-6ubuntu2~24.04) 13.3.0
=== G++ Version ===
g++ (Ubuntu 13.3.0-6ubuntu2~24.04) 13.3.0
=== Eigen Version ===
Version: 3.4.0-4
=== ROS2 ===
jazzy
```

**Known Build Issues**

- Disable the conda environment with `conda deactivate` to avoid linking issues.
- If a `colcon build` was interrupted or the workspace was created with ROS1,
  delete `build/`, `install/` and `log/` and build again.
- Eigen version problem [#7](https://github.com/hku-mars/ROG-Map/issues/7), tested Eigen version: `3.3.7-2`,`3.4.1`.

## Overview

ROG-Map's three main features are **zero-copy map sliding**, **incremental map expansion**, and a **counter-based multi-resolution map**. All sub-maps and functionalities are built upon the `SlidingMap` structure. The currently open-source version includes:

- **Multi-resolution inflation maps and incremental obstacle inflation**:
  - Example: ProbMap resolution 0.1 m (yellow) with InfMap resolution 0.2 m (gray)


<img src="misc/image-20240830181904520.png" alt="image-20240830181904520" style="zoom: 50%;" />

- **Incremental Frontier generation**
  - Example: Frontiers with a sensing range of 5m

<img src="misc/image-20240830183455023-17250143906771.png" alt="image-20240830183455023" style="zoom:50%;" />

- **Sliding ESDF map generation**

  <img src="misc/image-20240830183740886.png" alt="image-20240830183740886" style="zoom: 50%;" />



## Applications

All examples wrap a `rog_map::ROGMap` inside a `rclcpp::Node`; start RViz2
together with the example (default) or use `rviz_enable:=false` on a headless
machine.

### 1. Running with MARSIM

The simulator bundled under `examples/MARSIM` is a ROS1 (catkin) simulator and
is **not** part of this port — only its `quadrotor_msgs/PositionCommand`
message is built, so the keyboard teleoperation node works. To run the
mapping node on its own:

```bash
source install/setup.bash
ros2 launch rog_map_example marsim_example.launch.py
```

This starts `marsim_example_node` (parameters from
[config/marsim_example.yaml](./examples/rog_map_example/config/marsim_example.yaml))
and the keyboard controller. Point cloud/odometry are expected on the topics
configured in the YAML (`/cloud_registered`, `/lidar_slam/odom` by default);
until a simulator or a real LiDAR publishes them, ROG-Map prints
`No point cloud input, check the topic name`.

For ROS2 simulation, use the ROS1 MARSIM in a separate ROS1 workspace and
bridge the topics, or take the `rog_map` library into an existing ROS2 stack.

#### Control the drone with keyboard

After launching, click on the terminal running the launch file, use the
keyboard to control the drone, and observe the local sliding map:

![](misc/marsim.gif)

Use `W` `A` `S` `D` on your keyboard to control the drone's velocity, press the
spacebar to stop, and press `Q` or `Ctrl + C` to exit.

#### Control the drone with ROS topic

Similar to the MARSIM API, the drone can be controlled through the
`/planning/pos_cmd` ROS topic, which uses the custom message type
`quadrotor_msgs/PositionCommand` (built by this workspace).

In simulation, the drone model is idealized, meaning it will track the
specified position and attitude (derived from the acceleration) with no delay.
At a minimum, the following fields should be specified to control the drone:
`position`, `acceleration`, `yaw`

For a ROS2 message on the command line, `ros2 topic pub` can be used with the
same message type, or with any standard message your controller expects; the
helper script is a convenience for that:

```bash
#                    x y z
bash scripts/call_pos_cmd.sh 1 2 2
```

The script publishes `geometry_msgs/msg/PoseStamped` on `/planning/pos_cmd`;
change the type if your controller uses `quadrotor_msgs/msg/PositionCommand`
(the keyboard node does).

For a more realistic simulation, please refer to the original [MARSIM](https://github.com/hku-mars/MARSIM) version.

A Python example demonstrating drone control is provided in [./examples/rog_map_example/Apps/keyboard_control.py](./examples/rog_map_example/Apps/keyboard_control.py)

A similar implementation can also be created using C++.

### 2 Running A* Search Example

```bash
source install/setup.bash
ros2 launch rog_map_example astar_example.launch.py
# headless (no RViz2):
# ros2 launch rog_map_example astar_example.launch.py rviz_enable:=false
```

![](misc/astar_no_visual.gif)

Then, press `G` to enable the `2D Goal Pose` tool in RViz2 and click to select a
point (the click height is fixed to 1.0 m by the example node, the ROS1
`Goal3DTool` of MARSIM is not ported). Each time you select two points, ROG-Map
plans between them: the first click is the start, the second the goal. On
startup it also plans once between `example_start` and `example_goal` from the
YAML file.

You can also enable the `visualize_process_en` param at [./examples/rog_map_example/config/astar_example.yaml](./examples/rog_map_example/config/astar_example.yaml) to visualize the search process:

```yaml
/**:
  ros__parameters:
    astar:
      visualize_process_en: true
```

![](misc/astar_visual_process.gif)

### 3 Run RRT* example

```bash
source install/setup.bash
ros2 launch rog_map_example rrt_example.launch.py
```

![](misc/rrt_no_visual.gif)

Then, press `G` to enable the `2D Goal Pose` tool in RViz2 and click to select a
point. Each time you select two points, ROG-Map plans between them.

You can also enable the `visualize_process_en` param at [./examples/rog_map_example/config/rrt_example.yaml](./examples/rog_map_example/config/rrt_example.yaml) to visualize the sampling process:

```yaml
/**:
  ros__parameters:
    rrt_star:
      visualize_process_en: true
```

![](misc/rrt_visual.gif)

### TODO

- Add example for safe flight corridor generation.
- Add example for trajectory optimization.



## Using ROG-Map in Your Own ROS2 Project

To use ROG-Map, refer to the [rog_map_example package](./examples/rog_map_example). Here's a basic guide:

1. Copy the `rog_map` package to your workspace and add the following dependencies in your `package.xml`:

```xml
  <depend>rog_map</depend>
```

2. Include `rog_map` in your `CMakeLists.txt`:

```cmake
find_package(rog_map REQUIRED)
# rog_map links PCL and Eigen itself, but their headers are needed by your
# translation units too:
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)

add_executable(your_node src/your_node.cpp)
target_link_libraries(your_node rog_map::rog_map)
```

3. Include the header and create the map as demonstrated in
   [marsim_example_node.cpp](./examples/rog_map_example/Apps/marsim_example_node.cpp)

```cpp
#include "rog_map/rog_map.h"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto nh = std::make_shared<rclcpp::Node>("rm_node");
    pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);

    /* 1. Create a ROGMap ptr. It reads all its parameters from the node. */
    auto rog_map_ptr = std::make_shared<rog_map::ROGMap>(nh);

    /* 2. Publishers/subscribers created by ROGMap (visualization, optional
     *    odom/cloud subscriptions) are served by this executor. The map
     *    update callbacks and the visualization timer run in separate
     *    callback groups; a MultiThreadedExecutor keeps RViz responsive. */
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(nh);
    std::thread spinner([&executor]() { executor.spin(); });

    spinner.join();
    rclcpp::shutdown();
    return 0;
}
```

4. `ROG-Map` automatically reads parameters from the ROS parameter server.
   Ensure you load parameters in your launch file. ROS2 parameter files are
   YAML; nested maps are written as dot separated names under
   `ros__parameters` and are expanded to `rog_map.raycasting.p_hit` etc.

```python
from launch_ros.actions import Node

Node(
    package='your_package',
    executable='your_node',
    output='screen',
    parameters=[os.path.join(share_dir, 'config', 'your_config.yaml')],
)
```

```yaml
/**:
  ros__parameters:
    rog_map:
      resolution: 0.1
      raycasting:
        p_hit: 0.9
```

Single parameters can be overridden from the command line, e.g.:

```bash
ros2 run your_package your_node --ros-args \
    -p rog_map.resolution:=0.05 \
    -p rog_map.raycasting.p_hit:=0.95
```

5. Update ROG-Map by either:

* **Using ROS2 topics**:
  * Specify `odom` and `point cloud` topic name and ROG-Map will automatically update.

```yaml
/**:
  ros__parameters:
    rog_map:
      ros_callback:
        enable: true
        cloud_topic: "/cloud_registered"
        odom_topic: "/lidar_slam/odom"
        odom_timeout: 2.0
```

* **Manually updating**: Disable ROS topic updates in the configuration YAML:

```yaml
/**:
  ros__parameters:
    rog_map:
      ros_callback:
        enable: false
        cloud_topic: "/cloud_registered"
        odom_topic: "/lidar_slam/odom"
        odom_timeout: 2.0
```

Then actively update ROG-Map by calling:

```
void ROGMap::updateMap(const PointCloud& cloud, const Pose& pose);
```



## Parameters

We provide preset parameter files in [./examples/rog_map_example/config](./examples/rog_map_example/config) for your convenience. You can select and modify them as needed:

- **No raycasting, only occupied and inflated maps**: [no_raycast.yaml](./examples/rog_map_example/config/no_raycast.yaml)
- **Basic occupancy grid map with frontier generation and ESDF update disabled**: [pure_ogm.yaml](./examples/rog_map_example/config/pure_ogm.yaml)
- ...

The parameter names are the ROS1 names with `/` replaced by `.`
(`rog_map/raycasting/p_hit` → `rog_map.raycasting.p_hit`).

## ROS1 → ROS2 Migration Notes

- **Parameters**: read with `rog_map::ParamLoader`; every parameter is declared
  on the node with its default, names are dot separated. ROS2 is strict about
  types: a `double` parameter needs a decimal point (`50.0`, not `50`), an
  `int` parameter/array must stay integer. A type mismatch aborts with an
  explanatory message.
- **Dynamic reconfigure** of the visualization box is replaced by a ROS2
  `on_set_parameters` callback:
  `ros2 param set /astar_example_node rog_map.visualization.x_upper_bound 80.0`.
- **Launch files** are Python files (`*.launch.py`), e.g.
  `ros2 launch rog_map_example astar_example.launch.py rviz_enable:=false`.
- **Executables** are installed and run with `ros2 run`; there is no
  `rosrun`/`catkin_make`, use `colcon build`.
- **Node names** are `astar_example_node`, `rrt_example_node`,
  `marsim_example_node` (the ROS1 `rm_node` name of the MARSIM example is
  replaced by a descriptive one; remap it if your own scripts used `rm_node`).
- **Topics** published by ROG-Map are now relative, global names instead of the
  ROS1 private node namespace: `/rog_map/occ`, `/rog_map/unk`,
  `/rog_map/inf_occ`, `/rog_map/inf_unk`, `/rog_map/frontier`, `/rog_map/esdf*`,
  `/rog_map/map_bound`, `/visualization_marker_array`, `/astar_*`, `/rrt_*`,
  plus `tf` (`world` -> `drone`). The RViz2 config
  `config/viz_default.rviz` is updated accordingly; run the nodes in the root
  namespace (or remap) so RViz2 finds the topics.
- **RViz2**: the config uses `rviz_common`/`rviz_default_plugins` classes and the
  `2D Goal Pose` tool publishing `/goal` (ROS1 `Goal3DTool` from MARSIM is not
  ported).
- **MARSIM** (`examples/MARSIM`) is a ROS1 simulator and is not ported; only
  `quadrotor_msgs/PositionCommand` is built for the examples. The OpenGL
  sensing node, RViz plugins and `perfect_drone_sim` remain ROS1 code.



## Acknowledgements

Special thanks to [ZJU-FAST-Lab](https://github.com/ZJU-FAST-Lab) and [HKUST Aerial Robotics Group](https://github.com/HKUST-Aerial-Robotics) for their great works.

* The MARSIM is modified from [MARSIM](https://github.com/hku-mars/MARSIM)

- The RRT* example was adapted from [ZJU-FAST-Lab's sampling-based path finding](https://github.com/ZJU-FAST-Lab/sampling-based-path-finding).
- Parts of ROG-Map and the A* example were inspired by [Ego-Planner](https://github.com/ZJU-FAST-Lab/ego-planner).
- The ESDF module was modified from [Fast-Planner](https://github.com/HKUST-Aerial-Robotics/Fast-Planner), with the addition of local map sliding functionality.
