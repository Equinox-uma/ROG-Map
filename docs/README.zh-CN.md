# ROG-Map（ROS 2 Jazzy）中文使用文档

本文档面向三类读者：

- **使用者**：编译、运行示例、调参（第 1–4 章）；
- **集成者**：在自己的 ROS 2 节点/规划器中使用 `rog_map` 库（第 5 章“对外接口”）；
- **开发者**：扩展地图、参数、可视化与规划器（第 6 章“二次开发指南”）。

> ROS 1（Melodic/Noetic）版本的相关说明请参考仓库 git 历史；本仓库当前分支仅支持 ROS 2 Jazzy。

---

## 1. 简介与仓库结构

ROG-Map 是一个**滚动占据栅格地图**（Rolling Occupancy Grid Map）实现，核心特性：

- 概率占据地图（prob map）+ 膨胀地图（inf map）双层结构；
- 可选 ESDF（欧氏符号距离场）与 frontier（边界）提取；
- 地图随机器人滑动（map sliding），内存占用恒定；
- 提供概率射线投射更新（raycasting）、未知区域推理（unk_inflation）；
- 自带 A\* 与 RRT\* 示例规划器，以及一组基于 `MarkerArray`/`PointCloud2` 的可视化工具。

```
ROG-Map/
├── rog_map/                       # 核心库（ROS 2 包 rog_map）
│   ├── include/
│   │   ├── rog_map/               # ROGMap / ProbMap / ESDFMap / InfMap / Config
│   │   └── utils/                 # 公共类型、参数加载器、可视化、计时器等
│   ├── src/                       # 实现
│   └── CMakeLists.txt
├── examples/
│   ├── rog_map_example/           # 示例：A*、RRT*、MARSIM 节点、launch、config、PCD
│   │   ├── Apps/                  # 可执行节点
│   │   ├── include/               # rog_astar / rog_rrt / utils
│   │   ├── launch/                # ROS 2 launch.py
│   │   └── config/                # ROS 2 参数 YAML + RViz2 配置
│   ├── MARSIM/                    # ROS 1 仿真器（本版本未移植，见 §7）
│   │   └── mars_quadrotor_msgs/   # 已改造为 ROS 2 接口包 quadrotor_msgs
│   └── simulation_pcd/
├── scripts/                       # 工具脚本（版本检查、调试位置指令发布等）
└── README.md                      # 英文说明
```

构建产物为三个 ROS 2 包：`quadrotor_msgs`、`rog_map`、`rog_map_example`。

---

## 2. 环境要求与编译

| 依赖 | 版本要求（Jazzy 环境实测） |
|---|---|
| Ubuntu | 24.04 |
| ROS 2 | Jazzy（`rclcpp` / `tf2_ros` / `sensor_msgs` / `nav_msgs` / `visualization_msgs`） |
| PCL | 1.14（`common` + `io`） |
| Eigen3 | 3.4 |
| libdw（可选） | 用于 backward-cpp 的符号化堆栈；缺失时自动降级，不影响编译 |

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ROG-Map
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

编译选项说明：

- 默认 `Release` 且 `-O3`；`ROG_MAP_USE_ORIGIN_AT_CORNER` 定义在 `rog_map` / `rog_map_example` 的 CMake 中（与 ROS 1 一致）；
- `rog_map` 以 `SHARED` 库导出，头文件安装到 `install/rog_map/include`，并提供 `rog_map::rog_map` 现代 CMake 目标。

> 若需要无 RViz 的纯构建（CI/服务器），直接 `colcon build` 即可，示例节点的 RViz 仅在启动 launch 时拉起。

---

## 3. 快速开始

### 3.1 A\* 示例（加载 PCD，离线规划）

```bash
ros2 launch rog_map_example astar_example.launch.py            # 带 RViz2
ros2 launch rog_map_example astar_example.launch.py rviz_enable:=false   # 无界面
```

预期日志：

```
[astar_example_node]: Start at: -12.730, -8.933, 1.000
[astar_example_node]: Goal at: 15.443, 0.365, 1.000
[astar_example_node]: Path found
```

### 3.2 RRT\* 示例

```bash
ros2 launch rog_map_example rrt_example.launch.py
```

### 3.3 MARSIM 示例（在线建图节点，等待外部点云/里程计）

```bash
ros2 launch rog_map_example marsim_example.launch.py
# 终端环境可用键盘发布位置指令（需要 rclpy）
python3 install/rog_map_example/lib/rog_map_example/keyboard_control.py
```

> `marsim_example` 只启动 ROG-Map 映射节点；MARSIM 仿真器本体尚未移植（见 §7），因此需要外部提供 `/cloud_registered` 与 `/lidar_slam/odom`。

### 3.4 常用 launch 参数

仓库自带的 launch 只暴露一个参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `rviz_enable` | `true` | 是否同时启动 RViz2 |

节点参数（`rog_map.*`）由 launch 中固定的 YAML 提供。如需临时覆盖（话题名、可视化开关等），直接用 `ros2 run` 启动节点并传 `--ros-args -p`：

```bash
ros2 run rog_map_example astar_example_node --ros-args \
  --params-file install/rog_map_example/share/rog_map_example/config/astar_example.yaml \
  -p rog_map.visualization.enable:=true \
  -p rog_map.pcd_name:=$HOME/ROG-Map/examples/rog_map_example/PCD/small_forest_002.pcd
```

如需固定自己的配置，复制 `config/astar_example.yaml` 修改后加 `--params-file your.yaml`（YAML 中的参数会覆盖前者）。

---

## 4. 参数系统

### 4.1 命名规则

ROS 1 的 `/` 层级参数在 ROS 2 中统一展开为**点分参数名**，所有参数都挂在节点参数前缀 `rog_map.` 之下：

| ROS 1 | ROS 2 |
|---|---|
| `rog_map/raycasting/p_hit` | `rog_map.raycasting.p_hit` |
| `rog_map/map_sliding/enable` | `rog_map.map_sliding.enable` |
| `rog_map/visualization/time_rate` | `rog_map.visualization.time_rate` |

YAML 写法（嵌套映射会被展开）：

```yaml
/**:
  ros__parameters:
    rog_map:
      resolution: 0.1              # → 参数 rog_map.resolution
      raycasting:
        p_hit: 0.9                 # → 参数 rog_map.raycasting.p_hit
```

`/**` 表示匹配任意节点名；也可以写成 `/astar_example_node: ros__parameters: { rog_map: {...} }`。

### 4.2 严格类型

ROS 2 的参数是强类型的，示例：

- 浮点必须带小数点：`0.1` ✅、`1` ❌（对 double 参数而言）；
- 整型数组必须全为整数：`[100, 100, 100]` ✅、`[100.0, 100.0]` ❌；
- 字符串不要加引号以外的隐式转换。

若类型不匹配，`ParamLoader` 会抛出带参数名与期望类型的异常，节点启动失败并在日志中指明具体参数。

### 4.3 参数表

下表“代码默认”取自 `rog_map/include/rog_map/rog_map_core/config.hpp`；“示例值”取自 `examples/rog_map_example/config/marsim_example.yaml`。

#### 4.3.1 地图与几何

| 参数 | 类型 | 代码默认 | 示例值 | 说明 |
|---|---|---|---|---|
| `resolution` | double | 0.1 | 0.1 | 概率地图分辨率 [m] |
| `inflation_resolution` | double | 0.1 | 0.2 | 膨胀地图分辨率 [m] |
| `inflation_step` | int | 1 | 1 | 膨胀搜索步数（网格数） |
| `unk_inflation_en` | bool | false | false | 是否对未知区域做推理膨胀 |
| `unk_inflation_step` | int | 1 | 1 | 未知区域膨胀步数 |
| `map_size` | double[3] | [10, 10, 0] | [50, 50, 6] | 局部地图尺寸 [m]；实际尺寸会被对齐到膨胀网格的整数倍，建议 z 维也给正数 |
| `fix_map_origin` | double[3] | [0, 0, 0] | [0, 0, 0] | 关闭滑动时的地图原点 [m] |
| `frontier_extraction_en` | bool | false | true | 是否提取 frontier（前沿）网格 |
| `virtual_ceil_height` | double | -0.1 | 9999.0 | 虚拟天花板高度 [m]，高于该面的点视为 OCCUPIED |
| `virtual_ground_height` | double | -0.1 | -9999.0 | 虚拟地面高度 [m]，低于该面的点视为 OCCUPIED |
| `load_pcd_en` | bool | false | false | 是否加载 PCD 初始化地图 |
| `pcd_name` | string | `map.pcd` | — | PCD 路径（launch 注入为 `rog_map.pcd_name`） |
| `intensity_thresh` | int | -1 | -10 | 强度过滤阈值，小于该值的点被忽略 |
| `point_filt_num` | int | 2 | 15 | 输入点云时间下采样倍数（1/k） |

#### 4.3.2 滑动地图

| 参数 | 类型 | 代码默认 | 示例值 | 说明 |
|---|---|---|---|---|
| `map_sliding.enable` | bool | true | true | 是否启用地图滑动 |
| `map_sliding.threshold` | double | -1.0 | 0.3 | 触发滑动的最小距离 [m]；<0 表示按尺寸百分比 |

#### 4.3.3 ESDF

| 参数 | 类型 | 代码默认 | 示例值 | 说明 |
|---|---|---|---|---|
| `esdf.enable` | bool | false | true | 是否维护 ESDF |
| `esdf.resolution` | double | 0.2 | 0.1 | ESDF 分辨率 [m] |
| `esdf.local_update_box` | double[3] | [5, 5, 3] | [5, 5, 3] | ESDF 局部更新范围 [m] |

#### 4.3.4 ROS 输入回调

| 参数 | 类型 | 代码默认 | 示例值 | 说明 |
|---|---|---|---|---|
| `ros_callback.enable` | bool | false | true | 是否自动订阅点云/里程计更新地图 |
| `ros_callback.cloud_topic` | string | `/cloud_registered` | `/cloud_registered` | 点云话题（`sensor_msgs/PointCloud2`，需含 intensity 字段） |
| `ros_callback.odom_topic` | string | `/lidar_slam/odom` | `/lidar_slam/odom` | 里程计话题（`nav_msgs/Odometry`） |
| `ros_callback.odom_timeout` | double | 0.05 | 2.0 | 里程计超时 [s]；超时后停止更新并打印警告 |

#### 4.3.5 可视化

| 参数 | 类型 | 代码默认 | 示例值 | 说明 |
|---|---|---|---|---|
| `visualization.enable` | bool | false | true | 是否发布可视化话题 |
| `visualization.use_dynamic_reconfigure` | bool | false | false | 是否允许运行时 `ros2 param set` 修改可视化范围 |
| `visualization.pub_unknown_map_en` | bool | false | false | 是否发布未知区域点云 |
| `visualization.frame_id` | string | `world` | `world` | 所有消息与 TF 的参考坐标系 |
| `visualization.time_rate` | double | 0.0 | 10.0 | 定时可视化频率 [Hz]；0 表示不按时间触发 |
| `visualization.frame_rate` | int | 0 | 0 | 按帧触发频率 [Hz]；0 表示不按帧触发 |
| `visualization.range` | double[3] | [0, 0, 0] | [50, 50, 6] | 可视化范围 [m] |

运行时修改示例（`use_dynamic_reconfigure` 为 true 时生效）：

```bash
ros2 param set /astar_example_node rog_map.visualization.x_upper_bound 60.0
```

#### 4.3.6 概率射线投射

| 参数 | 类型 | 代码默认 | 示例值 | 说明 |
|---|---|---|---|---|
| `raycasting.enable` | bool | true | true | 关闭后只维护占据信息，其余为未知 |
| `raycasting.batch_update_size` | int | 1 | 1 | 每批处理的射线数 |
| `raycasting.unk_thresh` | double | 0.70 | 1.0 | 非占据网格判为未知的阈值，取值 [0,1]；1.0 最激进 |
| `raycasting.p_hit` | float | 0.70 | 0.9 | 命中概率 |
| `raycasting.p_miss` | float | 0.70 | 0.49 | 未命中概率 |
| `raycasting.p_min` | float | 0.12 | 0.12 | 概率下界 |
| `raycasting.p_max` | float | 0.97 | 0.98 | 概率上界 |
| `raycasting.p_occ` | float | 0.80 | 0.85 | 判为占据的概率阈值 |
| `raycasting.p_free` | float | 0.30 | 0.499 | 判为空闲的概率阈值 |
| `raycasting.ray_range` | double[2] | [0.3, 10] | [0.0, 5.0] | 射线投射的 [min, max] 距离 [m] |
| `raycasting.local_update_box` | double[3] | [999, 999, 999] | [50, 50, 5] | 局部更新范围 [m] |

---

## 5. 对外接口

### 5.1 ROS 话题

#### 订阅（`ros_callback.enable = true` 时）

| 话题 | 消息类型 | 队列 | 说明 |
|---|---|---|---|
| `ros_callback.odom_topic`（默认 `/lidar_slam/odom`） | `nav_msgs/msg/Odometry` | 1 | 机器人位姿；同时广播 `world → drone` 的 TF |
| `ros_callback.cloud_topic`（默认 `/cloud_registered`） | `sensor_msgs/msg/PointCloud2` | 1 | 与 odom 同坐标系的点云 |

> 点云与里程计被假定为**同一坐标系**，ROG-Map 不做跨坐标系变换；请先完成点云去畸变/对齐再送入。

#### 发布

| 话题 | 消息类型 | 队列 | 触发条件 | 说明 |
|---|---|---|---|---|
| `/rog_map/occ` | `sensor_msgs/msg/PointCloud2` | 1 | `visualization.enable` | 占据栅格中心点 |
| `/rog_map/unk` | `sensor_msgs/msg/PointCloud2` | 1 | 同上 + `pub_unknown_map_en` | 未知栅格中心点 |
| `/rog_map/inf_occ` | `sensor_msgs/msg/PointCloud2` | 1 | 同上 | 膨胀后占据点 |
| `/rog_map/inf_unk` | `sensor_msgs/msg/PointCloud2` | 1 | 同上 + `pub_unknown_map_en` | 膨胀后未知点 |
| `/rog_map/frontier` | `sensor_msgs/msg/PointCloud2` | 1 | `frontier_extraction_en` | frontier 点 |
| `/rog_map/esdf` | `sensor_msgs/msg/PointCloud2` | 1 | `esdf.enable` | 正 ESDF 表面点 |
| `/rog_map/esdf/neg` | `sensor_msgs/msg/PointCloud2` | 1 | `esdf.enable` | 负 ESDF 点 |
| `/rog_map/esdf/occ` | `sensor_msgs/msg/PointCloud2` | 1 | `esdf.enable` | 占据面 ESDF 点 |
| `/rog_map/map_bound` | `visualization_msgs/msg/MarkerArray` | 1 | 始终 | 局部地图边界框 |

所有消息 `header.frame_id = visualization.frame_id`（默认 `world`）。

#### TF

| 父 | 子 | 内容 |
|---|---|---|
| `visualization.frame_id`（默认 `world`） | `drone` | 由 odom 消息转换而来，随每条 odom 更新 |

RViz2 中把 Fixed Frame 设为 `world` 即可直接显示所有话题（消息自带 frame，不依赖 TF）。

### 5.2 C++ 公共 API

#### 5.2.1 头文件与命名空间

```cpp
#include <rog_map/rog_map.h>          // ROGMap（含 ProbMap）
#include <utils/common_lib.hpp>        // Vec3f / Pose / PointCloud / GridType 等
```

命名空间：`rog_map`。CMake 目标：`rog_map::rog_map`。

#### 5.2.2 `rog_map::ROGMap`

```cpp
namespace rog_map {
    typedef pcl::PointXYZINormal PointType;
    typedef pcl::PointCloud<PointType> PointCloudXYZIN;

    class ROGMap : public ProbMap {
    public:
        typedef shared_ptr<ROGMap> Ptr;

        explicit ROGMap(const rclcpp::Node::SharedPtr &nh);
        ~ROGMap() = default;

        bool isLineFree(const Vec3f &start_pt, const Vec3f &end_pt,
                        const double &max_dis = 999999,
                        const vec_Vec3i &neighbor_list = vec_Vec3i{}) const;
        bool isLineFree(const Vec3f &start_pt, const Vec3f &end_pt,
                        Vec3f &free_local_goal, const double &max_dis = 999999,
                        const vec_Vec3i &neighbor_list = vec_Vec3i{}) const;
        bool isLineFree(const Vec3f &start_pt, const Vec3f &end_pt,
                        const bool & use_inf_map = false,
                        const bool & use_unk_as_occ = false) const;

        void updateMap(const PointCloud &cloud, const Pose &pose);

        RobotState getRobotState() const;
        const std::string &getFrameId() const;
    };
}
```

要点：

- **构造即初始化**：`ROGMap(nh)` 从节点参数读取 `rog_map.*` 并建立内部地图（若 `load_pcd_en` 为真还会加载 PCD）；随后若 `ros_callback.enable` 为真则自行订阅话题。节点必须使用**多线程执行器**（见 §6.1）。
- `updateMap(cloud, pose)`：手动更新入口。`cloud` 为 `pcl::PointCloud<pcl::PointXYZINormal>`（仅用 xyz 与 intensity），`pose` 为 `std::pair<Vec3f, Quaterniond>`（世界系下的位置与姿态）。
- `isLineFree`：两版本，第二版本会输出可到达的最远点 `free_local_goal`；第三版本提供 `use_inf_map`/`use_unk_as_occ` 开关。
- `getRobotState()`：返回最近一次更新的 `RobotState`（含位置 `p`、速度 `v`、姿态 `q`、`rcv` 标志等）。

#### 5.2.3 `rog_map::ProbMap` 查询接口（ROGMap 继承）

```cpp
bool isOccupied(const Vec3f &pos) const;
bool isUnknown(const Vec3f &pos) const;
bool isKnownFree(const Vec3f &pos) const;
bool isOccupiedInflate(const Vec3f &pos) const;      // 膨胀后占据
bool isUnknownInflate(const Vec3f &pos) const;
bool isKnownFreeInflate(const Vec3f &pos) const;
bool isFrontier(const Vec3f &pos) const;
bool isFrontier(const Vec3i &id_g) const;

GridType getGridType(Vec3i &id_g) const;             // 注意：id_g 非 const 引用
GridType getGridType(const Vec3f &pos) const;
GridType getInfGridType(const Vec3f &pos) const;
double   getMapValue(const Vec3f &pos) const;        // 原始概率值 [0,1]

void boxSearch(const Vec3f &box_min, const Vec3f &box_max,
               const GridType &gt, vec_E<Vec3f> &out_points) const;
void boxSearchInflate(const Vec3f &box_min, const Vec3f &box_max,
                      const GridType &gt, vec_E<Vec3f> &out_points) const;
void boundBoxByLocalMap(Vec3f &box_min, Vec3f &box_max) const;

Vec3f getLocalMapOrigin() const;
Vec3f getLocalMapSize() const;
double getResolution() const;
double getInfResolution() const;

void updateOccPointCloud(const PointCloud &input_cloud);   // 仅更新占据（无概率）
void updateProbMap(const PointCloud &cloud, const Pose &pose);
void writeTimeConsumingToLog(std::ofstream &log_file);
void writeMapInfoToLog(std::ofstream &log_file);
```

#### 5.2.4 基础类型（`utils/common_lib.hpp`）

```cpp
namespace rog_map {
    typedef double decimal_t;
    using Vec3i = Eigen::Matrix<int, 3, 1>;
    using Vec3f = Eigen::Matrix<decimal_t, 3, 1>;      // 等价于 Eigen::Vector3d
    using Quatf = Eigen::Quaterniond;
    using Pose  = std::pair<Vec3f, Eigen::Quaterniond>;

    template<typename T>
    using vec_E = std::vector<T, Eigen::aligned_allocator<T>>;
    using vec_Vec3i = vec_E<Vec3i>;
    using vec_Vec3f = vec_E<Vec3f>;

    typedef pcl::PointXYZINormal PclPoint;
    typedef pcl::PointCloud<PclPoint> PointCloud;

    enum GridType {
        UNDEFINED = 0,
        UNKNOWN = 1,
        OUT_OF_MAP,      // = 2
        OCCUPIED,        // = 3
        KNOWN_FREE,      // = 4
        FRONTIER,        // = 5
    };

    struct RobotState {
        Vec3f p, v, a, j;
        double yaw;
        double rcv_time;
        bool rcv{false};
        Quatf q;
    };
}
```

> 注意：没有 `FREE` 枚举，空闲是 `KNOWN_FREE`；没有 `Vec3d` 类型（`Vec3f` 本身就是 double 标量）。

#### 5.2.5 ESDF

ESDF 地图由 `ProbMap` 以 `std::shared_ptr<ESDFMap> esdf_map_`（**protected**）持有，公开接口在 `ESDFMap` 上：

```cpp
double getDistance(const Vec3f &pos) const;
double getDistance(const Vec3i &id_g) const;
void   updateESDF3D(const Vec3f &cur_odom);
void   evaluateEDT(const Eigen::Vector3d& pos, double& dist);
void   evaluateFirstGrad(const Eigen::Vector3d& pos, Eigen::Vector3d& grad);
void   evaluateSecondGrad(const Eigen::Vector3d& pos, Eigen::Vector3d& grad);
```

`esdf_map_` 为 `ProbMap` 的 **protected** 成员：派生类可直接访问；非派生类需要在派生一层或修改访问权限后使用，并自行负责与地图更新线程的同步。普通用户一般只需订阅 `/rog_map/esdf*` 话题，或调用 `evaluateEDT/evaluateFirstGrad` 做距离场查询。

### 5.3 示例规划器接口（`rog_map_example`）

A\*（`examples/rog_map_example/include/rog_astar/rog_astar.hpp`，命名空间 `rog_astar`）：

```cpp
class AStar {
public:
    typedef shared_ptr<AStar> Ptr;
    AStar(const rclcpp::Node::SharedPtr &nh, const rog_map::ROGMap::Ptr& map_ptr);

    void getExampleStartGoal(Vec3f& start, Vec3f& goal);
    bool pathSearch(const Vec3f& start, const Vec3f& goal,
                    const double& max_time, const int& flag);
    bool runExample();
    rog_map::vec_Vec3f getPath() const;   // RRTStar::getPath 返回 std::vector<Eigen::Vector3d>
};
```

RRT\*（`rog_rrt/rog_rrt.hpp`，命名空间 `rog_rrt`）：`RRTStar`，接口同上（`PlanSetting ps_` 为 public，可直接设置）。

搜索标志位（`rog_astar::*` 定义于 `rog_astar/types.hpp`；`rog_rrt::*` 定义于 `rog_rrt.hpp`）：

| 标志 | 值 | 含义 |
|---|---|---|
| `ON_INF_MAP` | 1 | 在膨胀地图上搜索 |
| `ON_PROB_MAP` | 2 | 在概率地图上搜索 |
| `UNKNOWN_AS_OCCUPIED` | 4 | 未知视为占据 |
| `UNKNOWN_AS_FREE` | 8 | 未知视为自由 |
| `USE_INF_NEIGHBOR` | 16 | 邻居检查使用膨胀地图 |

启发式类型：`DIAG=0`、`MANH=1`、`EUCL=2`（`ps_.heu_type`）。

使用示例：

```cpp
auto astar = std::make_shared<rog_astar::AStar>(nh, map_ptr);
rog_map::Vec3f s(-12.7, -8.9, 1.0), g(15.4, 0.4, 1.0);
if (astar->pathSearch(s, g, 1.0, rog_astar::ON_INF_MAP | rog_astar::UNKNOWN_AS_FREE)) {
    for (const auto &p : astar->getPath()) { /* 使用路径 */ }
}
```

### 5.4 可视化工具（`examples/rog_map_example/include/utils/visualization.hpp`）

命名空间 `visualization`，构造时绑定节点：

```cpp
visualization::Visualization viz(nh);
viz.setFrameId("world");
viz.registe<visualization_msgs::msg::MarkerArray>("/my_markers");   // 注意原拼写 registe
viz.visualize_path(path, "/my_path");
viz.visualize_a_ball(Eigen::Vector3d(0,0,0), 0.5, "/my_balls", visualization::red);
viz.clearMarker("/my_balls");
```

| 方法 | 说明 |
|---|---|
| `visualize_a_ball(center, r, topic, color, a, idx)` | 球体 Marker |
| `visualize_balls(balls, topic, color, a)` | 多个 `BALL` |
| `visualize_ellipsoids(ellipsoids, topic, color, a)` | 多个 `ELLIPSOID` |
| `visualize_pointcloud(pc, topic)` | 点云（`sensor_msgs/PointCloud2`） |
| `visualize_path(path, topic)` | 路径折线 |
| `visualize_path_list(path_list, topic, color, scale)` | 多条路径 |
| `visualize_traj(traj, topic)` / `visualize_traj_list(traj_list, topic, color, scale)` | 轨迹 |
| `visualize_pairline(pairline, topic, color, scale, id)` | 线段对（`std::pair<Vector3d, Vector3d>` 容器） |
| `visualize_arrows(arrows, topic, color)` | 箭头 |
| `visualize_bounding_box(box_min, box_max, topic, color, size_x)` | 包围盒 |
| `registe<MsgT>(topic)` | 注册发布者（模板参数为消息类型） |
| `clearMarker(topic)` | 清空该话题的 Marker |

颜色枚举：`visualization::white/red/green/blue/yellow/chartreuse/black/gray/orange/purple/pink/steelblue`。

---

## 6. 二次开发指南

### 6.1 在自有 ROS 2 节点中集成（推荐方式）

#### CMake

```cmake
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rog_map REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)

add_executable(my_node src/my_node.cpp)
target_include_directories(my_node PRIVATE ${PCL_INCLUDE_DIRS} ${Eigen3_INCLUDE_DIRS})
target_link_libraries(my_node rog_map::rog_map ${PCL_LIBRARIES})
```

#### 代码骨架

```cpp
#include <rclcpp/rclcpp.hpp>
#include <rog_map/rog_map.h>

class MyPlanner : public rclcpp::Node {
public:
    explicit MyPlanner(const rog_map::ROGMap::Ptr &map) : Node("my_planner"), map_(map) {}

    void feed(const rog_map::PointCloud &cloud, const rog_map::Pose &pose) {
        map_->updateMap(cloud, pose);
    }

private:
    rog_map::ROGMap::Ptr map_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("my_planner");
    // ⚠️ 注意：不要在节点构造函数里 shared_from_this()，此时对象尚未被 shared_ptr 接管；
    //    应像这里一样先构造节点，再创建 ROGMap
    auto map = std::make_shared<rog_map::ROGMap>(node);
    auto planner = std::make_shared<MyPlanner>(map);

    // ⚠️ 必须用多线程执行器：ROGMap 内部把地图回调和可视化回调放在
    //    两个互斥回调组里，单线程 spin 会让二者相互阻塞
    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(node);
    exec.add_node(planner);
    exec.spin();
    rclcpp::shutdown();
    return 0;
}
```

#### 参数

所有参数都挂在 `rog_map.` 前缀下，例如传入：

```bash
ros2 run my_pkg my_node --ros-args \
  -p rog_map.resolution:=0.1 \
  -p rog_map.map_size:="[50.0, 50.0, 6.0]"
```

或用 YAML（`--params-file`）：

```yaml
/my_planner:
  ros__parameters:
    rog_map:
      resolution: 0.1
      visualization:
        enable: true
        frame_id: world
```

#### 两种数据输入方式

| 方式 | 适用场景 | 要点 |
|---|---|---|
| `ros_callback.enable = true` | 已有标准 odom + 点云 | 话题名可配；`odom_timeout` 超时后停止更新 |
| 手动 `updateMap()` | 自研前端/仿真/离线回放 | 自己控制频率与位姿来源；仍需保证位姿与点云同系、时间对齐 |

### 6.2 自定义规划器 / 代价函数

查询接口足以实现常用规划器：

```cpp
// 1) 直线可达性检查（带最远可达点）
rog_map::Vec3f goal_local;
bool reachable = map_->isLineFree(start, goal, goal_local, 5.0);

// 2) 栅格占用查询（-1 表示越界/OOT）
rog_map::Vec3f p;
bool occ  = map_->isOccupied(p);        // 概率地图占据
bool occi = map_->isOccupiedInflate(p); // 膨胀地图占据
bool unk  = map_->isUnknown(p);
bool free = map_->isKnownFree(p);

// 3) 类型查询（用于代价、frontier 判断）
auto gt = map_->getGridType(p);         // UNDEFINED/UNKNOWN/OUT_OF_MAP/OCCUPIED/KNOWN_FREE/FRONTIER

// 4) 批量取点（可视化/前沿检测）
rog_map::vec_E<rog_map::Vec3f> frontier_pts;
map_->boxSearch(min_pt, max_pt, rog_map::FRONTIER, frontier_pts);

// 5) 局部地图范围
auto origin = map_->getLocalMapOrigin();
auto size   = map_->getLocalMapSize();
```

规划器通常需要的分辨率：`map_->getInfResolution()`（膨胀网格）与 `map_->getResolution()`（概率网格）。

### 6.3 扩展参数

新增一个参数需要三步（以“新增 `my_feature.threshold`”为例）：

1. **登记**：在 `rog_map/include/rog_map/rog_map_core/config.hpp` 的构造函数中加一行：

   ```cpp
   param_loader_.load("my_feature.threshold", my_threshold, 0.5);
   ```

   同时在 `Config` 类里声明成员 `double my_threshold;`。`ParamLoader` 会自动：声明参数（带默认值）、在参数名后追加 `rog_map.` 前缀、类型不匹配时抛出异常。

2. **配置**：在 `examples/rog_map_example/config/*.yaml` 对应位置加：

   ```yaml
   rog_map:
     my_feature:
       threshold: 0.5
   ```

3. **使用**：在实现代码中读取 `cfg_.my_threshold`。

> 参数命名约定：`cfg_` 内的成员用下划线命名，YAML/参数名保持“模块.字段”的点分形式，二者通过 `ParamLoader` 的键名映射，不要直接手写字符串参数名。

### 6.4 扩展可视化

- 复用 `visualization::Visualization`：调用 `registe<MsgT>(topic)` 后即可反复 `visualize_*`，无需重复创建发布者；
- 在 `ROGMap` 内部发布：在 `VisualizeMap` 中增加 `rclcpp::Publisher<...>::SharedPtr`，在 `vizCallback()` 中填充消息并 `publish`；
- 新增消息类型时记得在 CMake 中 `find_package` 对应消息包并在 `target_link_libraries` 里链接。

### 6.5 扩展/替换子地图

`ProbMap` 组合了 `InfMap` 与 `ESDFMap`（`CounterMap` 家族），均由 `SlidingMap` 提供滑动逻辑。若要替换为自定义结构：

- 继承 `SlidingMap`/`CounterMap`，实现 `resetLocalMap()`、`resetCell()` 等纯虚函数；
- 在 `ProbMap::initProbMap()` 中实例化你的类型；
- 保持 `getGridType`/`is*` 的语义（`UNKNOWN` 与 `KNOWN_FREE` 的边界要一致），否则 A\*/RRT\* 的未知处理逻辑会失效。

### 6.6 常见问题（FAQ）

**Q1：启动时报“参数类型不匹配”**
ROS 2 强类型。检查 YAML 中 double 是否带小数点、int 数组是否全为整数（如 `[100.0, 100.0]` 对 `int[]` 非法）。

**Q2：地图不更新 / 一直没有 /rog_map/occ**
- 检查 `ros_callback.enable` 或是否调用了 `updateMap()`；
- 检查 odom 是否超时（`ros_callback.odom_timeout`）；
- 检查点云 `frame_id` 与 odom 是否一致（不做变换）；
- 检查 `visualization.enable` 是否为 true。

**Q3：程序在单线程 `spin()` 下卡死**
ROG-Map 内部按回调组区分地图与可视化回调，必须使用 `MultiThreadedExecutor`。

**Q4：RViz2 中如何设置目标点？**
原 ROS 1 的 `Goal3DTool` 未移植。在 RViz2 中用 **2D Goal Pose**（快捷键 `G`）选点；仓库自带的 `viz_default.rviz` 已把 `SetGoal` 工具的话题配置为 `/goal`（`geometry_msgs/PoseStamped`），示例节点会把点击高度固定为 `1.0 m` 并交替视为起点/终点。

**Q5：`ros2 launch ... rviz_enable:=true` 报 RViz 相关错误**
RViz2 需要在有图形环境/`DISPLAY` 的终端启动；无界面服务器请用 `rviz_enable:=false`，并自行 `ros2 run rviz2 rviz2 -d <config>`（仅在有显示时）。

**Q6：PCD 路径无效**
`pcd_name` 需为绝对路径（launch 中通过 `pcd_file` 参数注入）；相对路径会相对当前工作目录解析。

**Q7：话题名为什么是 `/rog_map/occ` 而不是 `/rm_node/rog_map/occ`？**
ROS 2 版本统一使用全局相对名（节点内部以相对名创建，最终解析为 `/rog_map/...`），RViz2 配置与脚本已同步；如需命名空间隔离，启动时加 `--ros-args -r __ns:=/uav1`。

---

## 7. 与 ROS 1 版本的差异 / 已知限制

1. **MARSIM 仿真器本体未移植**：`examples/MARSIM` 下除 `mars_quadrotor_msgs` 外的包仍为 ROS 1 代码，已加 `COLCON_IGNORE` 排除，避免 `colcon build` 失败。`marsim_example` 因而只启动映射节点。
2. **RViz 插件未移植**：MARSIM 的 `rviz_plugins`（含 3D Goal 工具）为 ROS 1 插件；ROS 2 下使用内置 `2D Goal Pose`。
3. **参数命名与类型**：`/` → `.`，严格类型校验（见 §4）。
4. **动态参数**：ROS 1 `dynamic_reconfigure` 改为 ROS 2 参数回调，命名空间为 `rog_map.visualization.*`。
5. **TF**：由节点内 `tf2_ros::TransformBroadcaster` 发布 `world → drone`；上游若已有同名 TF，请在参数中改 `visualization.frame_id` 避免冲突。
6. **执行器要求**：串行 `spin()` 会与内部回调组冲突，必须多线程执行器。

---

## 8. 故障排查速查表

| 现象 | 可能原因 | 处理 |
|---|---|---|
| 编译报 `rog_map/rog_map.h: No such file` | 未 source 或未 `find_package(rog_map)` | `source install/setup.bash`，CMake 里 `target_link_libraries(... rog_map::rog_map)` |
| 启动即退出，日志含“参数 xxx 类型不匹配” | YAML 类型错误 | 按 §4.2 修正 |
| 订阅了话题但地图为空 | 点云无 intensity 字段 / odom 超时 / frame 不一致 | 检查消息字段与时间戳 |
| 地图边缘闪烁或频繁重载 | `map_sliding.threshold` 过小 | 调大阈值（如 0.3→0.5） |
| ESDF 话题不存在 | `esdf.enable=false` 或 `esdf` 未初始化 | 打开参数并确认 `esdf.resolution` |
| 中文路径/PCD 加载失败 | 路径含空格或相对路径 | 使用绝对路径并加引号 |
| `ros2 param set` 无效 | `use_dynamic_reconfigure=false` | 设为 true 后重启节点 |
