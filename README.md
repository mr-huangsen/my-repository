# IGV 规划与控制

基于 ROS 2 的车辆局部轨迹规划与跟踪控制工程，包含自定义消息、Lattice/CILQR 规划、LQR/MPC/纯跟踪控制，以及 Gazebo 仿真示例。

本文中的命令均在**工作区根目录**执行，即包含 `src/` 和 `sim_examples/` 的目录。新开终端时，需要重新加载 ROS 和工作区环境。

## 目录结构

```text
工作区/
├── src/
│   ├── igv_msgs/                 # 定位、轨迹、控制和障碍物消息
│   ├── plan/
│   │   ├── src/                  # 数据接收、规划流程及节点入口
│   │   ├── plan_type_src/        # Lattice、CILQR 等算法源码
│   │   ├── common/               # 坐标转换、几何、平滑及 QP 求解
│   │   ├── config/               # plan.yaml、ilqr.yaml
│   │   ├── launch/               # 规划调试和测试启动文件
│   │   ├── rviz2/                # RViz 配置
│   │   └── logs/                 # 运行时生成的规划日志
│   └── control/
│       ├── src/                  # 数据接收、控制流程及节点入口
│       ├── include/              # 控制器、参数和日志接口
│       ├── common/               # 微分跟踪器及 QP 求解
│       ├── config/               # control.yaml、compensation.yaml
│       ├── launch/               # 控制调试启动文件
│       └── logs/                 # 运行时生成的控制日志
├── sim_examples/
│   ├── straight_road.sdf         # 道路、车辆及箱体障碍物场景
│   └── publish_road.py           # Gazebo 与 ROS 的状态及控制通信
├── build/                        # colcon 构建输出
└── install/                      # colcon 安装输出
```

## 模块与数据流

| 功能包 | 主要职责 | 可执行程序 |
| --- | --- | --- |
| `igv_msgs` | 定义定位、轨迹、底盘状态、控制指令及箱体障碍物接口 | 无 |
| `plan` | 接收定位、里程计、参考线、道路边界和障碍物，生成局部轨迹 | `plan_node`、`plan_test_node` |
| `control` | 跟踪局部轨迹，输出底盘控制与仿真速度指令 | `control_node`、`stop_test` |

```mermaid
flowchart LR
    G[Gazebo] -->|状态、道路、障碍物| B[publish_road.py]
    B -->|定位、里程计、道路、障碍物| P[plan_node]
    B -->|定位、里程计| C[control_node]
    P -->|/trajectory_path| C
    C -->|/sim_cmd_vel| B
    B -->|Gazebo Twist| G
    C -->|/cmd_vel| V[底盘接口]
```

`plan/src/datapool.cpp` 和 `control/src/datapool.cpp` 分别负责参数读取、消息接收和共享数据管理。`plan/src/plan.cpp` 组织规划、轨迹拼接和发布；`control/src/workflow.cpp` 组织轨迹匹配、纵横向控制、停车及指令发布。

当前规划周期为 `run_dt = 0.1 s`，控制周期为 `20 ms`。两者均使用节点时钟驱动定时器，仿真时受 `/clock` 控制。

## 环境与依赖

当前开发环境为 Ubuntu 24.04、ROS 2 Jazzy，C++ 标准为 C++17。构建需要 CMake、编译器、colcon，以及以下依赖：

| 类别 | 依赖 |
| --- | --- |
| ROS 2 | `ament_cmake`、`rclcpp`、`std_msgs`、`geometry_msgs`、`nav_msgs`、`sensor_msgs`、`builtin_interfaces`、`tf2`、`tf2_ros`、`tf2_geometry_msgs`、`ament_index_cpp` |
| 消息生成 | `rosidl_default_generators`、`rosidl_default_runtime` |
| C++ 库 | Eigen3、Boost、TBB、spdlog、Threads、OSQP、yaml-cpp |
| 启动与调试 | `launch`、`launch_ros`、`launch_xml`；调试 launch 还需要 GDB |
| 仿真脚本 | `rclpy`、`rosgraph_msgs`、Python protobuf、`gz.msgs10`、`gz.transport13`，以及可运行示例场景的 Gazebo Sim |

求解器使用 **OSQP 0.6 系列 C API**，当前环境版本为 0.6.3。`control` 通过 CMake 查找 `osqp/osqp.h` 和 `libosqp`；`plan/CMakeLists.txt` 当前将库路径写为 `/usr/local/lib/libosqp.so`，安装在其他目录时需调整。

`control/package.xml` 仍声明了 `vcu_msgs`，但当前 CMake 和源码未直接使用它；自动解析依赖时需留意这一历史声明。

## 编译

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select igv_msgs plan control --symlink-install
source install/setup.bash
```

修改 `.msg` 文件后，应重新构建 `igv_msgs` 以及使用这些消息的节点。修改 C++ 源码后重新编译；配置文件是否同步到安装目录取决于安装方式，使用源码路径启动可直接读取对应 YAML。

## 启动规划与控制

以下为不经过 GDB 的启动方式。每条节点启动命令放在独立终端运行，并先执行：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

规划节点：

```bash
ros2 run plan plan_node --ros-args \
  --params-file src/plan/config/ilqr.yaml \
  -p plan_config:=src/plan/config/plan.yaml \
  -p use_sim_time:=true
```

控制节点：

```bash
ros2 run control control_node --ros-args \
  --params-file src/control/config/compensation.yaml \
  --params-file src/control/config/control.yaml \
  -p use_sim_time:=true
```

实车或使用系统时间的数据源，应改为 `use_sim_time:=false`，并使消息时间戳与节点时钟保持一致。使用仿真时间时，必须有 `/clock` 发布且仿真处于运行状态，否则规划和控制定时器不会正常推进。

已有调试启动文件会加载安装目录中的参数，并通过 GDB 启动节点，当前均设置了 `use_sim_time=true`：

```bash
ros2 launch plan plan_gdb.launch.xml
ros2 launch control control_gdb.launch.xml
```

## Gazebo 闭环仿真

启动示例场景：

```bash
gz sim -r sim_examples/straight_road.sdf
```

在另一个已加载 ROS 和工作区环境的终端启动通信脚本：

```bash
python3 sim_examples/publish_road.py
```

然后按上一节启动规划与控制节点。该脚本直接使用 Gazebo Transport，不需要额外启动 `ros_gz_bridge` 来转发本文所列接口。

脚本读取车辆原生三维里程计和 IMU，发布 ROS 定位、里程计、IMU、重力补偿后的线加速度及仿真时钟；从在线场景读取道路几何、位姿和箱体碰撞体，发布参考线、左右边界及障碍物快照。控制端的 `/sim_cmd_vel` 会转发到 Gazebo 的 `/model/<model_name>/cmd_vel`。

| 脚本参数 | 默认值 | 含义 |
| --- | --- | --- |
| `model_name` | `vehicle_blue` | Gazebo 车辆模型名称 |
| `world_name` | `straight_road` | Gazebo 世界名称 |
| `road_model_name` | `road_surface` | 道路模型名称 |
| `path_spacing` | `0.2` | 道路采样间距，单位 m，必须为正数 |
| `publish_clock` | `true` | 是否转发 Gazebo 时钟到 ROS |
| `exclude_obstacle_models` | `ground`、`ground_plane`、`road_surface`、`edge_lines` | 障碍物提取时排除的模型；脚本也会排除自车和所选道路模型 |

例如已有其他节点桥接 `/clock` 时：

```bash
python3 sim_examples/publish_road.py --ros-args -p publish_clock:=false
```

障碍物消息只包含 box 碰撞体，默认包括路缘等实体箱体；非 box 几何不会出现在该快照中。`/vehicle/acceleration` 为 `map` 坐标系的线加速度，仅 `accel.linear` 有效，目前 `plan`、`control` 数据池均未订阅该话题。

## ROS 话题接口

### 输入

| 话题 | 类型 | 接收方 | 用途 |
| --- | --- | --- | --- |
| `/localization` | `igv_msgs/msg/Location` | plan、control | 位置、姿态及定位状态 |
| `/odom` | `nav_msgs/msg/Odometry` | plan、control | 纵向速度与横摆角速度 |
| `/road_info/reference_line` | `nav_msgs/msg/Path` | plan | 道路参考线 |
| `/road_info/left_bound` | `nav_msgs/msg/Path` | plan | 左边界 |
| `/road_info/right_bound` | `nav_msgs/msg/Path` | plan | 右边界 |
| `/obstacles/boxes` | `igv_msgs/msg/ObstacleBoxArray` | plan | 箱体障碍物完整快照，要求 `header.frame_id=map` |
| `/local_costmap` | `nav_msgs/msg/OccupancyGrid` | plan | 数据池接收的局部栅格地图 |
| `/trajectory_path` | `igv_msgs/msg/LocalTrajectory` | control | 规划轨迹及停车标志 |
| `/iccp_status` | `igv_msgs/msg/ICCPStatus` | control | 底盘状态和当前前轮转角 |
| `/turnlight_command` | `std_msgs/msg/Int8` | control | 外部转向灯指令 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 启用仿真时间的节点 | ROS 仿真时钟 |

控制端的速度和横摆角速度来自 `/odom`，前轮转角来自 `/iccp_status.current_angle`。定位、参考线和道路边界需使用一致的坐标系；当前数据接收流程不会自动做 TF 坐标转换。

### 输出

| 话题 | 类型 | 发布方 | 用途 |
| --- | --- | --- | --- |
| `/trajectory_path` | `igv_msgs/msg/LocalTrajectory` | plan | 供控制使用的局部轨迹 |
| `/plan_start_point` | `geometry_msgs/msg/PoseStamped` | plan | 规划起点可视化 |
| `/visualized_trajectory_path` | `nav_msgs/msg/Path` | plan | 轨迹可视化 |
| `/smooth_path` | `nav_msgs/msg/Path` | plan | 平滑路径可视化 |
| `/cmd_vel` | `igv_msgs/msg/ControlInformation` | control | 速度、前轮转角、制动、扭矩等底盘指令 |
| `/sim_cmd_vel` | `geometry_msgs/msg/Twist` | control | 仿真线速度和航向角速度指令 |
| `/control_status` | `igv_msgs/msg/ControlStatus` | control | 轨迹检查、定位、求解及偏差等状态 |
| `/voice_keyword` | `std_msgs/msg/String` | control | 前进、后退、转向及停车状态关键词 |
| `/imu/data` | `sensor_msgs/msg/Imu` | 仿真脚本 | IMU 数据 |
| `/vehicle/acceleration` | `geometry_msgs/msg/AccelStamped` | 仿真脚本 | 重力补偿后的线加速度 |

**`/cmd_vel` 是本工程的自定义底盘消息，不是 `Twist`。** 仿真或其他需要标准速度消息的接口应连接 `/sim_cmd_vel`。

### 轨迹与单位约定

`LocalTrajectory` 由 `Position[] waypoint` 和 `int32 flag_stop` 组成：

| `flag_stop` | 控制端行为 |
| --- | --- |
| `0` | 更新轨迹，至少需要两个轨迹点 |
| `1` | 清空轨迹，进入急停减速逻辑 |
| `2` | 清空轨迹，进入缓停逻辑 |

位置单位为 m，速度为 m/s，加速度为 m/s²；轨迹中的 `phi`、`steer` 使用 rad，`dot_phi` 使用 rad/s，曲率 `kappa` 使用 1/m。`Position.timestamp` 和 `Location.timestamp` 使用 **μs**，ROS `Header.stamp` 使用标准的秒与纳秒字段。

`ControlInformation.angle` 和 `ICCPStatus.current_angle` 使用度。控制节点在 `timerCallback()` 末尾将最终指令转换为：

```text
delta = control_result.angle × π / 180
Twist.linear.x  = control_result.speed
Twist.angular.z = control_result.speed × tan(delta) / L
```

`L` 是控制配置中的轴距，单位 m；其余 `Twist` 分量保持为 0。修改车辆模型时，应同步核对 SDF 轴距、控制参数 `L` 和规划模型参数。

## 配置说明

| 文件 | 主要内容 |
| --- | --- |
| [plan.yaml](plan/config/plan.yaml) | 普通 YAML，`plan.algorithm` 存放通用及车辆参数，`plan.lattic` 存放 Lattice 参数 |
| [ilqr.yaml](plan/config/ilqr.yaml) | CILQR 时域、权重、约束、求解方式和车辆模型 |
| [control.yaml](control/config/control.yaml) | 控制算法、车辆参数、轨迹匹配、横纵向增益、MPC 权重及停车参数 |
| [compensation.yaml](control/config/compensation.yaml) | 制造精度转角补偿，`manufacturing_accuracy_compensation` 单位为度 |

`plan.yaml` 通过 `plan_config` 指定路径，默认读取已安装功能包的 `share/plan/config/plan.yaml`，不能使用 `--params-file` 加载。文件内容示例：

```yaml
plan:
  algorithm:
    plan_type: 1
    L: 1.5114
    sample_point_number: 150
  lattic:
    TARGET_SPEED: 1.5
```

节点会将这些配置注册为 `algorithm.*`、`lattic.*` ROS 参数，命令行同名参数可覆盖文件值，例如 `-p lattic.TARGET_SPEED:=2.0`。未填写的字段使用代码默认值；文件必须包含 `plan.algorithm`、`plan.lattic` 两个映射。`ilqr.yaml` 继续使用 ROS 参数文件格式；CILQR 的轴距、宽度和长度统一取自 `plan.algorithm` 中的 `L`、`w`、`l`。

主要选择项：

- `algorithm.plan_type`：`1` 为 Lattice，`2` 为 CILQR。
- `algorithm.sample_point_number`：参考线及道路边界的切片点数。
- `lattic.sample_type`：Lattice 的 `0` 为空间采样，`1` 为时间采样。
- `control_alg_type`：`0` 为 LQR，`1` 为 MPC，`2` 为纯跟踪。
- `by_time`：`true` 按轨迹时间匹配，`false` 按距离匹配。
- `torque_rpm_mode`：`0` 为扭矩模式，`1` 为速度模式。
- `Hp`、`Hu`：MPC 预测视界与控制视界；Q/R 数组需符合构造函数中的尺寸检查。

数据池会在启动时逐项打印已读取参数，控制端也会打印完整的 Q/R 数组。参数在构造函数中读取，修改运行参数后需重启相应节点才能更新内部配置。YAML 中存在的字段不一定都被当前 C++ 流程使用，具体以 `declare_parameter` 和后续引用为准；例如规划定时器当前直接使用 `run_dt=0.1`。

## 日志与排查

规划和控制日志分别写入编译时记录的源码目录 `src/plan/logs/`、`src/control/logs/`，与启动终端的当前目录无关。日志每 30 分钟轮换；运行中的文件以 `.active` 结尾，封存文件以 `.log` 结尾。节点启动时清理创建时间超过 73 小时的封存日志；文件系统不支持查询创建时间时保留文件。

常用检查命令：

```bash
ros2 node list
ros2 topic list -t
ros2 topic hz /clock
ros2 topic hz /localization
ros2 topic hz /trajectory_path
ros2 topic echo /control_status --once
ros2 topic echo /sim_cmd_vel --once
ros2 param get /control L
rviz2 -d src/plan/rviz2/plan.rviz
```

上面的 `/control` 是直接运行节点时的名称；控制调试 launch 将其命名为 `/control_node`，查询参数时需相应替换。

| 现象 | 检查方向 |
| --- | --- |
| 节点启动但没有周期输出 | `use_sim_time`、`/clock` 发布情况及 Gazebo 是否暂停 |
| `no location data` 或定位时间差过大 | 定位是否持续发布、μs 时间戳是否正确、是否混用系统时间与仿真时间；规划要求定位更新在 0.2 s 内 |
| `no ref line`、`no left bound`、`no right bound` | 对应 `/road_info/*` 是否有非空路径，仿真脚本是否找到道路模型 |
| 规划有轨迹，仿真车辆不动 | `/sim_cmd_vel` 是否有数据、脚本是否运行、`model_name` 是否与 Gazebo 一致 |
| 编译时找不到 OSQP 或接口不兼容 | OSQP 版本、头文件目录及规划 CMake 中的库路径 |
| Python 无法导入 `gz` 或自定义消息 | Python 环境能否访问 Gazebo Python 绑定，是否重新构建并加载 `install/setup.bash` |

## 当前实现边界

- `plan` 已接收箱体障碍物，Lattice 分支将其用于规划；CILQR 分支当前传入的障碍物预测列表仍为空，道路边界也使用固定值，不能将它视为与 Lattice 等效的避障接入。
- `/local_costmap` 已被数据池接收，但当前主规划流程尚未将其用于栅格碰撞检查；仿真脚本也不生成该地图。
- 参考线回调会读取前两个点来向起点后方补点，外部参考线输入需至少包含两个点。
- 控制端部分轨迹异常检查目前只记录 `path_check` 和日志，仍返回通过；状态告警并不全部代表轨迹已被拒绝。
- `plan_test_node` 是独立测试数据源，原始道路话题使用 `/planning_component/*`，直接配合当前规划节点运行时需重映射到 `/road_info/*`。`control/launch/test_node.launch.xml` 仍引用已删除的 `test_node`，当前不可用。
