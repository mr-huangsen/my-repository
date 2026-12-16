# IGV 规划与控制

基于 ROS 2 的车辆局部轨迹规划与跟踪控制工程，包含自定义消息、Lattice/CILQR/EM 规划、LQR/MPC/纯跟踪控制，以及 Gazebo 仿真示例。

本文中的命令均在**工作区根目录**执行，即包含 `src/` 和 `sim_examples/` 的目录。新开终端时，需要重新加载 ROS 和工作区环境。

## 目录结构

```text
工作区/
├── src/
│   ├── igv_msgs/                 # 定位、轨迹、控制和障碍物消息
│   ├── plan/
│   │   ├── src/                  # 数据接收、规划流程及节点入口
│   │   ├── plan_type_src/        # Lattice、CILQR、EM 算法源码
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

障碍物消息只包含 box 碰撞体，默认包括路缘等实体箱体。非 box 几何不会出现在该快照中。

`plan` 数据池将 `/vehicle/acceleration` 的 `accel.linear` 三轴分量写入 `currect_position.ax`、`ay`、`az`，单位为 m/s²。加速度或定位航向更新时，按 `a = ax * cos(yaw) + ay * sin(yaw)` 计算沿车头方向的有符号纵向加速度。坐标系不是 `map` 或分量含 NaN、Inf 的消息会被忽略。

## ROS 话题接口

### 输入

| 话题 | 类型 | 接收方 | 用途 |
| --- | --- | --- | --- |
| `/localization` | `igv_msgs/msg/Location` | plan、control | 位置、姿态及定位状态 |
| `/odom` | `nav_msgs/msg/Odometry` | plan、control | 纵向速度与横摆角速度 |
| `/vehicle/acceleration` | `geometry_msgs/msg/AccelStamped` | plan | `map` 系下重力补偿后的线加速度 |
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

`ObstacleBox` 的 `velocity`、`acceleration` 为 `geometry_msgs/Vector3`，分别表示包围盒中心的线速度（m/s）和线加速度（m/s²），与数组头部的坐标系一致，当前接收端要求为 `map`。数据池保留 ID、观测时间和两个运动向量，按三维合速度 `hypot(vx, vy, vz)` 分类：大于 `algorithm.obstacle_static_speed_threshold` 时为 `dynamic_obs`，否则为 `static_obs`；默认阈值为 0.1 m/s。含 NaN/Inf 运动数据的障碍物会被跳过。

发布端需填充新增字段；现有 `publish_road.py` 尚未估计障碍物运动，未填写时速度、加速度默认为零，归为静态。修改消息后需重新构建 `igv_msgs` 及其使用方，并重启相关进程。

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
| [plan.yaml](plan/config/plan.yaml) | 普通 YAML，`plan.algorithm` 存放通用及车辆参数，`plan.lattic` 存放 Lattice 参数，`plan.emplan` 存放 EM 横向与纵向规划参数 |
| [ilqr.yaml](plan/config/ilqr.yaml) | CILQR 时域、权重、约束、求解方式和车辆模型 |
| [control.yaml](control/config/control.yaml) | 控制算法、车辆参数、轨迹匹配、横纵向增益、MPC 权重及停车参数 |
| [compensation.yaml](control/config/compensation.yaml) | 制造精度转角补偿，`manufacturing_accuracy_compensation` 单位为度 |

`plan.yaml` 通过 `plan_config` 指定路径，默认读取已安装功能包的 `share/plan/config/plan.yaml`，不能使用 `--params-file` 加载。文件内容示例：

```yaml
plan:
  algorithm:
    plan_type: 1
    wheelbase: 1.5114
    length: 2.111
    width: 1.400
    height: 0.784
    lf: 0.5543
    lr: 0.9571
    sample_point_number: 250
  lattic:
    TARGET_SPEED: 1.5
```

节点会将这些配置注册为 `algorithm.*`、`lattic.*`、`emplan.lat.dp.*`、`emplan.lat.qp.*` 和 `emplan.lon.*` ROS 参数。命令行同名参数可覆盖文件值，例如 `-p lattic.TARGET_SPEED:=2.0`。文件必须包含 `plan.algorithm`、`plan.lattic` 两个映射，未填写的字段使用代码默认值。`ilqr.yaml` 继续使用 ROS 参数文件格式。CILQR 的轴距、宽度和长度取自 `plan.algorithm` 中的 `wheelbase`、`width`、`length`。

车辆几何参数单位为 m，`lf`、`lr` 分别表示定位参考点到前轴、后轴的距离，两者之和应等于 `wheelbase`。EM 和 Lattice 按前后悬等长计算车身包络。当前参考点到车头为 0.8541 m，到车尾为 1.2569 m。二维碰撞检测使用地面轮廓，`height` 保存为车辆高度。控制端轴距仍使用 `control.yaml` 中的 `L`。

主要选择项：

- `algorithm.plan_type` 可选 `1`（默认 Lattice）、`2`（CILQR）或 `3`（EM 横向 SL 和纵向 ST 规划）。
- `algorithm.sample_point_number`：参考线及道路边界的切片点数。
- `lattic.sample_type`：`0` 为横纵向终点对齐的空间采样，`1` 为独立空间采样后组合，`2` 为时间域采样。
- `control_alg_type`：`0` 为 LQR，`1` 为 MPC，`2` 为纯跟踪。
- `by_time`：`true` 按轨迹时间匹配，`false` 按距离匹配。
- `torque_rpm_mode`：`0` 为扭矩模式，`1` 为速度模式。
- `Hp`、`Hu`：MPC 预测视界与控制视界；Q/R 数组需符合构造函数中的尺寸检查。

数据池会在启动时逐项打印已读取参数，控制端也会打印完整的 Q/R 数组。参数在构造函数中读取，修改运行参数后需重启相应节点才能更新内部配置。YAML 中存在的字段不一定都被当前 C++ 流程使用，具体以 `declare_parameter` 和后续引用为准；例如规划定时器当前直接使用 `run_dt=0.1`。

### EM 横纵向规划

可将 `plan.yaml` 中的 `plan.algorithm.plan_type` 设为 `3`，也可以在工作区根目录临时启动 EM 分支。

```bash
ros2 run plan plan_node --ros-args \
  -p plan_config:=src/plan/config/plan.yaml \
  -p algorithm.plan_type:=3 -p use_sim_time:=true
```

1. [EmPlanner::run](plan/plan_type_src/emplan/emplan.cpp) 向横纵向规划传入同一帧障碍物。数据池从 `/obstacles/boxes` 的位姿与尺寸生成包围盒，按速度阈值分类。无效尺寸在接收时过滤。
2. [LatPlan::Run](plan/plan_type_src/emplan/latplan.cpp) 将道路边界和静态障碍物投影到参考线，在 SL 空间通过 DP 选择绕行方向，再用 QP 优化横向路径。参数分别位于 `plan.emplan.lat.dp` 和 `plan.emplan.lat.qp`。
3. [LonPlan::Run](plan/plan_type_src/emplan/lonplan.cpp) 用 `Spline2D` 平滑横向路径，按匀速模型预测动态障碍物，将横向有交互的时间片写入 ST 图。DP 搜索可行速度曲线，QP 优化距离、速度和加速度。参数位于 `plan.emplan.lon`，默认每列 0.5 s，共 12 个区间，时域为 6 s。
4. 轨迹按 `algorithm.control_cycle` 插值，经公共拼接流程发布到 `/trajectory_path`。任一阶段无可行解时，沿用规划失败停车流程。

#### 待验证方案：ST 规划失败时沿用上一帧轨迹

当前规划失败时，[plan.cpp](plan/src/plan.cpp) 会清空上一帧轨迹并发送 `flag_stop = 2`。即使下一帧恢复正常，控制端也可能因短暂失去跟踪目标而减速。

建议在 EM 迭代模式下保留上一帧成功规划的轨迹。若本帧已检查上一帧剩余轨迹，**未生成虚拟障碍物，且横向规划成功、纵向 ST 规划失败**，可考虑将上一帧尚未执行的轨迹段通过 `/trajectory_path` 发给控制端继续跟踪。下一帧仍正常规划，成功后切换到新轨迹。

未生成虚拟障碍物只作为复用的初筛条件。复用前应按当前时间剔除已执行的点，确认剩余轨迹可衔接当前车况，并用最新障碍物预测和道路边界重新检查。若已生成虚拟障碍物、没有有效剩余轨迹或复查未通过，则沿用现有失败停车流程。

#### 规划日志排查

在同一次运行的日志中搜索 `plan_failed`，再按 `frame` 找到对应的 `plan_timing`。输入缺失或定位超时会在进入算法前返回，耗时直接记录在 `plan_failed`。到达终点记为 `status=arrived`。

| 字段 | 含义 |
|---|---|
| `cycle_ms` | 从回调开始到发布结束，包括输入准备、算法和拼接、轨迹日志及发布 |
| `prepare_ms`、`plan_ms`、`post_ms` | 上述三段的耗时。以下 EM 子阶段均包含在 `plan_ms` 内 |
| `classify_ms`、`lat_project_filter_ms`、`lon_st_graph_ms` | 动静分类、边界与静态障碍物并行投影和筛选、动态障碍物预测到 ST 建图 |
| `lat_ms`、`lon_ms` | 横向和纵向总耗时。各自的 `*_dp_ms`、`*_qp_ms` 已包含在内 |
| `static_kept`、`st_blocks` | 进入横向规划的静态障碍物数、合并后的 ST 占用块数 |

耗时用单调时钟测量，单位为毫秒，`-1` 表示该阶段未执行。若 `reason=lon.dp`，查看无解列 `col` 和该列三类候选淘汰数。若 `reason=lat.qp` 或 `lon.qp`，先看求解器状态、迭代次数及原始和对偶残差。出现 `start_conflict` 时，固定起点的对应部位已超出横向走廊。

### 空间采样并行化

`path_sample` 的三种采样方式都用起点的 Frenet 纵向加速度 `s_dd` 作为纵向多项式的初始加速度。以车辆状态起步时，`s_dd` 由实测的 `ax/ay` 转换得到。拼接上一帧轨迹时，使用拼接点的切向加速度 `a` 和法向加速度 `v²·cur` 还原 `ax/ay`，再投影到本帧参考线。纵向终点加速度仍为零。

`SpatialDomainSamplingPaths` 使用 TBB 线程池，按“横向偏移 × 目标速度”分组并行生成候选轨迹；每组独占输出容器，完成后按原始采样顺序汇入优先队列。线程数量由 TBB 根据可用 CPU 和调度限制管理，采样范围、代价公式及同代价候选的出队顺序保持不变。

串行参考版本的回归测试覆盖轨迹数据、多项式系数、代价、出队顺序以及空候选和非整步长采样。构建并运行：

```bash
colcon build --packages-select plan --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/plan -R spatial_sampling_equivalence --output-on-failure
build/plan/spatial_sampling_test --benchmark
```

基准输出是该采样函数的耗时，不包含全局坐标转换、碰撞检查等后续规划步骤；实际加速比随采样规模、构建优化选项和可用 CPU 变化。

`SpatialDomainSamplingPaths(s0, c_speed, c_accel, c_d, c_d_d, c_d_dd, stop_s_end, true)` 可生成停车候选。`stop_s_end` 是参考线上的绝对 Frenet s，`c_accel` 是初始 `s_dd`。停车模式只返回 `TrajectoryType::Stop`，沿用横向偏移和时长采样，纵向使用五次多项式约束终点位置、零速度和零加速度。插值会保留准确的零速终点和末段时间间隔，后续仍由路径检查筛选速度、加速度、曲率及碰撞约束。

目标在车后、已到目标但仍在运动，或所采样时长会导致轨迹倒退时，不生成相应停车候选；已在目标处停稳时生成保持轨迹。默认 `is_stop=false`，当前上层 `path_sample` 仍按默认巡航调用，停车条件和停车点需由调用方传入。

### 静态与动态障碍物碰撞检测

`lattic_plan.cpp` 的 `check_collision` 对静态障碍物保留“寻找轨迹上距离障碍物中心最近的点，再进行 OBB 相交检测”的流程。未知类型也使用这一流程。

动态障碍物采用离散 SLT（s-l-t）检测：在每个轨迹采样时刻，使用 `p(t)=p_observed+v*(t_trajectory_start-t_observed+t_relative)` 预测其 XY 位置，保持朝向和尺寸不变，不使用加速度。自车及预测障碍物的矩形轮廓投影到同一条本轮参考线，s、l 两个区间都重叠时判为碰撞。参考线和矩形边缘均以 0.2 m 间距采样，端部沿切线外推；外接圆分离时直接排除，减少投影开销。静态和动态检测共用 `plan.algorithm` 中的车身尺寸。

普通与停车轨迹的插值均保留实际相对时间。`generate_target_course` 在原有采样中填充 `smooth_path` 的 x/y/s，参考线随后以常量引用经 `run → frenet_optimal_planning → get_optimal_path → check_collision` 传递，碰撞检查不再重新生成参考线；主规划流程同时传入规划起点的时间。直接调用 `check_collision` 检查动态障碍物时，也需传入含 x/y/s 的参考线。可选的轨迹起始时间及障碍物观测时间单位均为微秒；缺少时间基准时，障碍物位置按轨迹起始时刻解释。

当前检测针对采样时刻的 SL 包络，尚未实现采样间隔内的连续扫掠碰撞检查。回归测试覆盖静态 OBB、同位置不同时刻经过、横穿、观测延迟、旋转轮廓、弯曲参考线和选路调用链：

```bash
ctest --test-dir build/plan -R collision_check_slt --output-on-failure
```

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

- `plan` 已接收箱体障碍物，Lattice 和 EM 分支均将其用于规划。CILQR 分支当前传入的障碍物预测列表仍为空，道路边界也使用固定值。
- `/local_costmap` 已被数据池接收，但当前主规划流程尚未将其用于栅格碰撞检查；仿真脚本也不生成该地图。
- 参考线回调会读取前两个点来向起点后方补点，外部参考线输入需至少包含两个点。
- 控制端部分轨迹异常检查目前只记录 `path_check` 和日志，仍返回通过；状态告警并不全部代表轨迹已被拒绝。

