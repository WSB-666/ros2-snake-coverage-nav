> 历史归档：记录整理前的说明和调试过程。当前配置及运行命令以项目根目录 README.md 和 docs/ 下的使用文档为准。旧 validation/ 文件已迁至 validation/archive/2026-11-27/。

# Mobile Robot — ROS 2 自主导航与全覆盖路径规划

基于 ROS 2 Jazzy + Gazebo 的差速移动机器人仿真项目，集成了 **SLAM 建图**、**Nav2 自主导航** 与 **自定义蛇形全覆盖路径规划器**，可在已知地图的可达区域生成覆盖式清扫/巡检路径。

> 本机改进版：扫描线按障碍物截断，使用 A* 连接；未知区域不可通行，并按机器人外接圆半径加安全余量避障。已验证路径计算和限时仿真行驶，尚未验证完整地图覆盖。见 [本机运行记录](development-history.md)。


## 默认小场景

默认启动 8m × 6m 的封闭房间，小车出生在中央，包含橙色方箱、青色圆柱、长条障碍和紫色 L 形隔挡。
默认直线期望速度为 0.30m/s，近障和转弯会自动降速。

`tools/generate_small_room.py` 从同一份几何定义生成以下文件，确保地图和仿真一致：

- `src/robot_bringup/worlds/small_room.sdf`
- `src/robot_bringup/maps/small_room.yaml` 和 `small_room.pgm`
- `src/robot_bringup/worlds/small_room_geometry.json`

运行 `bash run_navigation.sh` 即可打开；Gazebo 和 RViz 中的地图均默认使用该场景。
修改障碍物布局后，重新运行生成脚本，再构建 `robot_bringup` 并重启仿真。

旧大场景保留，需要同时切换世界与地图：

```bash
bash run_navigation.sh \
  world_file:=/home/wsb/data/ros2/project/snake_coverage_ws/src/robot_bringup/worlds/worlds.sdf \
  map_file:=/home/wsb/data/ros2/project/snake_coverage_ws/src/robot_bringup/maps/robot_maps.yaml
```


---

## 效果展示

<table>
  <tr>
    <td align="center">
      <img src="../images/slam_mapping.png" width="480"/><br/>
      <b>SLAM 建图</b>
    </td>
    <td align="center">
      <img src="../images/coverage_nav.png" width="480"/><br/>
      <b>全覆盖路径规划</b>
    </td>
  </tr>
</table>

---

## 目录

- [功能特性](#功能特性)
- [系统架构](#系统架构)
- [目录结构](#目录结构)
- [环境要求](#环境要求)
- [安装与编译](#安装与编译)
- [使用说明](#使用说明)
  - [1. SLAM 建图](#1-slam-建图)
  - [2. 保存地图](#2-保存地图)
  - [3. 自主导航 + 全覆盖](#3-自主导航--全覆盖)
- [自定义蛇形规划器](#自定义蛇形规划器)
- [参数配置](#参数配置)
- [常见问题](#常见问题)
- [参考资源](#参考资源)

---

## 功能特性

- ✅ **Gazebo 仿真**：完整的机器人模型、传感器（360° 激光雷达、IMU）与物理引擎仿真
- ✅ **ros2_control 控制**：差速驱动控制器（`diff_drive_controller`），支持速度指令与里程计发布
- ✅ **SLAM Toolbox 建图**：在线异步建图，生成 2D 占据栅格地图
- ✅ **Nav2 自主导航**：AMCL 定位 + RPP 路径跟踪控制器 + NavFn 全局规划器
- ✅ **自定义蛇形规划器**：继承 `nav2_core::GlobalPlanner`，生成当前可达区域的往复扫描路径
- ✅ **障碍物处理**：扫描线遇障碍分段，A* 连接段禁止穿墙与对角切角
- ✅ **安全距离**：机器人外接圆半径 + 可配置余量，额外考虑栅格离散误差
- ✅ **进度保留**：从附近扫描线开始，缓存路线；障碍挡路时重规划并保留已观测运动的覆盖记录

---

## 系统架构

```
┌─────────────────────────────────────────────────────────┐
│                      Gazebo Sim                          │
│  ┌─────────────┐   ┌─────────────┐   ┌─────────────┐   │
│  │  机器人模型  │   │  激光雷达    │   │    IMU      │   │
│  └──────┬──────┘   └──────┬──────┘   └──────┬──────┘   │
└─────────┼─────────────────┼─────────────────┼──────────┘
          │                 │                 │
   ┌──────▼──────┐   ┌──────▼──────┐   ┌─────▼──────┐
   │ ros2_control │   │ /scan 话题  │   │ /imu 话题   │
   │ diff_drive   │   │             │   │            │
   └──────┬──────┘   └──────┬──────┘   └────────────┘
          │                 │
   ┌──────▼──────┐   ┌──────▼──────────────────────┐
   │   /odom     │   │     SLAM Toolbox            │
   │  + TF 树    │◄──│     (建图) / AMCL (定位)     │
   └──────┬──────┘   └──────┬──────────────────────┘
          │                 │
   ┌──────▼─────────────────▼──────────────────────┐
   │              Nav2 Navigation Stack             │
   │  ┌──────────┐  ┌──────────┐  ┌─────────────┐  │
   │  │ planner  │  │controller│  │ bt_navigator │  │
   │  │ server   │  │  server  │  │              │  │
   │  └────┬─────┘  └────┬─────┘  └──────┬───────┘  │
   └───────┼─────────────┼────────────────┼─────────┘
           │             │                │
    ┌──────▼──────┐ ┌────▼─────┐   ┌──────▼──────┐
    │snake_planner│ │  RPP     │   │  行为树     │
    │ (自定义插件) │ │ 控制器   │   │             │
    └─────────────┘ └────┬─────┘   └─────────────┘
                         │
                  ┌──────▼──────┐
                  │ /cmd_vel    │
                  │ (TwistStamped)│
                  └─────────────┘
```

---

## 目录结构

```
mobile_robot_ws/
├── src/
│   ├── robot_description/                # 机器人模型
│   │   ├── urdf/
│   │   │   ├── macro.xacro               # 通用宏定义
│   │   │   ├── materials.xacro           # 颜色/材质定义
│   │   │   ├── robot.urdf.xacro          # 主 URDF（组装所有组件）
│   │   │   ├── robot.ros2_control.xacro  # ros2_control 硬件接口定义
│   │   │   ├── robot_gazebo.xacro        # Gazebo 本体定义
│   │   │   ├── sensor.xacro              # 传感器 URDF 定义
│   │   │   └── sensor_gazebo.xacro       # Gazebo 传感器插件
│   │   └── rviz/                         # RViz 配置
│   │
│   ├── robot_bringup/                    # 启动与配置
│   │   ├── launch/
│   │   │   ├── robot_control.launch.xml  # 底层控制（被下面两个 include）
│   │   │   ├── robot_slam.launch.xml     # SLAM 建图
│   │   │   └── robot_nav2.launch.xml     # 导航 + 全覆盖
│   │   ├── config/
│   │   │   ├── robot_controllers.yaml    # ros2_control 参数
│   │   │   ├── nav2_params.yaml          # Nav2 参数
│   │   │   ├── mapper_params_online_async.yaml  # SLAM 参数
│   │   │   └── gazebo_bridge.yaml        # ros_gz_bridge 桥接配置
│   │   ├── behavior_trees/               # 自定义行为树 XML
│   │   │   └── my_navigate.xml
│   │   ├── maps/                         # 保存的地图
│   │   │   ├── robot_maps.pgm
│   │   │   └── robot_maps.yaml
│   │   └── worlds/                       # Gazebo 世界文件
│   │
│   ├── path_planning/                    # 自定义蛇形规划器
│   │   ├── include/path_planning/
│   │   │   └── snake_planner.hpp
│   │   ├── src/
│   │   │   └── snake_planner.cpp
│   │   ├── snake_planner.xml             # 插件描述文件
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   └── twist_converter/                  # 随速度变化的雷达刹车检查 + TwistStamped 转换
│       ├── src/
│       │   └── twist_to_twist_stamped.cpp
│       ├── CMakeLists.txt
│       └── package.xml
│
└── README.md
```

---

## 环境要求

| 软件 | 版本 |
|------|------|
| Ubuntu | 24.04 |
| ROS 2 | Jazzy |
| Gazebo | Harmonic（gz sim 8） |
| Nav2 | Jazzy 分支 |
| SLAM Toolbox | Jazzy 分支 |

**依赖安装**：

```bash
sudo apt install -y \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-ros-gz \
    ros-jazzy-ros2-control \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-diff-drive-controller \
    ros-jazzy-joint-state-broadcaster \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher
```

---

## 安装与编译

```bash
# 1. 创建工作空间
mkdir -p ~/mobile_robot_ws/src
cd ~/mobile_robot_ws/src

# 2. 克隆本项目（替换为你的仓库地址）
git clone https://github.com/zyf54/ros2-mobile-robot-navigation.git .

# 3. 安装依赖
cd ~/mobile_robot_ws
rosdep install --from-paths src --ignore-src -r -y

# 4. 编译
colcon build --symlink-install

# 5. source 环境
source install/setup.bash
```

---

## 使用说明

> **提示**：`robot_control.launch.xml`（包含 Gazebo、机器人模型、`ros2_control` 控制器、传感器桥接）已经被 SLAM 和 Nav2 的启动文件通过 `<include>` 自动加载，**无需单独启动**。

### 1. SLAM 建图

一条命令即可完成：启动 Gazebo 仿真 + 机器人控制 + SLAM Toolbox 建图。

```bash
ros2 launch robot_bringup robot_slam.launch.xml
```

该命令启动：
- Gazebo 仿真环境
- 机器人模型加载
- `robot_state_publisher`
- `ros2_control` 控制器（`diff_drive_controller`、`joint_state_broadcaster`）
- 传感器桥接（`/scan`、`/imu`、`/clock`）
- SLAM Toolbox 在线异步建图（发布 `/map` 和 `map -> odom` TF）

**操作**：
1. 打开 RViz（建议使用官方 Nav2 配置）：
   ```bash
   ros2 run rviz2 rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz --ros-args -p use_sim_time:=true
   ```
2. 用遥控节点（如 `teleop_twist_keyboard`）驱动机器人探索环境
3. 观察 RViz 中地图逐渐生成

### 2. 保存地图

```bash
ros2 run nav2_map_server map_saver_cli -f ~/mobile_robot_ws/src/robot_bringup/maps/robot_maps
```

生成两个文件：
- `robot_maps.pgm`：占据栅格图像
- `robot_maps.yaml`：地图元数据

### 3. 自主导航 + 全覆盖

一条命令即可完成：启动 Gazebo 仿真 + 机器人控制 + Nav2 导航栈 + 全覆盖规划器 + RViz。

```bash
ros2 launch robot_bringup robot_nav2.launch.xml
```

该命令启动：
- Gazebo 仿真环境、机器人模型、`ros2_control` 控制器、传感器桥接（通过 include `robot_control.launch.xml`）
- 地图服务器（加载保存的地图）
- AMCL 定位
- Nav2 规划器、控制器、行为服务器、行为树导航器
- 生命周期管理器（自动激活所有节点）
- Twist 转换节点（`Twist` → `TwistStamped`，适配 `diff_drive_controller`）
- RViz2（自动加载官方配置）

**操作**：
1. 在 RViz 中点击 **"2D Pose Estimate"** 设置机器人初始位姿
2. 点击 **"Nav2 Goal"** 发送导航目标
3. 机器人自动规划路径并移动

**全覆盖路径规划**：

点击 Nav2 Goal 仍然是触发一次覆盖任务，目标点并非要求最终停靠的位置。
新任务从机器人附近的扫描线开始，两个方向的待扫描部分都会保留，避免固定从远角落出发。
同一目标的周期重规划保留进度；目标点改变超过 0.1m 或地图几何变化时重新开始任务。

---

## 自定义蛇形规划器（本机改进版）

1. 读取代价地图快照，把障碍、未知区域及不足安全距离的区域排除。
2. 以机器人外接圆半径 + `safety_margin` 检查通行空间，额外保留栅格离散余量。
3. 仅在与当前机器人连通的区域生成水平或垂直扫描线；遇到障碍就拆成独立扫描段。
4. 从附近扫描线开始，按端点距离选择下一段，用八邻域 A* 连接；禁止对角切角。
5. 每次重规划检查剩余路线，出现新障碍时优先用 A* 修补剩余路线，保留扫描顺序；连接断开时才重建可达任务；依据实际报告的机器人运动记录已覆盖区域。
6. 普通往复扫描后，追加沿每行/列可达区域最外侧的连续沿边路线。局部墙面凸起会使路线局部内移；阻挡或已覆盖部分分段，连接段仍经过 A* 避碰。该补扫针对当前房间外边界，不是任意形状房间和内部障碍的完整轮廓跟踪。
7. 不可达区域不强行穿越；进入额外安全余量时，可在车身碰撞检查通过的前提下连接到 1m 内的宽敞区域；若车身范围内不安全或无退出路径，则返回规划失败。

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "snake_planner::SnakePlanner"
      line_spacing: 0.5       # 扫描线间距；不得大于 coverage_width
      coverage_width: 0.5     # 名义作业宽度，用于运动覆盖记录
      safety_margin: 0.08    # 车身外接圆之外的额外安全距离
      horizontal_snake: true
      boundary_pass: true    # 普通扫描后补走四侧可达边界
      max_index_advance: 30  # 重规划时进度搜索窗口（栅格路径点数）
```

旧版的 `start_tolerance`、`skip_radius`、`interpolation_resolution` 已移除。
路线以代价地图栅格分辨率采样，保留碰撞检查过的转折点，不再插入未经检查的半圆弧。
全局代价地图也已接入 `/scan` 障碍层；局部 RPP 负责碰撞预测、转向和近障降速。
进度跟踪允许跨过短连接段的小折返；只在直线碰撞检查通过、且距离小于半个作业宽度时跳过近点。

### 边界与限制

- 这是已知地图上的覆盖路线实现，不提供数学意义的无漏扫保证，也不是最短覆盖路径算法。
- 障碍边缘、小凹槽或不足车宽的区域可能无法扫到；不连通区域不包含在本次任务中。
- 新障碍仅在地图或雷达检测更新后生效；突然出现的障碍首先由局部控制器处理。
- 作业宽度应按真实设备设置。被暂时隔断的区域不会在当前缓存路线中自动补回，可在障碍清除后发起新任务。
- 转弯是栅格折线，已进行有时间限制的 Gazebo 实际行驶验证；尚未验证完整地图覆盖、所有障碍布局或真实机器人。

### 验证

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon test --packages-select path_planning
colcon test-result --verbose
python3 tools/verify_obstacle_planner.py
python3 tools/verify_obstacle_planner.py --actual-map --map-file src/robot_bringup/maps/small_room.yaml
```

后两个脚本在独立 ROS 域中仅启动规划服务，不启动 Gazebo、不发布速度指令，退出时清理节点。
它们检查连续路径的车身安全距离、障碍更新后重规划和进度保留；结果保存到 `validation/`。

---

## 参数配置

### 关键参数速查

#### 机器人控制 (`config/robot_controllers.yaml`)

```yaml
diff_drive_controller:
  ros__parameters:
    wheel_separation: 0.34          # 轮距（米）
    wheel_radius: 0.08              # 轮半径（米）
    odom_frame_id: "odom"
    base_frame_id: "base_footprint"
    enable_odom_tf: true
```

#### Nav2 控制器 (`config/nav2_params.yaml`)

```yaml
controller_server:
  ros__parameters:
    odom_topic: /diff_drive_controller/odom
    goal_checker:
      xy_goal_tolerance: 0.10
      yaw_goal_tolerance: 0.15
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.30
      lookahead_dist: 0.35
      use_rotate_to_heading: true
      rotate_to_heading_min_angle: 0.5
      rotate_to_heading_angular_vel: 0.6
      use_collision_detection: true
      use_cost_regulated_linear_velocity_scaling: false
```

里程计实际发布在 `/diff_drive_controller/odom`，不能让控制器监听无发布者的 `/odom`。
RPP 前视距离必须大于终点位置容差，否则可能在普通路段误触发终点转向。
进度检查器使用 PoseProgressChecker，把正常原地转向也视为进展。

全局和局部膨胀半径均为 0.55m，局部窗口为 4m × 4m；规划器额外安全余量为 0.08m。
直线期望速度为 0.30m/s，弯道由 RPP 降速，近障由最终雷达刹车层按运动方向判断。
关闭 RPP 基于车身所在位置代价的重复减速，避免侧面或身后的障碍物拖慢直行；
RPP 自身的路径碰撞检查、转弯减速和终点减速继续启用。

在最终发给底盘的指令上，`twist_converter` 还根据雷达检查当前指令的直线/圆弧扫掠区域，
并用实际里程计速度检查尚未消除的惯性运动。前方所需车身间距为
`0.08 + |v| × 0.30 + v² / (2 × 0.40)` 米：0.10m/s 时约 12cm，0.30m/s 时约 28cm。
圆形车身半径 0.27m 另计；侧向保留 0.08m 基础余量，不套用整个前方刹车距离。
空间不足时反算速度上限，同时缩放线速度和角速度以保留转弯半径；倒车检查身后。
车身基础余量内发现障碍物时停车。该检查是附加限速，不会提高 RPP 原本的速度。

参数在 `nav2_params.yaml` 的 `twist_converter` 段，修改后重启节点。
雷达、里程计或坐标变换不可用/超过 0.20s，以及速度指令超过 0.20s 时，输出零速度。
保留最近 3 帧扫描，选择其中仍在 0.20s 有效期内且坐标已齐全的最新一帧，并补偿车身运动，
避免 TF 偶尔晚到几毫秒导致交替发出停车指令；无有效帧时仍停车。
需要完整环视雷达；无效测距按不可确认通行处理。反应时间必须至少为数据超时加 0.05s。
减速度 0.40m/s² 是当前仿真的保守设置，迁移到实体车前需实测制动能力、延迟及传感器盲区。

RViz 的彩色膨胀区仍是固定的路径规划代价，不是上述随速度变化的刹车范围。
默认关闭全局/局部代价地图的重复彩色叠加，改由 `/costmap_two_bands` 显示红、黄两个色带：
红色为车身碰撞内圈（OccupancyGrid 代价 99），黄色为可通行的外圈（代价 1–98）。
真实障碍物仍由底图显示；这个显示节点不更改导航内部的原始连续代价。
全局规划的车身外 0.08m 余量也仍然有效，低速不会让车穿过规划器判定为不可通行的窄缝。

独立验证（使用 ROS 域 75，不会控制当前仿真）：

```bash
colcon test --packages-select twist_converter
python3 tools/verify_braking_guard.py
```

### 实际行驶验证

在已运行的仿真中执行下列命令，会发送覆盖任务、记录 Gazebo 真实位姿，并在限定时间后取消导航：

```bash
python3 tools/check_simulation_tracking.py --duration 120
```

只观察已在运行的路线、保留现有目标：

```bash
python3 tools/check_simulation_tracking.py --observe-only --duration 60
```

结果保存在 `validation/tracking_trial.json`，包含真实移动距离、转角、雷达近障距离与控制指令。
该脚本会让仿真小车实际移动；它与前面的纯规划验证不同。

---

## 常见问题

### Q1：机器人不动，`/cmd_vel` 没有订阅者？

检查 `diff_drive_controller` 订阅的话题名：
```bash
ros2 topic info /diff_drive_controller/cmd_vel -v
```
如果消息类型是 `TwistStamped` 而 Nav2 发布 `Twist`，需启动 `twist_converter` 节点（`robot_nav2.launch.xml` 已自动包含）。

### Q2：RViz 中看不到地图？

将 **Fixed Frame** 设为 `map`，并确保 Map 显示项的 **Durability Policy** 为 `Transient Local`。

### Q3：地图飘忽不定，路径来回跳？

降低 AMCL 的运动模型噪声参数：
```yaml
amcl:
  ros__parameters:
    alpha1: 0.02
    alpha2: 0.02
    alpha3: 0.02
    alpha4: 0.02
    alpha5: 0.02
```

### Q4：机器人到转弯处卡住或反复原地转向？

1. 确认控制器 `odom_topic` 有实际里程计发布者。
2. 确认 RPP 的 `lookahead_dist` 大于终点 `xy_goal_tolerance`。
3. 检查剩余路径是否存在身后的短折返；不要靠缩短恢复等待时间掩盖路径或控制配置问题。
4. 观察雷达、局部代价地图与 Gazebo 真实位姿，区分碰撞、车轮空转和正常转向。

### Q5：`planner_server` 报 `GridBased is not a valid planner`？

行为树请求的 `planner_id` 是 `GridBased`，所以 `planner_plugins` 列表中的 ID 必须是 `GridBased`，只是 `plugin` 字段替换为你的类：
```yaml
planner_plugins: ["GridBased"]
GridBased:
  plugin: "snake_planner::SnakePlanner"
```

### Q6：`bt_navigator` 启动失败，报 `ID [XXX] already registered`？

Jazzy 版的 `bt_navigator` 内置了 BT 节点列表，**不要**在 `nav2_params.yaml` 中手动写 `plugin_lib_names`。

---

## 参考资源

- [Nav2 官方文档](https://navigation.ros.org/)
- [SLAM Toolbox GitHub](https://github.com/SteveMacenski/slam_toolbox)
- [Nav2 编写自定义规划器插件教程](https://navigation.ros.org/plugin_tutorials/docs/writing_new_nav2planner_plugin.html)
- [ros2_control 文档](https://control.ros.org/)
- [Gazebo Sim 文档](https://gazebosim.org/docs)

---

## License

本项目采用 [Apache-2.0](../../LICENSE) 许可证。

---

## 致谢

- Nav2 团队提供的导航框架
- SLAM Toolbox 作者 Steve Macenski
- ROS 2 社区
