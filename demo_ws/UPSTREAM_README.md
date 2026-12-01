# Mobile Robot — ROS 2 自主导航与全覆盖路径规划

基于 ROS 2 Jazzy + Gazebo 的差速移动机器人仿真项目，集成了 **SLAM 建图**、**Nav2 自主导航** 与 **自定义蛇形全覆盖路径规划器**，可在封闭房间内自动生成覆盖式清扫/巡检路径。

---

## 效果展示

<table>
  <tr>
    <td align="center">
      <img src="docs/images/slam_mapping.png" width="480"/><br/>
      <b>SLAM 建图</b>
    </td>
    <td align="center">
      <img src="docs/images/coverage_nav.png" width="480"/><br/>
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
- ✅ **Nav2 自主导航**：AMCL 定位 + DWB 局部控制器 + NavFn 全局规划器
- ✅ **自定义蛇形规划器**：继承 `nav2_core::GlobalPlanner`，自动生成覆盖整张地图的蛇形路径
- ✅ **圆弧过渡**：蛇形路径在转弯处使用半圆弧连接，机器人平滑转向
- ✅ **避障与安全距离**：路径与墙壁保持可配置的安全距离
- ✅ **增量覆盖模式**：机器人接近起点后自动切换覆盖模式，避免摇摆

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
    │snake_planner│ │  DWB     │   │  行为树     │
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
│   └── twist_converter/                  # Twist → TwistStamped 转换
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
git clone https://github.com/your-username/mobile_robot_ws.git .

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

`planner_server` 已配置使用自定义蛇形规划器 `snake_planner::SnakePlanner`，**发送任意导航目标**后，机器人会自动生成覆盖整张地图的蛇形路径：

1. **APPROACHING 阶段**：机器人从当前位置走向蛇形路径起点
2. **COVERING 阶段**：机器人沿蛇形路径逐行覆盖整个房间
3. 覆盖完成后自动重置状态

---

## 自定义蛇形规划器

### 核心特性

| 特性 | 说明 |
|------|------|
| **自适应覆盖区域** | 从代价地图自动获取边界，无需手动指定 |
| **安全距离** | 路径与墙壁保持 `safety_margin` 米距离 |
| **圆弧过渡** | 转弯处使用半圆弧平滑连接，避免直角转弯 |
| **增量覆盖** | 从机器人当前位置最近点开始覆盖，避免回到起点 |
| **索引约束** | 每次重规划最多前进 `max_index_advance` 个点，防止跳段 |
| **近点跳过** | 输出路径时跳过距机器人 < `skip_radius` 的点，避免 DWB 卡住 |

### 关键参数

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "snake_planner::SnakePlanner"
      line_spacing: 0.5              # 蛇形线间距（米）
      interpolation_resolution: 0.2  # 相邻航点间距（米）
      safety_margin: 0.6             # 与墙壁的安全距离（米）
      horizontal_snake: true         # true: 水平扫描; false: 垂直扫描
      start_tolerance: 1.0           # 进入覆盖模式的容错半径（米）
      max_index_advance: 30          # 每次重规划最多前进的点数
      skip_radius: 0.25              # 跳过距离机器人过近的路径点
```

### 状态机

```
┌───────────────────────────────────────────┐
│ APPROACHING                                │
│   机器人 → 过渡路径 → 蛇形起点              │
│   距离 < start_tolerance 时切换             │
└───────────────┬───────────────────────────┘
                ▼
┌───────────────────────────────────────────┐
│ COVERING                                   │
│   从最近蛇形点开始输出，跳过 < skip_radius  │
│   随机器人前进，索引递增                    │
│   到达路径末尾时重置                        │
└───────────────────────────────────────────┘
```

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
    FollowPath:
      plugin: "dwb_core::DWBLocalPlanner"
      max_vel_x: 0.25               # 最大线速度（m/s）
      max_vel_theta: 1.0            # 最大角速度（rad/s）
      acc_lim_x: 0.4                # 线加速度（m/s²）
      acc_lim_theta: 1.5            # 角加速度（rad/s²）
      PathAlign.scale: 32.0         # 贴路径权重
      PathAlign.forward_point_distance: 0.08  # 前视距离
      RotateToGoal.scale: 0.5       # 原地转向权重
```

#### 代价地图

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      inflation_layer:
        inflation_radius: 0.35      # 膨胀半径（米）
        cost_scaling_factor: 5.0    # 代价衰减速度
```

### 调参建议

| 现象 | 调整方法 |
|------|----------|
| 转弯半径太大 | 增大 `max_vel_theta` 或降低 `max_vel_x` |
| 提前转弯，覆盖率低 | 降低 `PathAlign.forward_point_distance` |
| 机器人摇摆 | 增大 `PathAlign.scale`，降低 `RotateToGoal.scale` |
| 代价地图太厚 | 降低 `inflation_radius`，增大 `cost_scaling_factor` |
| 覆盖路径太密 | 增大 `line_spacing` |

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

### Q4：机器人一到转弯处就卡住/摇摆？

1. 降低 `PathAlign.forward_point_distance` 到 `0.08`
2. 增大 `PathAlign.scale` 到 `32.0`
3. 确保 `skip_radius` 参数生效（规划器会跳过近点）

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

本项目采用 [Apache-2.0](LICENSE) 许可证。

---

## 致谢

- Nav2 团队提供的导航框架
- SLAM Toolbox 作者 Steve Macenski
- ROS 2 社区
