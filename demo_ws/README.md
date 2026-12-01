# ROS2 蛇形覆盖演示项目

这个目录是独立的 ROS 2 工作空间，与分享 PPT 对应。包含最初下载的四个包、机器人模型、场景和地图。外层 `snake_coverage_ws/src` 是另一个工作空间，这里使用本目录的 `src`。

环境：Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic。源码来源和本地适配见 [SOURCE.md](SOURCE.md)，上游说明保存在 [UPSTREAM_README.md](UPSTREAM_README.md)。

## 1. 编译（本机已经编译过，代码改动后再执行）

新开终端执行：

```bash
cd /home/wsb/data/ros2/project/snake_coverage_ws/demo_ws
source env.sh
colcon build --base-paths src --symlink-install
source env.sh
```

`COLCON_IGNORE` 让外层工作空间编译时跳过本目录，因此这里编译必须带 `--base-paths src`。`env.sh` 使用 ROS 域 43，外层项目使用的域 42 与它独立。演示相关终端都要执行 `source env.sh`。

## 2. 直接演示导航与蛇形路径

```bash
cd /home/wsb/data/ros2/project/snake_coverage_ws/demo_ws
source env.sh
ros2 launch robot_bringup robot_nav2.launch.xml
```

这条命令同时启动 Gazebo、机器人控制、Nav2 与 RViz，无需另外启动 `robot_control`。它默认加载包内的 `robot_maps.yaml`。

在 RViz 中：

1. 点击 **2D Pose Estimate**，在地图上为机器人设定初始位姿和朝向。仿真生成位置在世界坐标原点附近，需要结合激光与地图对齐。
2. 点击 **Nav2 Goal**，在地图内点击并拖出方向，触发蛇形覆盖规划。
3. 观察全局路径和机器人运动。代码先接近固定角落，再按扫描行覆盖。

启动后请尽快完成初始位姿设置。若一直未设置，Nav2 可能在等待坐标变换超时后停止激活；此时退出后重新启动，并及时设置初始位姿。

停止时，在启动终端按 `Ctrl+C`，等待 Gazebo 和 ROS 节点退出。

算法按代价地图外框生成扫描线，没有按内部障碍物切分路线；DWB 局部控制也不能保证走完所有覆盖线。这些行为与 PPT 中的讲解一致。

## 3. 可选：自己建图

先退出导航，再在终端 A 中执行：

```bash
cd /home/wsb/data/ros2/project/snake_coverage_ws/demo_ws
source env.sh
ros2 launch robot_bringup robot_slam.launch.xml
```

终端 B 中执行键盘遥控，指令直接发到差速控制器：

```bash
cd /home/wsb/data/ros2/project/snake_coverage_ws/demo_ws
source env.sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_footprint \
  -r cmd_vel:=/diff_drive_controller/cmd_vel
```

终端 C 中保存地图：

```bash
cd /home/wsb/data/ros2/project/snake_coverage_ws/demo_ws
source env.sh
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/demo_map" \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
```

保存后，在终端 A 按 `Ctrl+C` 停止建图。在同一个终端重新执行：

```bash
ros2 launch robot_bringup robot_nav2.launch.xml map_file:="$PWD/maps/demo_map.yaml"
```

地图写入本目录的 `maps`，不会覆盖包内预置地图。`example_worlds.sdf` 是上游附带的另一个场景，仍依赖作者私人资源，当前启动入口使用的是已补齐模型的 `worlds.sdf`。

## 4. 换电脑时安装依赖

```bash
sudo apt update
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions
```

重新执行第 1 节编译。本目录 `build/`、`install/`、`log/` 是本机生成文件，不提交到 GitHub。

## 5. 确认正在使用这个项目

在已执行 `source env.sh` 的终端运行：

```bash
ros2 pkg prefix robot_bringup
ros2 pkg prefix path_planning
```

路径应位于 `demo_ws/install/`。若来自外层 `snake_coverage_ws/install/`，重新进入本目录执行 `source env.sh`。

## 6. 本机验证记录

2026-12-01 已编译通过全部 4 个包，并验证默认场景启动、激光数据、里程计和 Nav2 规划器激活。设置初始位姿后，`ComputePathToPose` 请求成功返回 2556 个路径点，使用 `snake_planner::SnakePlanner`。本次检查验证到路径生成，未执行整场覆盖运动。

2026-12-01 另已实测 SLAM：仿真小车前进约 1.26 米并转向，持续收到地图更新，已知栅格从 3049 增加到 28965。试建结果保存为 `maps/slam_trial.yaml` 和 `maps/slam_trial.pgm`，分辨率 0.05 米、尺寸 275 × 338 栅格。这是短距离试建地图，尚未遍历整个场景。保存命令使用 10 秒等待时间，减少等待地图消息时偶发超时的情况。
