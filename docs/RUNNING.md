# 运行与编译

以下命令均从 `snake_coverage_ws` 工作空间根目录执行。

## 环境

本机已配置 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic 8.15.0。控制依赖包括 `controller_manager` 和 `gz_ros2_control`；启动脚本会检查这两项。默认小房间场景不需要下载外部模型。

## 编译

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

修改 C++ 后需重新编译对应包。不要直接编辑 `build/`、`install/`，它们是生成目录。

## 日常导航

```bash
bash run_navigation.sh
```

脚本自动加载 ROS 和本工作空间环境，打开 Gazebo 与 RViz。默认地图与场景分别为：

- `src/robot_bringup/maps/small_room.yaml`
- `src/robot_bringup/worlds/small_room.sdf`

小车默认从原点出生，AMCL 按原点初始化。若更改出生点，需要同步设置初始定位。

在 RViz 点击 **Nav2 Goal** 触发蛇形覆盖；末尾追加可达区域的沿边补扫。目标点用于区分任务，改变目标会重新开始覆盖，不会只导航到那个点。

## 停止和关闭

先在 RViz 取消导航，再在启动终端按 **Ctrl+C**，关闭导航、Gazebo 和 RViz。不要在仍在执行任务时单独重载规划器。

## 修改场景

修改 `tools/maps/generate_small_room.py` 中的几何定义后执行：

```bash
python3 tools/maps/generate_small_room.py
colcon build --packages-select robot_bringup
```

生成器同步输出 SDF 世界、PGM 地图、地图 YAML 和几何 JSON，避免仿真障碍物与地图不一致。随后重新启动仿真。

## 切换旧大场景

世界与地图必须配套切换：

```bash
bash run_navigation.sh \
  world_file:="$PWD/src/robot_bringup/worlds/worlds.sdf" \
  map_file:="$PWD/src/robot_bringup/maps/robot_maps.yaml"
```

旧大场景模型仍保存在 `worlds/models/`，其中部分 URI 依赖本机绝对路径；迁移工作空间时需要检查。

## SLAM 建图入口

在未运行导航仿真的情况下：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch robot_bringup robot_slam.launch.xml
```

这是独立的 SLAM 启动入口，不能与导航入口同时启动同一套底盘仿真。

## 常见问题

- 地图看不到：RViz 的 Fixed Frame 应为 `map`，地图订阅的 Durability 为 `Transient Local`。
- 调参后没有变化：确认改的是 `src/` 中实际加载的配置，C++ 改动已重新编译，并重启相关节点。
- 位姿偏移：先修正定位再导航。AMCL 配置了原点初始位姿，生命周期重新激活可能重新应用初始值。
- 里程计：实际话题是 `/diff_drive_controller/odom`，不是 `/odom`。

返回 [项目入口](../README.md)。
