# 辅助工具

从工作空间根目录执行以下命令；需要 ROS 的工具先加载环境：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

| 目录 | 文件 | 用途 | 是否控制当前仿真 |
|---|---|---|---|
| `maps/` | `generate_small_room.py` | 同步生成小房间世界和地图 | 否，会更新场景资源文件 |
| `validation/` | `verify_obstacle_planner.py` | 独立 ROS 域 74 验证规划器 | 否 |
| `validation/` | `verify_braking_guard.py` | 独立 ROS 域 75 验证速度保护节点 | 否 |
| `validation/` | `check_simulation_tracking.py` | 记录 Gazebo 实际运动，默认发起限时任务 | **是**；`--observe-only` 时只观察 |
| `dev/` | `reload_planner.py` | 已停车、无任务时替换规划器并恢复保存的定位 | **是**，会暂停和恢复 Nav2 |

常用示例：

```bash
python3 tools/maps/generate_small_room.py
python3 tools/validation/verify_obstacle_planner.py --actual-map --map-file src/robot_bringup/maps/small_room.yaml
python3 tools/validation/verify_braking_guard.py
python3 tools/validation/check_simulation_tracking.py --observe-only --duration 60
```

验证结果分别写入 `validation/planning/`、`validation/safety/`、`validation/simulation/`；维护日志写入 `validation/maintenance/`。

重载工具仅用于开发，不能在小车行驶中执行。它恢复的是保存的地图估计位姿，不保证消除定位本身已经存在的误差；通常直接关闭并重新启动仿真更容易理解。

返回 [项目入口](../README.md)。
