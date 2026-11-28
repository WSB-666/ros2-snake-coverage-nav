# 验证与结果

从工作空间根目录运行，先加载环境：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## C++ 回归测试

```bash
colcon test --packages-select path_planning twist_converter
colcon test-result --test-result-base build/path_planning/test_results --verbose
colcon test-result --test-result-base build/twist_converter/test_results --verbose
```

当前为 17 项覆盖规划测试、8 项刹车几何测试。包括障碍物、未知区、窄通道、转角、进度修补、沿边补扫、墙面凸起，以及前后方向、转弯扫掠和刹车距离。

## 真实 ROS 节点验证

```bash
python3 tools/validation/verify_obstacle_planner.py \
  --actual-map --map-file src/robot_bringup/maps/small_room.yaml --label current
python3 tools/validation/verify_braking_guard.py
```

规划检查在 ROS 域 74 启动独立 Nav2 规划服务，验证连续路径、圆形净空、新障碍重规划、静止稳定性和进度保留。保护层检查在域 75 启动真实输出节点，输入合成雷达、里程计、TF 和指令。两者都不驱动桌面仿真。

结果位置：

- `validation/planning/current_check.json`：规划检查结论。
- `validation/planning/current_paths.json`：检查使用的路径和地图。
- `validation/safety/braking_guard_ros.json`：保护节点逐项输出。
- `validation/build/`：本次编译和 C++ 测试日志。

## 观察现有路线

需要已经启动 Gazebo 和导航：

```bash
python3 tools/validation/check_simulation_tracking.py --observe-only --duration 60
```

只记录当前运动，不发送或取消目标。真实移动距离来自 Gazebo 车身位姿，不能用轮式里程计累计量替代。

## 主动限时试跑

以下命令会发起覆盖任务，结束后取消该任务并停车：

```bash
python3 tools/validation/check_simulation_tracking.py --duration 120 --output trial.json
```

结果写入 `validation/simulation/trial.json`。不要与手动新目标混用，否则测试目标可能被替换；此时记录不能当成完整运行。

## 验证边界

限时片段不代表完整地图覆盖。历史试跑、取消、定位重置、静止观察等记录已经归档，不能把它们混合统计成完整成功运行。尚未验证完整新一轮覆盖、所有动态障碍或真实机器人。

历史数据的有效性说明见 [结果索引](../validation/README.md)。返回 [项目入口](../README.md)。
