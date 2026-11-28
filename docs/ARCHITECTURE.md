# 代码导读

## 四个包的职责

| 包 | 负责什么 | 主要入口 |
|---|---|---|
| `robot_description` | 车身、车轮、传感器、Gazebo 插件、RViz 配置 | `urdf/robot.urdf.xacro` |
| `robot_bringup` | 组合启动节点，提供参数、地图、世界 | `launch/robot_nav2.launch.xml` |
| `path_planning` | 生成有障碍物的蛇形覆盖路径，连接 Nav2 | `src/snake_planner.cpp` |
| `twist_converter` | 在最终速度指令上检查刹车空间，再发给车轮 | `src/main.cpp` |

## 运行时数据流

```mermaid
flowchart LR
    Map[静态地图与雷达] --> Costmap[Nav2 代价地图]
    Costmap --> Planner[蛇形覆盖规划器]
    Planner --> RPP[RPP 路径跟踪]
    RPP --> Guard[方向与速度相关的刹车保护]
    Laser[雷达、里程计、TF] --> Guard
    Guard --> Wheels[差速车轮控制器]
    Costmap --> Bands[红黄两层可视化]
```

行为恢复节点也会发布 `/cmd_vel`，经过同一个最终保护层。两色带显示只读取地图，不改动导航内部的代价。

## 覆盖规划：建议的阅读顺序

1. [coverage_grid.hpp](../src/path_planning/include/path_planning/coverage_grid.hpp)：纯 C++ 网格接口，不依赖 ROS 节点。
2. [coverage_grid.cpp](../src/path_planning/src/coverage_grid.cpp)：障碍物与未知区域的安全扩展、相邻网格检查、直线碰撞检查。
3. [grid_search.cpp](../src/path_planning/src/grid_search.cpp)：A* 搜索、额外余量内的安全退出、剩余路线修补。
4. [coverage_route.cpp](../src/path_planning/src/coverage_route.cpp)：可达区域、蛇形扫描分段、从附近开始、末尾沿边补扫。
5. [snake_planner.cpp](../src/path_planning/src/snake_planner.cpp)：Nav2 插件适配、代价地图快照、任务与执行进度、路径消息输出。
6. [test_coverage_grid.cpp](../src/path_planning/test/test_coverage_grid.cpp)：17 个回归场景。

沿边阶段按每行/列最外侧的可达单元生成路线。局部凸起时向内绕行；较大断点用 A* 连接。它不是任意形状房间和内部障碍物的通用轮廓遍历算法。

## 底盘保护：建议的阅读顺序

1. [braking_guard.hpp](../src/twist_converter/include/twist_converter/braking_guard.hpp)：纯几何和刹车公式，计算直行、倒车、圆弧运动可用空间。
2. [velocity_safety_node.hpp](../src/twist_converter/include/twist_converter/velocity_safety_node.hpp)：ROS 节点接口和状态。
3. [velocity_safety_node.cpp](../src/twist_converter/src/velocity_safety_node.cpp)：接收数据、选择有效雷达帧、补偿运动、检查超时、输出安全速度。
4. [main.cpp](../src/twist_converter/src/main.cpp)：进程入口，只负责创建和运行节点。
5. [test_braking_guard.cpp](../src/twist_converter/test/test_braking_guard.cpp)：8 个几何与刹车测试。

保留 `twist_converter` 包名和 `twist_to_twist_stamped` 可执行文件名，现有启动入口继续使用它们。

## 配置、资源和工具

- [nav2_params.yaml](../src/robot_bringup/config/nav2_params.yaml)：实际导航与保护层参数。
- `config/examples/`：未启用的节点参数与行为树示例，不参与默认启动。
- `worlds/small_room.sdf`、`maps/small_room.*`：配套仿真世界与导航地图。
- [costmap_two_bands.py](../src/robot_bringup/scripts/costmap_two_bands.py)：运行时的两层色带显示节点。
- [tools/](../tools/README.md)：离线生成、验证、开发维护工具，不混入运行时节点。
- [validation/](../validation/README.md)：生成的验证结果，不属于算法源代码。

返回 [项目入口](../README.md)。
