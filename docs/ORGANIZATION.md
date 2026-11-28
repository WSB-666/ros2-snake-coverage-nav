# 文件整理对照

整理日期：2026-11-27。ROS 包名、节点输入输出话题、可执行文件名和 `run_navigation.sh` 启动入口保留。

## 源代码

| 整理前 | 整理后 |
|---|---|
| 一个 `coverage_grid.cpp` 同时处理网格、A* 和扫描 | `coverage_grid.cpp`、`grid_search.cpp`、`coverage_route.cpp` 各负责一部分 |
| `twist_to_twist_stamped.cpp` 同时定义节点和 main | `velocity_safety_node.hpp/.cpp` 定义节点，`main.cpp` 负责进程入口 |
| 规划与保护的纯计算逻辑 | 保留原公开网格接口及 `braking_guard.hpp`，继续独立测试 |
| 未启动节点参数混在默认参数中 | 移到 `robot_bringup/config/examples/optional_nav2_nodes.yaml` |
| 未启用行为树位于单独的 `behavior_trees/` | 移到 `robot_bringup/config/examples/`，与示例配置放在一起 |

## 工具

| 旧路径 | 新路径 |
|---|---|
| `tools/generate_small_room.py` | `tools/maps/generate_small_room.py` |
| `tools/verify_obstacle_planner.py` | `tools/validation/verify_obstacle_planner.py` |
| `tools/verify_braking_guard.py` | `tools/validation/verify_braking_guard.py` |
| `tools/check_simulation_tracking.py` | `tools/validation/check_simulation_tracking.py` |
| `tools/reload_planner.py` | `tools/dev/reload_planner.py` |

移动后已更新工作空间路径解析和输出目录。常用示例见 [工具说明](../tools/README.md)。

## 文档与数据

- 原长篇 README 保存为 `docs/archive/previous-project-guide.md`。
- 原 `LOCAL_SETUP.md` 保存为 `docs/archive/development-history.md`。
- 新 README 是当前项目入口；运行、结构、参数、验证分别在独立文档中。
- 整理前全部验证文件移入 `validation/archive/2026-11-27/`，未删除历史记录。
- `.upstream_backup/` 原样保留。
- `build/`、`install/`、`log/` 继续使用 colcon 标准目录，避免破坏现有工作空间。

历史文档中的旧命令仅用于追溯，运行时请查阅新文档。返回 [项目入口](../README.md)。

## 整理后的检查

4 个 ROS 包编译通过；17 项规划测试和 8 项刹车测试通过；独立 Nav2 规划接口和真实速度
保护节点验证通过。当前规划路径及地图输出与整理前逐项一致，保护节点速度输出在
1e-6 容差内一致；移动后的地图生成器生成的资源逐字节一致。启动文件参数解析通过。
验证过程没有重新打开 Gazebo 或 RViz，导航和仿真保持关闭。

结果见 [验证汇总](../validation/build/reorganization_summary.json)。
