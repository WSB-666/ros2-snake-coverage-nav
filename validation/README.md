# 验证结果索引

结果按用途保存，代码在 `src/` 和 `tools/`，不要从结果文件中修改算法。

| 目录 | 内容 |
|---|---|
| `build/` | 编译、单元测试、启动参数检查日志 |
| `planning/` | 当前规划器接口检查与生成路径 |
| `safety/` | 当前刹车保护节点检查 |
| `simulation/` | 整理后运行的真实 Gazebo 行驶记录 |
| `maintenance/` | 开发维护工具日志 |
| `archive/2026-11-27/` | 整理前的全部试验文件，保留原始文件名和内容 |

本次整理后的检查：

- [整理验证汇总](build/reorganization_summary.json)
- [编译日志](build/reorganization_build.log)
- [C++ 测试日志](build/reorganization_tests.log)
- [Nav2 规划结果](planning/current_check.json)
- [刹车节点结果](safety/braking_guard_ros.json)

历史中与当前功能最相关的证据：

- [墙边路线规划检查](archive/2026-11-27/wall_edge_check.json)
- [静态地图靠墙距离对比](archive/2026-11-27/wall_edge_plan_comparison.json)
- [收紧余量后的 180 秒行驶汇总](archive/2026-11-27/wall_edge_summary.json)
- [最终版本开始运行的短片段](archive/2026-11-27/wall_edge_active_observation.json)

`*_before_*`、`*_localization_reset*` 是修复前或定位异常的记录；`*_stationary_*` 是静止观察；部分 `tracking` 记录是按时取消或被新目标替换。它们用于追溯问题，不代表整图覆盖成功。新沿边补扫尚无完整一轮验证结论。

返回 [验证方法](../docs/TESTING.md) 或 [项目入口](../README.md)。
