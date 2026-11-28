# 参数说明

默认导航加载 `src/robot_bringup/config/nav2_params.yaml`。修改后重启相关节点；修改 C++ 后还需重新编译。

## 常用参数位置

| 想调整什么 | 节点与参数 | 当前值 |
|---|---|---:|
| 直线速度 | `controller_server.FollowPath.desired_linear_vel` | 0.30 m/s |
| 转向速度 | `controller_server.FollowPath.rotate_to_heading_angular_vel` | 0.60 rad/s |
| 前视距离 | `controller_server.FollowPath.lookahead_dist` | 0.35 m |
| 终点容差 | `controller_server.goal_checker.xy_goal_tolerance` | 0.10 m |
| 蛇形线间距 | `planner_server.GridBased.line_spacing` | 0.50 m |
| 规划额外间距 | `planner_server.GridBased.safety_margin` | 0.08 m |
| 末尾沿边补扫 | `planner_server.GridBased.boundary_pass` | true |
| 膨胀范围 | 全局、局部代价地图的 `inflation_layer.inflation_radius` | 0.55 m |
| 保护层基础余量 | `twist_converter.safety_margin` | 0.08 m |
| 保护层反应时间 | `twist_converter.reaction_time` | 0.30 s |
| 刹车减速度假设 | `twist_converter.braking_deceleration` | 0.40 m/s² |
| 数据、指令超时 | `twist_converter.data_timeout` | 0.20 s |

`lookahead_dist` 必须大于终点位置容差，否则 RPP 可能过早进入终点转向。`coverage_width` 是已观测覆盖的名义宽度，不是无漏扫保证，且不得小于 `line_spacing`。

## 三种距离分别是什么

**规划间距**：以车身外接圆为基础，再加规划余量和保守的栅格离散余量。它决定路径能排到哪里。当前小地图的静态规划中心距墙约 0.425–0.475m，实际会受定位和实时障碍标记影响。

**膨胀范围**：地图中的连续通行代价，靠近障碍物代价较高。0.55m 是从障碍物向外的影响范围，不是车身外还必须空出 0.55m，也不是整个区域都禁止通行。

**刹车间距**：最终保护层根据运动方向和速度检查，前方车身所需间距为：

```text
0.08 + |v| × 0.30 + v² / (2 × 0.40)  米
```

0.10m/s 时约 12cm，0.30m/s 时约 28cm；按车中心计算时还要加上 0.27m 车身半径。侧面只保留基础余量，转弯和倒车按实际扫掠方向检查。

RPP 基于当前位置代价的重复降速已关闭，避免仅因侧面或身后有障碍物而减速；弯道减速、终点减速、碰撞检查继续开启。

## 保护层的数据约束

- 雷达、里程计、TF 和速度指令过期时输出零速度。
- 保留最近 3 帧雷达，选择有效期内且 TF 齐全的最新一帧，补偿到当前车身位置。
- 最新扫描无效时不会使用旧帧掩盖无效测距。
- 反应时间至少为数据超时加 0.05s。减速度在实体车使用前需要实测。

## 可视化和其他配置

RViz 的红色内圈来自代价 99，黄色外圈合并代价 1–98。原始地图中的实际障碍物保持显示；颜色不直接表示动态刹车范围。

底盘尺寸与轮径在 `robot_description/urdf/` 和 `robot_bringup/config/robot_controllers.yaml`；修改车身后应同步核对全局/局部代价地图及保护层的 `robot_radius`。

`config/examples/optional_nav2_nodes.yaml` 中的 waypoint follower 和 velocity smoother **默认未启动**，修改它们不会影响默认导航。

返回 [项目入口](../README.md)。
