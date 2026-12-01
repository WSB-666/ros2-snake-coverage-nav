# 实车建图显示工具

给已有 ROS 2 Jazzy 实车建图栈增加小车位置、朝向、轨迹、比例尺和地图范围统计。此目录只负责显示与观测，不启动底盘、Agent、定位融合或 SLAM，也不发布速度/云台指令，不自动运行导航。

## 启动

先启动实际使用的 Agent、机器人 TF、里程计融合与 SLAM。环境需要 `rclpy`、`tf2_ros`、`nav_msgs`、`sensor_msgs`、`visualization_msgs` 和 RViz。使用与小车相同的 ROS 域，例如实测域 49：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=49
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 launch /绝对路径/snake_coverage_ws/tools/real_robot/display.launch.py
```

如果已有显示辅助节点在运行，先关闭旧实例。`mapping_visuals.py` 使用同域进程锁防止重复启动。本机实车运行副本位于 `/home/wsb/data/ros2/MicroROS_V2/real_robot/`；已有 `start-mapping.sh` 会一起启动辅助节点，无需再运行上述显示启动文件。

## 接口与显示

订阅 `/map`、`/odom`、`/imu`、`/scan`，并查询 `map → base_footprint`。地图与静态显示消息使用 Transient Local，传感器订阅使用 Best Effort。

- 橙色箭头：小车朝向；蓝色车身框：放大的位置示意，不是实际碰撞边界或安全距离。
- 青色线：本次启动后的里程计轨迹。轨迹记录在里程计坐标系，由当前地图变换整体显示，并非经过 SLAM 图优化的历史轨迹。
- 黑色栅格：地图判断为占用；白色：已观测空闲；灰绿色：未知。散点和重影仍可能来自噪声、动态障碍或定位偏差。
- 红色点：实时雷达观测，可在 Displays 中单独关闭。
- 蓝色标尺：真实地图尺度中的 1 m，仅为显示参考。

Views 面板保存三种视图：`1 - Follow robot` 跟随小车位置并保持地图方向；`2 - Map overview` 以当前地图中心显示全图；`3 - Robot close-up` 查看近景。双击对应视图切换；全图继续扩展时可用滚轮缩放。网格默认关闭，启用后每格 1 m。

发布 `/real_robot/display_markers` 和 `/real_robot/mapping_status`。状态包含地图边界、已观测面积、从辅助节点启动起的面积变化、里程计轨迹路程及传感器新鲜度。面积会受 SLAM 修正影响，不保证单调增长；路程是里程计估计值。

为 RViz 增加 `map → rviz_follow` 和 `map → rviz_map_center` 两个仅供显示的 TF，旋转保持单位姿态；不修改 `map → odom → base_footprint` 定位链。里程计或 TF 过期时不更新跟随帧，机器人标记会超时消失。IMU 最近 10 秒朝向变化只作为观测数值，车辆转向时不能把它解释成漂移。

## 验证与限制

2026-12-01 在实车域 49 验证：坐标链可查询，RViz Global Status 为 OK，位置标记、跟随视图和人工遥控轨迹可见；辅助节点不发布 `/cmd_vel`。停车观测 15 秒，原始里程计位置范围为 0，IMU 朝向变化范围约 0.10°，雷达首尾对应点距离差中位数约 7 mm。另一段过滤里程计停车观测 12 秒位置范围约 0.18 mm。

这些结果只说明观测期间静止稳定，不能据此认定行驶定位准确。人工遥控转弯采样仍观察到 SLAM 校正跳变；雷达 `scan_time`、`time_increment` 当前为 0，缺少逐束时间信息。此改动未校准实车轮速/航向，也未通过调整占用栅格隐藏地图噪声。

## 近处障碍物的实时显示

`live_obstacle_visuals.py` 将 `/scan` 中 2.5 m 内的有效回波绘制为橙红色点与短线，发布 `/real_robot/live_obstacle_returns`，在主 RViz 的 `Nearby live obstacles - orange` 中显示。只连接相邻、间距不超过 0.10 m 的有效激光点；遇到无效、超范围或明显跳变的数据就断开连线。保留原始测量坐标系和时间戳；不生成填充障碍区域，不改变 `/map`，不向导航提供避障指令。新帧持续覆盖旧帧，停止接收后 0.4 s 标记过期。

黑色栅格是 SLAM 的累计地图，橙红色是附近的实时测量。新增物体可能先出现实时回波，地图仍为空白；SLAM 的扫描接纳受运动门槛和累计观测影响，这两种显示不保证同步。不能把“地图为白色”直接解释为“当前没有障碍”。

如需只检查原始雷达而排除 SLAM 和地图显示影响，运行：

```bash
ros2 run rviz2 rviz2 -d /绝对路径/snake_coverage_ws/tools/real_robot/laser_check.rviz
```

使用前先加载相同 ROS 环境和域。该视图固定在 `base_footprint`，每格 0.5 m，红色 X 短轴指向车头。只依赖雷达和机器人静态 TF，不依赖地图定位。它仅供观测，不控制运动。

实车检查曾在车后测到 37 个距离 0.623～0.668 m 的连续回波，其测量位置周围约 0.10 m 的地图邻域没有占用栅格，与用户所述“后方约半米有包装块但地图不显示”相符。此项只验证该方向有回波，不能从二维雷达确定物体材质或身份。

后续接触障碍物后的停车采样显示：后方 111 束测量均低于消息声明的 0.12 m 最小有效测距；另一帧其中 100 束为正数但低于下限、11 束为 0，最大也只有 0.10 m。这些无效值不会作为可靠障碍点绘制。没有有效回波不能视为可通行，显示高亮不等于避障保护。已关闭人工遥控并发送零速度，实车反馈速度为零。接近障碍过程中未形成可靠地图的原因仍需静态距离测试，不能仅凭接触后的盲区数据下结论。
