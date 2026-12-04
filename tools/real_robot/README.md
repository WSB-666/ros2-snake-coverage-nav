# 实车建图显示工具

初次了解实体小车，先读 [第一课：硬件与数据流](ROBOT_BASICS.md)，再读 [建图与相机代码讲解](CODE_WALKTHROUGH.md)。

厂家视觉项目的启动与操作见 [颜色检测示例](VISION_DEMOS.md)。

给已有 ROS 2 Jazzy 实车建图栈增加小车位置、朝向、轨迹、比例尺和地图范围统计，并提供独立的 WiFi Agent 入口与只读传感器检查。显示启动文件不启动 Agent、定位融合或 SLAM；此目录不发布速度/云台指令，不自动运行导航。

## 默认视图：连续边界线

`map_outline_visuals.py` 从累计 `/map` 中提取占用栅格的真实格边，发布 `/real_robot/map_outlines`，以浅色实线显示。默认关闭原始地图、原始激光点、实时短线，保留轮廓、小车、轨迹和比例尺。需要对照时可启用 `Raw map (optional)` 或 `Raw laser points (optional)`；`Filled outline map (optional)` 显示占用阈值 65 的填充图。

依赖 `python3-numpy` 和 `python3-opencv`。默认提取占用格（≥65）与已知空闲格（0～24）的交界，只显示围挡朝向已观测空闲区的一侧，减少朝向未知区的重复外框。沿相邻格边追踪连续线后，以 0.8 格容差简化台阶（5 cm 地图约 4 cm）。不连接缺失回波之间的断口、不填充开口、不删除小连通块；小闭环简化后不足三点时保留原边界。

未知区域一侧的边缘默认不画，因此线条不是全部障碍物边界，更不能据此判断未知区可通行。需要原始全部格边时，用 `--ros-args -p exact_cell_edges:=true` 启动轮廓节点；原始 `/map` 与显示填充图始终保留原占用格。简化只改善显示，不能修复定位重影。

前一版 3×3 闭运算和 10 cm 轮廓简化可能合并桌腿、椅架等相邻回波，已移除。`/real_robot/outline_map` 与线框仅供显示，不改变 SLAM 的 `/map`、原始测量或导航数据。轮廓更新跟随累计地图，不能及时表达所有动态障碍。

二维雷达测的是安装高度处的截面，桌子常表现为桌腿或横杆，不能据此重建完整桌面。玻璃门可能透射或产生不稳定回波，仅见门框不能判定门已打开，也不能把无回波区域认定为可通行。

## 连接与检测

按“通信 → 数据检查 → 建图显示”的顺序启动。小车与电脑需在可互通的局域网，小车保存的 Agent IP 应与电脑当前 IP 一致。电脑 IP 改变时，脚本不会自动改写车端设置。

```bash
# 在仓库根目录，终端 1：启动 WiFi 接收端
bash tools/real_robot/run-agent-wifi.sh
# 终端 2：只读检查三种传感器
bash tools/real_robot/check-sensors.sh
```

Agent 工作空间默认 `$HOME/data/ros2/micro_ros_agent_ws`，其他位置通过 `ROBOT_AGENT_WS` 指定。默认域 49、UDP 8090，分别可用 `ROBOT_DOMAIN_ID`、`ROBOT_AGENT_PORT` 设置。默认日志级别 2，排障时可用 `ROBOT_AGENT_VERBOSITY=6` 临时开启详细日志。脚本用进程锁与端口检查防止重复启动。

`sensor_check.py` 订阅 `/scan`、`/imu`、`/odom_raw`，默认采样 8 秒。连续收到至少两条且最后一条在 1 秒内，才标为“持续更新”。退出码 0 表示三者均在线，2 表示至少一个缺失或中断。它列出 `/cmd_vel` 发布节点，不发布指令。保存报告可运行：

```bash
bash tools/real_robot/check-sensors.sh --seconds 10 --output /tmp/robot-sensors.json
```

报告包含接收频率、时间戳延迟、雷达有效点数与消息声明的测距范围。接收频率不能当成雷达转速，数据在线不能证明定位准确。运动测试使用实体遥控器。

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

- 小橙色箭头：小车朝向；车身使用已有厂家 URDF，以原始米制比例显示，已移除放大的蓝色框和色块。实际尺寸仍以实物测量为准，模型不代表额外安全距离。
- 浅青灰细线：本次启动后的里程计轨迹，宽 8 mm、透明度 25%，高度低于障碍边界。轨迹记录在里程计坐标系，由当前地图变换整体显示，并非经过 SLAM 图优化的历史轨迹。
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

`live_obstacle_visuals.py` 将 `/scan` 中 8 m 内、且不超过消息有效上限的回波绘制为橙红色轮廓短线与孤立点，发布 `/real_robot/live_obstacle_returns`，在主 RViz 的 `Live obstacle contours - orange` 中显示。只连接相邻、间距不超过 0.10 m 的有效激光点；遇到无效、超范围或明显跳变的数据就断开连线。保留原始测量坐标系和时间戳；不生成填充障碍区域，不改变 `/map`，不向导航提供避障指令。新帧持续覆盖旧帧，停止接收后 0.4 s 标记过期。

黑色栅格是 SLAM 的累计地图，橙红色是附近的实时测量。新增物体可能先出现实时回波，地图仍为空白；SLAM 的扫描接纳受运动门槛和累计观测影响，这两种显示不保证同步。不能把“地图为白色”直接解释为“当前没有障碍”。

如需只检查原始雷达而排除 SLAM 和地图显示影响，运行：

```bash
ros2 run rviz2 rviz2 -d /绝对路径/snake_coverage_ws/tools/real_robot/laser_check.rviz
```

使用前先加载相同 ROS 环境和域。该视图固定在 `base_footprint`，每格 0.5 m，红色 X 短轴指向车头。只依赖雷达和机器人静态 TF，不依赖地图定位。它仅供观测，不控制运动。

实车检查曾在车后测到 37 个距离 0.623～0.668 m 的连续回波，其测量位置周围约 0.10 m 的地图邻域没有占用栅格，与用户所述“后方约半米有包装块但地图不显示”相符。此项只验证该方向有回波，不能从二维雷达确定物体材质或身份。

后续接触障碍物后的停车采样显示：后方 111 束测量均低于消息声明的 0.12 m 最小有效测距；另一帧其中 100 束为正数但低于下限、11 束为 0，最大也只有 0.10 m。这些无效值不会作为可靠障碍点绘制。没有有效回波不能视为可通行，显示高亮不等于避障保护。已关闭人工遥控并发送零速度，实车反馈速度为零。接近障碍过程中未形成可靠地图的原因仍需静态距离测试，不能仅凭接触后的超出软件有效范围的数据下结论。12 cm 是当前消息声明的下限，尚未确认是硬件盲区。

## 代码讲解

实车建图与相机的整体流程、核心片段和建议讲解顺序见 [代码流程与核心代码讲解](CODE_WALKTHROUGH.md)。


2026-12-02 显示调整：连续有效回波主要显示为 2.5 cm 宽的短线，不再在每个连线点叠加圆球；孤立有效回波仍显示小点，避免漏看细小障碍。原始 LaserScan 点默认关闭，可勾选 `Raw laser points (optional)` 查看。轮廓上限改为 8 m，并仍受消息有效范围限制。显示调整没有滤除地图中的占用栅格，黑色散点与重影仍需通过测距和定位检查确认原因。


## 相机预览与卡顿排查

`camera_preview.py` 接收 HTTP MJPEG 视频。使用 `read1()` 尽快处理已到达的数据，每批只解码最新完整 JPEG，界面约每 33 ms 检查新帧；实际画面更新仍受相机帧率和网络限制。窗口放大采用较轻量的双线性缩放。该程序不发布 ROS 图像，也不发送底盘或相机设置指令。

本机用 `/home/wsb/data/ros2/MicroROS_V2/start-camera-preview.sh` 启动。仓库副本可通过 `python3 tools/real_robot/camera_preview.py --state /路径/camera_setup_status.json` 使用（依赖 Pillow、Tkinter）。状态文件需提供 `camera_ip`，不要加入 WiFi 密码。

2026-12-04 短时诊断：相机 5 次 ICMP 探测只有 2 次回复，回复约 127～209 ms，单路 HTTP 视频读取也出现超时。这说明当时连接不稳定，不能从这组短测推断固定丢包率或画面的端到端延迟。优先检查小车供电、相机天线和路由器距离；避免多个预览客户端同时拉流。读取优化只能减少电脑端等待，无法修复无线链路或提高相机真实采集帧率。
