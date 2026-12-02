# 实车建图与相机：代码流程与核心代码讲解

这份笔记对应 2026-12-01 的本机实车代码，适合按 5～8 分钟讲解。主线是：**接收小车数据 → 估计位置 → 建立二维地图 → 显示结果；相机另外接收视频。**

完整运行目录为 `/home/wsb/data/ros2/MicroROS_V2/`。GitHub 项目的 `tools/real_robot/` 当前收录显示、排障工具与本笔记，尚未收录完整的本机实车运行环境。

## 1. 先讲清楚整体流程

```mermaid
flowchart TD
    Robot[小车传感器与 micro-ROS 固件] -->|WiFi UDP| Agent[电脑端 micro-ROS Agent]
    Agent -->|/odom_raw 与 /imu| EKF[robot_localization：里程计融合]
    EKF -->|/odom 与 odom 到车体的 TF| SLAM[SLAM Toolbox：雷达建图]
    Agent -->|/scan| SLAM
    Model[机器人模型与关节状态] -->|车体到雷达等 TF| SLAM
    SLAM -->|/map 与 map 到 odom 的 TF| RViz[RViz 地图显示]
    EKF --> Visuals[位置、朝向、轨迹与统计]
    SLAM --> Visuals
    Visuals --> RViz
    Agent -->|/scan| Returns[附近实时回波高亮]
    Returns --> RViz
    Camera[ESP32 网络相机] -->|HTTP MJPEG| Preview[camera_preview.py 视频预览]
```

开场可以这样说：

> 我做的是一个实体移动机器人的数据接入与可视化系统。小车通过 WiFi 把雷达、里程计和 IMU 数据传给电脑，电脑完成位置估计和二维建图，再用 RViz 展示地图与运动轨迹。相机通过另一条视频链路提供现场画面。

目前相机没有参与 SLAM，实时回波显示也不负责自动避障。运动控制后续优先使用实体遥控器，其与数据采集同时工作的情况还需单独验证。

## 2. 文件分别负责什么

以 `/home/wsb/data/ros2/MicroROS_V2/` 为起点：

| 文件 | 负责的事情 | 建议讲解重点 |
| --- | --- | --- |
| `start-mapping.sh` | 加载 ROS 环境、选择实车域、防止重复启动，再调用 launch | 程序入口 |
| `real_robot/mapping.launch.py` | 一次启动模型、关节状态、EKF、SLAM 和显示节点 | 系统如何组合 |
| `mircoros_v2/src/microros_v2_bringup/config/ekf.yaml` | 厂家提供的定位融合配置 | 使用了哪些测量 |
| `real_robot/slam.yaml` | 雷达话题、坐标系、地图分辨率等建图参数 | 地图如何生成 |
| `real_robot/mapping_visuals.py` | 小车标记、轨迹、面积统计、跟随视图坐标系 | 自定义显示的核心 |
| `real_robot/map_outline_visuals.py` | 累计地图转为连续轮廓，仅供显示 | 占用格边提取、共线合并 |
| `real_robot/live_obstacle_visuals.py` | 把附近有效激光点加粗显示 | 实时回波如何处理 |
| `real_robot/mapping.rviz` | 地图、点云、标记和视角的显示设置 | RViz 是显示端 |
| `real_robot/ptz_joint_states.py` | 将云台角度转换为模型关节状态 | 模型姿态适配 |
| `real_robot/camera_preview.py` | 视频读取、JPEG 解码、窗口刷新与重连 | 相机预览核心 |
| `start-camera-preview.sh` | 单独打开相机窗口 | 相机入口 |
| `save-map.sh` | 调用地图保存工具 | 保存成果 |

另外，通信入口是独立工作空间中的 `/home/wsb/data/ros2/micro_ros_agent_ws/run-agent-wifi.sh`。

优先阅读顺序：`mapping.launch.py → ekf.yaml → slam.yaml → mapping_visuals.py → live_obstacle_visuals.py → camera_preview.py`。

## 3. 启动与定位：小车的位置从哪里来

### 3.1 Agent 把小车接入电脑 ROS 系统

Agent 启动脚本最终执行：

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8090 -v 2
```

小车连接 Agent 后，电脑才能接收 `/scan`、`/odom_raw`、`/imu` 等话题。当前实车域为 49，Agent UDP 端口为 8090。域 ID 用于 ROS 节点的发现分组；UDP 端口用于网络通信，两者用途不同。

Agent 负责通信桥接，既不生成地图，也不计算定位。后续日常采集无需用 USB 线把小车一直拴在电脑上，但车载供电与 WiFi 连接必须正常。

### 3.2 launch 负责启动与连接组件

`mapping.launch.py` 第 28 行附近：

```python
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[str(VENDOR / 'config/ekf.yaml'), {'use_sim_time': False}],
             remappings=[('/odometry/filtered', '/odom')], output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory('slam_toolbox')) / 'launch/online_async_launch.py')),
            launch_arguments={'use_sim_time': 'false', 'autostart': 'true',
                              'slam_params_file': str(ROOT / 'slam.yaml')}.items()),
```

这里启动了两个已有组件：

- `robot_localization/ekf_node`：读取厂家配置，把融合结果从 `/odometry/filtered` 改名为 `/odom`。
- SLAM Toolbox：使用本地 `slam.yaml`，完成生命周期配置与激活，进入建图状态。

`use_sim_time=False` 表示采用真实时间。launch 是系统组织代码，不是在这里实现 EKF 或 SLAM 的数学算法。

### 3.3 EKF 实际融合的量

当前 `ekf.yaml` 中，`odom0_config` 选择原始里程计的**前进速度 vx、绕竖直轴角速度 wz**；`imu0_config` 选择 IMU 的**航向角 yaw**，并设置相对初始朝向。不是把两个传感器里的所有字段都一起使用。

可以这样讲：

> 轮速提供“走多快、转多快”的信息，IMU 提供朝向信息。EKF 根据运动模型、测量与协方差进行估计，得到连续的里程计位置与姿态。

这一步输出 `/odom`，并发布 `odom → base_footprint` 的坐标变换。

### 3.4 为什么还需要 TF

```text
map → odom → base_footprint → base_link → laser_frame
```

| 变换 | 谁提供 | 意义 |
| --- | --- | --- |
| `map → odom` | SLAM Toolbox | 将局部里程计与累计地图对齐 |
| `odom → base_footprint` | EKF | 小车在局部里程计坐标系中的运动 |
| 车体到雷达、IMU 等 | 模型与 robot_state_publisher | 传感器相对车身的安装位置与方向 |

雷达只知道激光点相对自己的距离和角度。通过这条 TF 链，才能把它们放进同一张地图。模型只提供安装关系，不会单独判断小车在房间里的位置。

## 4. 建图：实时雷达如何变成黑白地图

SLAM Toolbox 读取 `/scan`，结合 TF 得到的里程计位姿进行扫描匹配，估计机器人相对环境的位置，积累观测并进行图优化，输出 `/map` 与 `map → odom`。

`slam.yaml` 中重点讲这几个参数：

```yaml
odom_frame: odom
map_frame: map
base_frame: base_footprint
scan_topic: /scan
resolution: 0.05
max_laser_range: 8.0
minimum_time_interval: 0.5
minimum_travel_distance: 0.1
minimum_travel_heading: 0.1
map_update_interval: 1.0
```

- `resolution: 0.05`：地图每个栅格边长 5 cm；边长更小意味着更细的栅格和更大的计算、存储开销，并不自动提高测距精度。
- `minimum_travel_distance/heading`：扫描接纳涉及的位移与角度门槛，0.1 rad 约为 5.7°。还要满足时间、TF 和匹配等条件，不是每收到一帧就必然改变地图。
- `map_update_interval`：地图发布/更新节奏，不等于每隔一秒就一定接纳新观测。

当前 `slam.yaml` 的 `min_laser_range` 配置为 0.05 m，但实测 `/scan.range_min` 声明为 0.12 m。软件参数不能把硬件可靠测距下限变成 5 cm；近处回波高亮明确按消息声明范围过滤。

地图黑色表示占用，白色表示已观测空闲，灰绿色表示未知。静止后新放入的物体可能已有实时回波，而累计地图尚未改变；本轮静态测到了这种差异，但这不能单独解释此前运动过程中所有漏显现象。

## 5. 我们新增的核心显示代码

### 5.1 计算已观测面积

`mapping_visuals.py` 中的 `map_metrics()`：

```python
def map_metrics(msg):
    resolution = msg.info.resolution
    known = sum(cell >= 0 for cell in msg.data)
    free = sum(0 <= cell < 25 for cell in msg.data)
    return {'width_m': msg.info.width * resolution,
            'height_m': msg.info.height * resolution,
            'known_m2': known * resolution ** 2,
            'free_m2': free * resolution ** 2}
```

计算依据是：**面积 = 栅格数量 × 每格边长²**。其中已观测面积包含空闲、占用及其他非未知栅格，不等于可行驶面积；地图宽高也不是已经走过的范围。

### 5.2 查询小车位置并绘制标记

`MappingVisuals.refresh()` 第 152 行附近：

```python
            tf = self.buffer.lookup_transform('map', 'base_footprint', Time())
            tf_age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
            if fresh and -1.0 < tf_age < 1.0:
                p, q = tf.transform.translation, tf.transform.rotation
                frames.append(self.display_frame('rviz_follow', p.x, p.y))
                yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
                pose_text = f'位置：x {p.x:.2f} m，y {p.y:.2f} m，朝向 {math.degrees(yaw):.0f}°'
```

程序查询 `map` 到车体的最新变换，用平移得到 x、y，用四元数计算朝向，再发布箭头、车身示意和文字等 Marker。RViz 订阅 Marker 后负责绘制。

位置由已有定位链提供；显示代码没有重新定位小车。当前车身使用厂家 URDF 原始比例，已移除放大的蓝色框；仅保留 12 cm 长的朝向箭头。

跟随视图使用额外的 `rviz_follow`：位置跟着小车变化，旋转保持单位四元数。因此视图能跟随小车而保持地图方向。这两个显示坐标系不修改实际的 `map → odom → base_footprint` 定位链。

### 5.3 保存已经走过的轨迹

`Trail.add()` 第 54 行附近：

```python
        px, py, pt = self.previous
        delta = math.hypot(x - px, y - py)
        dt = stamp - pt
        if dt < 0 or delta > max(0.4, 0.6 * max(dt, 0.0)):
            self.previous = current
            self.resets += 1
        elif delta >= 0.02:
            self.segments.append(((px, py), (x, y)))
            self.distance += delta
            self.previous = current
```

位移达到 2 cm 才追加线段，减少重复点；异常跳变与时间倒退不计入连线。浅青灰细线（8 mm 宽、25% 透明度）记录本次辅助节点启动后的里程计轨迹，不是未来规划路线，也不是经过 SLAM 图优化后的历史路径。

### 5.4 高亮附近激光回波

`live_obstacle_visuals.py` 的 `nearby_geometry()`：

```python
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= min(scan.range_max, maximum_range):
            previous = None
            continue
        angle = scan.angle_min + index * scan.angle_increment
        current = (distance * math.cos(angle), distance * math.sin(angle))
        points.append(current)
        if previous is not None and math.dist(previous, current) <= maximum_gap:
            segments.extend((previous, current))
        previous = current
    return points, segments
```

核心步骤是：过滤无效与超范围测距，按每束角度计算平面坐标，再把相邻且相距不超过 10 cm 的点连成短线。遇到无效点就断开，避免跨过缺失区域画出假的轮廓。

坐标公式：

```text
θ = angle_min + index × angle_increment
x = distance × cos(θ)
y = distance × sin(θ)
```

当前轮廓显示上限为 8 m，且受消息有效范围限制；连续回波显示短线，只有孤立回波显示小点，原始点层默认关闭。发布 Marker 时保留原始帧和时间，0.4 秒过期；代码里人为设置的 z 偏移只为显示叠放，不是测量到了障碍物高度。

这段代码输出的是显示标记，不是障碍物分类结果，没有修改地图、代价地图或车速。**实时回波高亮与自动避障是两项不同功能。**

## 6. 相机代码：网络数据如何变成画面

相机采用独立的 HTTP MJPEG 视频链路：

```text
读取已保存的相机 IP
  → 连接 http://相机IP:81/stream
  → 分块接收数据
  → 提取完整 JPEG
  → 解码图像并保留最新帧
  → Tkinter 主线程刷新画面
```

本地 `camera_preview.py` 第 62 行的 `read_stream()` 负责接收与解码，第 100 行的 `tick()` 负责显示。

### 6.1 找出完整一帧

网络每次读取 4096 字节，既可能只收到半帧，也可能包含多帧的一部分，所以要保留缓冲区。`jpeg_frames()` 根据 JPEG 的起止标记提取完整图像：

```python
def jpeg_frames(buffer):
    """Return complete JPEG frames and preserve a partial trailing frame."""
    frames = []
    while True:
        begin = buffer.find(b'\xff\xd8')
        if begin < 0:
            return frames, buffer[-1:]
        end = buffer.find(b'\xff\xd9', begin + 2)
        if end < 0:
            return frames, buffer[begin:] if len(buffer) < 4 * 1024 * 1024 else b''
        frames.append(buffer[begin:end + 2])
        buffer = buffer[end + 2:]
```

`FF D8` 是 JPEG 开始标记，`FF D9` 是结束标记。没有接收完整的尾部留到下一次继续拼接。

### 6.2 网络读取与界面刷新分开

```python
# Preview.__init__() 第 59 行附近
threading.Thread(target=self.read_stream, daemon=True).start()
self.root.after(50, self.tick)
```

后台线程负责网络与解码，Tkinter 主线程负责更新控件。双方用锁访问最新帧，减少界面排队；50 ms 是界面检查周期，不代表相机实际有 20 帧/秒。实际接收约为 7 帧/秒，源分辨率为 320 × 240。

超过 2 秒没有新解码帧时隐藏旧画面，避免把冻结图片当实时画面；连接异常后尝试重连。窗口放大只放大像素，不会增加原始图像细节。

当前预览脚本没有导入 `rclpy`，没有发布 `/camera/image_raw`。厂家另有 `camera_driver.py` 可以把视频转为 ROS 图像话题，但这次没有启动它，也没有做相机与雷达融合或视觉 SLAM。

## 7. 分享时怎样说清已有成果与边界

| 内容 | 本次实际情况 |
| --- | --- |
| 传感器驱动、micro-ROS 固件 | 使用厂家已有能力 |
| 定位融合与 SLAM 算法 | 复用 robot_localization 与 SLAM Toolbox |
| 本次新增工作 | 实车接入与启动组织、参数配置、RViz 位置/轨迹/统计、回波高亮、相机预览与诊断 |
| 已验证 | 实车话题、基本 TF 链、地图发布、显示与视频预览 |
| 尚未完成 | 行驶定位可靠性、障碍漏显根因、实车自动避障、Nav2 与蛇形覆盖接入 |

障碍排查可以作为一个实际案例讲：先后观察到车后约 0.62 m 的回波、接触后低于 0.12 m 的无效测距，以及静态约 0.90 m 有效回波但地图仍空白。这说明应分别检查“传感器观测、地图接纳、实时避障”，不能只凭画面判断系统已经安全可用。

## 8. 建议的 5～8 分钟讲解顺序

1. **约 1 分钟：整体目标和数据流。** 用第一张流程图说明建图、视频两条链。
2. **约 1 分钟：启动、话题与 TF。** 打开 `mapping.launch.py`，说明 Agent、EKF、SLAM 各自职责。
3. **约 1 分钟：定位与建图。** 展示 `ekf.yaml` 与 `slam.yaml` 的关键参数。
4. **约 1～2 分钟：新增显示代码。** 展示位置查询、轨迹记录、激光坐标转换三个小片段。
5. **约 1 分钟：相机预览。** 展示 JPEG 拆帧与后台读取/主线程显示。
6. **约 1 分钟：实际结果与不足。** 展示地图、轨迹、视频截图，说明障碍漏显与运动定位仍待验证。

不必逐行讲完整脚本。先让听众理解每个模块的输入和输出，再用少量核心代码说明它如何完成任务。


2026-12-02 默认显示改为地图连续轮廓：`map_outline_visuals.py` 订阅 `/map`，独立发布显示轮廓和填充图。原始地图、实时点与短线默认隐藏，可在 RViz 单独启用对照；当前只合并共线格边，不补断口或过滤小障碍；限制见同目录 README。
