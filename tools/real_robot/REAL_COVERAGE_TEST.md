# 保存地图接入实车蛇形规划（2026-12-04）

## 当前验证结果

主控通过 CP2102 读取到原 Agent 为 192.168.20.27:8090、域49；电脑现为 192.168.20.39。只更新 Agent 地址并回读验证，电机/IMU PID、舵机偏移、速度校准及域ID均核对未变，没有读取或改写密码。六秒实车检查收到雷达85、IMU158、原始里程计114条消息。

场地未变，小车最初在上午起点附近。静止扫描与 Cartographer 地图在原点附近匹配，作为 AMCL 初值假设；随后地图定位、融合里程计、机器人模型、地图与蛇形规划器接通。匹配得分是本次自定义端点距离评分，不是定位正确率。后续加载不同地图仍需要重新核对初始位姿。

用户遥控将车向内移动两次后，当前起点的余量检查通过。实车位姿请求 Nav2 `ComputePathToPose` 成功：158点、约7.81米，路径留在 `/coverage/preview`，RViz橙色线可查看。`coverage_test_20261204/live_cartographer_preview.json` 保存本次路径。这里运行的是规划预览，未运行控制器，没有自动行驶或完成覆盖的结论。

## 地图与区域

`coverage_preview.launch.py` 加载原始地图供 AMCL 定位；仅为规划生成单独的 `/coverage/map`：从主要墙体轮廓估计最小外接矩形，矩形外设为未知，原始占用/空闲数据不修改。这是当前箱式场地的初始工作区域，需要人工对照，不是任意场地的可靠自动边界识别方法。窄缝、内部障碍和未知格仍保留。

实际规划沿用工作区当前 `snake_planner::SnakePlanner`，行距0.25米、名义覆盖宽度0.25米，模型外接圆半径0.14米、额外安全余量0.04米；算法另计栅格与采样余量。名义覆盖宽度不是实车清扫能力测量。不要缩小车体半径来绕过起点占用检查。

当前工作区规划器另有已有的未提交改动；本次仅提交实车接入工具和测试资料，不合并那些改动。本报告描述的是此本机工作区实际测试，不保证仅拉取此提交即可获得完全相同的规划器实现。

## 启动与切图

先让小车和电脑连在同一网络，确保车端 Agent IP 为电脑当前地址，独立启动 Agent。停止其他建图/定位会话，避免两个节点同时发布 map→odom。

```bash
source /opt/ros/jazzy/setup.bash
source /home/wsb/data/ros2/project/snake_coverage_ws/install/local_setup.bash
# 厂家模型环境放在后面，避免同名 robot_description 加载仿真车模型。
source /home/wsb/data/ros2/MicroROS_V2/mircoros_v2/install/local_setup.bash
export ROS_DOMAIN_ID=49
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
export COVERAGE_MAP=/home/wsb/data/ros2/MicroROS_V2/real_robot/maps/enclosed_cartographer_20261204.yaml
ros2 launch /home/wsb/data/ros2/project/snake_coverage_ws/tools/real_robot/coverage_preview.launch.py
```

RViz里用 **2D Pose Estimate** 在真实位置按住拖出朝向，对照激光与地图的墙体重合情况。AMCL未初始化前不会有完整 map→odom→base_footprint 链。位姿图朝向不同，不能直接复制另一份地图的坐标和朝向。

定位对齐后，在相同ROS环境的另一个终端请求路线：

```bash
python3 /home/wsb/data/ros2/project/snake_coverage_ws/tools/real_robot/preview_coverage_plan.py
```

该工具按需配置/激活 planner_server，调用 `ComputePathToPose` 并持续发布路径；不调用 `NavigateToPose` 或 `FollowPath`，不发布速度。保留该终端运行以便RViz晚加入也能接收路线。目标参数 `--goal-x/--goal-y` 是此插件的规划请求标识，不意味着蛇形覆盖终点一定是该坐标。

切另外两份地图时，先停止整个预览会话及请求工具，再修改 `COVERAGE_MAP` 为 `enclosed_slam_toolbox_guarded_20261204.yaml` 或 `enclosed_gmapping_20261204.yaml`，重新启动和设定真实初始位姿。不要把上午建图程序同时开着。

## 三份地图静态路径检查

![三份地图静态蛇形测试](coverage_test_20261204/saved_maps_snake_routes.png)

| 保存地图 | 路径点 | 长度 | 路径采样点到最近障碍/未知栅格中心的最小距离 |
| --- | ---: | ---: | ---: |
| Cartographer | 187 | 9.30米 | 0.255米 |
| SLAM Toolbox | 155 | 7.70米 | 0.269米 |
| Gmapping | 167 | 8.30米 | 0.255米 |

这组测试使用本机C++蛇形核心、各自主体工作区域和各自最大空旷位置作为示例起点。已检查路径点在已知空地内、连续相邻、最低栅格距离满足检查值；不是当前真实小车起点，也不是实车轨迹。地图不相同，长度不能直接作为算法优劣排名，不能据此证明全部区域被物理覆盖。重跑可使用 `render_saved_map_routes.py --maps ... --probe ... --output ...`；`--probe` 指向按本机 `tools/validation/coverage_route_probe.cpp` 编译的可执行文件，采用与本次规划器一致的网格/寻路/覆盖源码。

## 自动行驶仍未通过的条件

实车时间戳异常仍会间歇出现，已由时间检查层拒绝，未重打采集时间。静止稳定或路线生成成功不能证明行驶定位稳定。

此外，现有仿真 `VelocitySafetyNode::validScan` 对任一低于有效下限、NaN等测量拒绝整帧。本次3秒有效时间扫描检查中17帧全部含低于下限的0值，最新一帧有14个。不能把0值直接改成无穷远，也不能关闭保护直接接电机。因此目前做到保存地图定位与蛇形路线预览；自动行驶还需要确认厂家0值语义、近距离/盲区情况，并适配、验证实车安全输入与速度接口。

截至本次检查 `/cmd_vel` 发布者为0。实机遥控可继续使用，程序未抢占底盘速度。
