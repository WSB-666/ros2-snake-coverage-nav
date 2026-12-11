# 实车蛇形覆盖运行入口

用于已保存地图上的 AMCL 定位、蛇形规划、MPPI 跟踪和防碰撞。需要先编译本仓库，以及厂家 `MicroROS_V2/mircoros_v2` 工作区；micro-ROS Agent 须已连接实车。默认 ROS_DOMAIN_ID 为 49，可通过 `ROBOT_DOMAIN_ID` 覆盖。

## 启动

在仓库根目录执行：

```bash
# 默认仅向 /coverage/test_cmd_vel 输出速度，不连接电机话题。
./tools/real_robot/start-coverage.sh

# 只启动定位，便于检查实车数据；不要与完整覆盖栈同时启动。
./tools/real_robot/start-coverage.sh navigation:=false

# 指定地图，厂家工作区路径可通过 ROBOT_ROOT 覆盖。
MAP=/absolute/path/map.yaml ./tools/real_robot/start-coverage.sh
```

默认地图为 `~/data/ros2/MicroROS_V2/real_robot/maps/enclosed_gmapping_20261204.yaml`。进入 RViz 后先用 **2D Pose Estimate** 指定实际位置和朝向，确认激光与墙体重合。测试模式下发送 **Nav2 Goal** 可以检查覆盖路线及速度链路，但车辆保持静止，最终可能因未移动而触发进展超时，这不代表实车跟踪失败。

需要实际运行时，先退出测试会话，再启动：

```bash
./tools/real_robot/start-coverage.sh motion:=true
```

重新确认定位后再发送目标。此时速度输出到 `/cmd_vel`。用 `Ctrl+C` 结束会话；无需电脑遥控器。脚本使用文件锁，避免本入口重复启动。

本机厂家目录下的 `start-coverage.sh` 已转发到仓库中的这个入口。其他建图、导航脚本不受该入口管理，运行前应先退出那些会话，避免重复发布 TF 或速度。

## 文件与数据流

- `bringup.launch.py`：统一启动原始时间校验、实车模型、EKF、AMCL 和导航节点。
- `nav2.yaml`：实车覆盖配置，使用 MPPI 与本仓库的 `snake_planner::SnakePlanner`。保持 Nav2 自带的周期重规划和恢复行为树。
- `verify_collision_timing.py`：隔离 DDS 域内调用真正的 Nav2 防碰撞节点，复现并验证时间同步问题。
- `../sensor_time_guard.py`：已有时间校验器，拒收过期、异常或倒退的时间戳，保留原始采样时间。

```text
/scan、/imu、/odom_raw → 时间校验 → /mapping/*
/mapping/imu、/mapping/odom_raw → EKF → /odom、odom→base_footprint
地图、/mapping/scan → AMCL → map→odom
蛇形规划 → MPPI → /cmd_vel_nav → 速度平滑 → /cmd_vel_smoothed
          → 防碰撞 → /coverage/test_cmd_vel（默认）或 /cmd_vel（motion:=true）
```

坐标变换各有一个发布者：EKF 发布 `odom→base_footprint`，AMCL 发布 `map→odom`，robot_state_publisher 发布实车传感器外参。EKF 用测得速度预测到当前时刻。启动链路不再运行修改激光时间的 `scan_time_sync.py`，也不运行两个重发旧位姿、填写未来时间的 TF 中继。

防碰撞允许等待最多 0.2 秒获取真实 TF，同时保留运动补偿。雷达数据超过 0.5 秒仍不可用时停车。`StopPolygon` 使用明确的 `stop` 动作；旧配置实际写成了 `slowdown`，且使用了不识别的比例参数，不能当作有效停车保护。当前停车区为前向 0.20 米、后向 0.16 米、左右各 0.16 米，至少 3 个激光点进入时停车；它是附加保护区，不能替代完整的车体碰撞检查。速度上限及蛇形间距未因这次修复放宽。

## 验证

在仓库根目录运行：

```bash
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 tools/real_robot/coverage_runtime/verify_collision_timing.py \
  --output /tmp/coverage-collision-report.json
```

默认隔离域 74，发现范围限制在本机，模拟数据只发往 `/fixture/*`。脚本拒绝选择实车域 49。检查包含：零等待导致误停、允许等待后通过、障碍停车及移除后恢复、雷达超时停车及恢复、TF 缺失停车及恢复。

2026-12-11 验证记录：

- 上述 8 项检查全部通过。模拟 20 Hz TF 晚到 40 ms 时，零等待配置在空旷场景停车，0.2 秒等待配置可通过；没有改写传感器采样时间。
- 隔离域 75 的合成方形地图测试中，9 个定位/导航生命周期节点均为 active；Nav2 接受目标，生成 1959 点覆盖路径并周期更新；107 条测试速度中 99 条非零；电机话题没有发布者。该测试验证启动、插件、行为树及速度链路，没有验证实车完成整圈覆盖。
- 实车静止检查 20 秒，校验输出的雷达、IMU、里程计时间戳与收到的原始时间戳全部一致；没有 TF 变换报错，但雷达仍间歇超过 0.5 秒无新数据。200 条测试输出中 22 条停车，日志对应真实数据超时。另有一次较长的三路时间戳异常被校验器拒收，随后恢复；尚不能确定来自车端时钟还是传输积压。

因此，本次已验证短暂 TF 不同步引起的误停车修复，实车传感器链路的间歇断流仍需继续排查。短时间 ping 正常不能替代传感器连续性检查。未通过关闭防碰撞、伪造采样时间或扩大断流容忍来掩盖这个问题。

本机旧入口和时间中继的备份位于厂家目录 `real_robot/backups/coverage_sync_20261211/`。本次修改未改写厂家固件或硬件参数。


## 2026-12-11 实车试跑与无线连接对照

RViz 设定初始位姿后，实车域接受行驶目标，规划器生成 81 格覆盖路线。控制任务启动约 2.45 秒后，雷达数据超过 0.5 秒未更新，防碰撞节点要求停车；控制器随后因 map/odom 变换无法及时获取而终止任务。本次未完成覆盖，也没有记录可用于计算任务行驶距离的完整轨迹。

保持自动行驶关闭，将电脑从信号较弱的 5GHz 接入点切到同名网络中较强的 2.4GHz 接入点，电脑 IP 和小车 Agent 地址保持一致。静止测量结果：

| 电脑无线连接 | 观察时长 | 雷达最长到达间隔 | IMU 最长到达间隔 | 原始里程计最长到达间隔 | 雷达间隔超过 0.5 秒次数 |
| --- | --- | --- | --- | --- | --- |
| 5GHz，约 −76 dBm | 20 秒 | 1.300 秒 | 1.286 秒 | 1.296 秒 | 6 |
| 2.4GHz，约 −46 dBm | 20 秒 | 0.280 秒 | 0.152 秒 | 0.176 秒 | 0 |
| 同一 2.4GHz 接入点复测 | 60 秒 | 0.213 秒 | 0.148 秒 | 0.166 秒 | 0 |

此次同时改变了接入点、频段及信号条件，因此只能确认无线接入调整后数据连续性明显改善，不能单独归因于频段。静止复测不代表运动中已稳定完成覆盖，控制器的 TF 报错也仍需通过行驶复测验证。

电脑已保存优先连接所选接入点的独立网络配置，原连接保留供回退。换场地后应重新检查附近接入点与电脑 IP。现场记录保存在厂家目录 `local_state/coverage/link_check_20261211/`，实车失败日志在 `local_state/coverage/physical_trial_20261211/`。诊断结束时导航节点为 inactive，定位和 RViz 保持运行。
