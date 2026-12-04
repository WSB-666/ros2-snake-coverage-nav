# SLAM Toolbox 拼图分裂对照实验

2026-12-04：实车第一圈后再经过旧位置时，地图出现分裂。日志多次出现 `/scan` 时间从 Unix 日期时间变为开机计时（约 6420 秒、7040 秒），被 TF 消息过滤器拒绝。一次 12 秒采样三路传感器时间正常，因此属于间歇异常。尚不能确认分裂是时间异常、里程计漂移、局部匹配或错误回环中的哪一项导致。

## 当前实验

`guarded_mapping.launch.py` 沿用本机 MicroROS_V2 的模型、EKF、显示和 SLAM 配置，启动独立诊断会话，不覆盖默认启动方式或已保存地图。硬件路径目前固定为 `/home/wsb/data/ros2/MicroROS_V2`。

- `sensor_time_guard.py` 将 `/scan`、`/imu`、`/odom_raw` 中时间有效且递增的消息转发到 `/mapping/` 下对应话题。
- 拒绝晚到超过 1 秒、超前超过 0.2 秒、重复或倒退的时间戳；保留合法消息原始采集时间，不按接收时间重打时间戳。
- EKF 和 SLAM 消费过滤后的数据，原始话题不变；每 5 秒输出累计通过/拒绝数量。
- SLAM 临时关闭 `do_loop_closing`，每两帧处理一帧，扫描等待队列设为 10。
- 不发布底盘、云台运动指令。保持实机遥控。

先停掉其他建图进程，再在 ROS Jazzy 与厂家工作区环境下运行：

```bash
source /opt/ros/jazzy/setup.bash
source /home/wsb/data/ros2/MicroROS_V2/mircoros_v2/install/local_setup.bash
export ROS_DOMAIN_ID=49
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
ros2 launch /home/wsb/data/ros2/project/snake_coverage_ws/tools/real_robot/guarded_mapping.launch.py
```

## 验证与限制

已用有效、开机计时、过期/未来、重复与倒退时间戳验证过滤逻辑。实车验证需慢速完成第一圈和第二圈，观察地图及拒绝计数。

这是组合诊断配置，不能凭地图改善就认定某一个因素是根因。过滤只能保护下游，不能修复板端同步；长时间拒绝消息会导致建图停滞和里程计估计退化，应停稳排查连接。关闭回环也意味着失去全局误差修正，不应作为导航精度验证通过的依据。若第二圈仍分裂，应检查原始/融合里程计和局部扫描匹配；若不再分裂，再固定其他设置、单独恢复回环对比。
