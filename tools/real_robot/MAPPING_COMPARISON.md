# 三种实车建图方法对比（2026-12-04）

地图目录：`/home/wsb/data/ros2/MicroROS_V2/real_robot/maps/`。

| 方法 | 保存文件前缀 | 实验条件 |
| --- | --- | --- |
| Cartographer | enclosed_cartographer_20261204 | 厂家 2D 配置，另存 pbstream，未加时间过滤 |
| SLAM Toolbox | enclosed_slam_toolbox_guarded_20261204 | 时间过滤、关闭回环、隔帧处理；另存 data 和 posegraph |
| Gmapping | enclosed_gmapping_20261204 | 使用时间过滤，5 厘米栅格，隔帧处理；用户完成三圈后保存 YAML/PGM |

前两份地图 YAML/PGM 保存成功，SLAM Toolbox 序列化返回 result=0。记录的是实际配置下的结果，不是相同参数或相同输入的严格算法性能测试。

## Gmapping 启动

本机 Jazzy 无可用已安装 Gmapping。使用 Project-MANAS/slam_gmapping 的 eloquent-devel 分支（含 openslam_gmapping），在独立目录 `MicroROS_V2/local_state/gmapping_ws` 编译。源码下载地址：

https://codeload.github.com/Project-MANAS/slam_gmapping/tar.gz/refs/heads/eloquent-devel

本次下载包 SHA256：`6d974c2e1416a3a93e6823b1aff2a14fe2e9b1c0c7e52907976b8d7c1878c17f`。

`gmapping_jazzy.patch` 是相对该下载包的补丁：更新 Jazzy 头文件、将原固定默认值声明为参数，使厂家配置生效，并使地图支持持久订阅。应用：在解压根目录运行 `patch -p1 < gmapping_jazzy.patch`；随后在工作区运行 `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`。

停掉其他建图会话，确保 Agent 正在运行：

```bash
source /opt/ros/jazzy/setup.bash
source /home/wsb/data/ros2/MicroROS_V2/mircoros_v2/install/local_setup.bash
source /home/wsb/data/ros2/MicroROS_V2/local_state/gmapping_ws/install/local_setup.bash
export ROS_DOMAIN_ID=49
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
ros2 launch /home/wsb/data/ros2/project/snake_coverage_ws/tools/real_robot/gmapping_mapping.launch.py
```

参数源为厂家 `config/slam_gmapping.yaml`，重复顶层键由 YAML 解析取最后一组；诊断启动器显式设置 base_footprint、有效最大量程 8 米、建图量程 4 米、分辨率 0.05 米及隔帧处理。厂家源码不修改；算法移植补丁在本地独立工作区。

## 对比方式

实机遥控，以相近速度和路线绕场地，包含直线、转弯和回到起点。不要在两次实验间移动围挡。比较：边长与实际尺寸、直线边界和角点、重复一圈后的重影/分裂、缺口和围挡外误建区域。灰色未知区、不同地图原点和初始外框大小不作为精度结论。严格比较应录制同一份传感器数据并离线回放。

Gmapping 三圈地图已保存并验证 PGM 可读取，384×384 格、0.05 米/格。该尺寸含初始未知区，不等于实际场地尺寸。保存后未停止当前建图会话。
