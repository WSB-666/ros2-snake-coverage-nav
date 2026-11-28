# ros2-snake-coverage-nav
ROS 2 Jazzy + Nav2 蛇形覆盖导航仿真

基于 ROS 2 Jazzy、Gazebo Harmonic 和 Nav2 的差速小车仿真。默认场景为 **8 米 × 6 米** 的房间，含方箱、圆柱、长条和 L 形障碍物。

一个可复现的室内覆盖导航最小闭环：从 Gazebo 场景、SLAM 建图到 Nav2 覆盖执行与安全刹车，配套独立验证脚本，用于学习和二次开发。

当前功能包括遇障分段的蛇形扫描、A* 绕障连接、进度保留、末尾沿边补扫，以及按实际运动方向和速度计算的刹车保护。完整新一轮覆盖、所有动态障碍及实体车尚未验证。

## 启动

已完成本机编译时，在工作空间目录执行：

```bash
bash run_navigation.sh
```

在 RViz 使用 **Nav2 Goal** 发起覆盖任务。目标点用于区分任务，并非普通的点到点导航终点。重新点击明显不同的目标会开始新任务。

首次编译、SLAM、切换地图及关闭方法见 [运行说明](docs/RUNNING.md)。

## 文件放在哪里

```text
snake_coverage_ws/
├── README.md                 # 从这里开始
├── run_navigation.sh         # 日常启动入口
├── src/                      # 四个 ROS 2 功能包
│   ├── path_planning/        # 网格避障、路径搜索、覆盖路线与 Nav2 插件
│   ├── twist_converter/      # 动态刹车保护、速度消息输出
│   ├── robot_bringup/        # 启动文件、参数、地图、场景及两色带显示
│   └── robot_description/    # 小车模型、传感器、RViz 配置
├── tools/                    # 地图生成、验证和开发工具，按用途分目录
├── docs/                     # 当前使用说明与历史归档
├── validation/               # 验证结果，按用途分目录
├── .upstream_backup/         # 改进前的原始文件备份
└── build/ install/ log/      # colcon 自动生成，不在这里修改源码
```

## 按目的查找

| 想做什么 | 去哪里 |
|---|---|
| 运行、编译、关闭仿真 | [运行说明](docs/RUNNING.md) |
| 看懂代码和数据流 | [代码导读](docs/ARCHITECTURE.md) |
| 修改速度、避障距离、覆盖间距 | [参数说明](docs/CONFIGURATION.md) |
| 运行验证、查找结果 | [验证说明](docs/TESTING.md)、[结果索引](validation/README.md) |
| 调整房间大小或障碍物 | [工具目录](tools/README.md)中的地图生成器 |
| 查找原来的文件位置 | [整理对照表](docs/ORGANIZATION.md) |
| 查看之前的调试过程 | [开发历史归档](docs/archive/development-history.md) |

## 当前几个常用参数

参数集中在 `src/robot_bringup/config/nav2_params.yaml`。两个 `safety_margin` 分别属于全局规划器和底盘保护层，作用不同，详见参数说明。

| 项目 | 当前值 |
|---|---:|
| 直线期望速度 | 0.30 米/秒 |
| 蛇形扫描间距 | 0.50 米 |
| 规划额外间距 | 0.08 米 |
| 末尾沿边补扫 | 开启 |
| 地图膨胀半径 | 0.55 米 |

RViz 的红色内圈表示车身碰撞代价区，黄色外圈表示可通行的代价区；实际刹车空间随运动速度、方向变化。

项目来源：[zyf54/ros2-mobile-robot-navigation](https://github.com/zyf54/ros2-mobile-robot-navigation)。原始许可证见 [LICENSE](LICENSE)。
