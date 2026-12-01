# 来源与演示适配

- 源码仓库：https://github.com/zyf54/ros2-mobile-robot-navigation
- 固定提交：`edcc05b0bbbeef40b3458210140c0b5df4ca49b1`
- 取回日期：2026-12-01
- 仓库许可：Apache-2.0，见本目录 `LICENSE` 和各包中的许可文件。
- 上游 README 完整保存在 `UPSTREAM_README.md`。

`snake_planner.cpp`、对应头文件和 `nav2_params.yaml` 与上述提交逐字节一致。没有合入外层工作空间的避障算法、速度调整或地图缩小改动。

为了让这份工程能在本机和其他电脑上运行，仅对上游 3 个文件做了资源路径适配：

1. `src/robot_bringup/worlds/worlds.sdf`：将作者 `/home/zyf/.gz/...` 的墙体模型绝对路径改为 `model://aws_robomaker_warehouse_WallB_01`。
2. `src/robot_bringup/CMakeLists.txt`：安装新增的 `models` 目录。
3. `src/robot_bringup/launch/robot_control.launch.xml`：设置随包模型目录的 `GZ_SIM_RESOURCE_PATH`。

其余上游文件保持内容不变。额外增加了手动运行说明、环境入口 `env.sh`、`COLCON_IGNORE`、地图输出目录和模型资源。`COLCON_IGNORE` 用于避免外层编译发现重复包，独立编译时请使用 `--base-paths src`。

## 墙体模型

- 名称：`aws_robomaker_warehouse_WallB_01`
- 发布者：OpenRobotics，Gazebo Fuel 第 4 版
- 来源：https://fuel.gazebosim.org/1.0/OpenRobotics/models/aws_robomaker_warehouse_WallB_01/4/files
- 许可：Creative Commons Attribution 4.0 International，https://creativecommons.org/licenses/by/4.0/
- 资源路径：`src/robot_bringup/models/aws_robomaker_warehouse_WallB_01/`
- 下载的模型、网格、纹理、配置及元数据保持原内容，没有下载展示缩略图。模型许可和来源见资源目录的 `LICENSE`、`ATTRIBUTION.md`。

上游附带的 `example_worlds.sdf` 还引用了作者的私人家具资源，当前默认启动不使用它。这里补齐的是默认 `worlds.sdf` 所需的同一个墙体模型。
