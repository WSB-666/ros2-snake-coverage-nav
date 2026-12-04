# 厂家视觉示例：颜色检测

2026-12-04 在本机跑通厂家 `detect_color_node`，使用厂家的 HSV 颜色检测代码，不启动目标跟随、云台控制或底盘运动。厂家源码未改写。

数据链：相机 HTTP MJPEG → 厂家 `camera_driver.py` → `/camera/image_raw` → 厂家 `detect_color_node` → 检测窗口与 `/detect_color/debug_image`。

## 操作

- 默认阈值偏红色，拿红色物体放在相机前方观察圈选结果。
- 点击识别窗口使其获得键盘焦点，按 `r`，鼠标拖框选取一块单一颜色，程序会按该颜色检测；阈值保存在本机 `local_state/visual_color_hsv.txt`。
- `q` 或 `Esc` 退出识别节点；相机接收节点需另行停止。
- 颜色检测只按像素颜色圈选，不会理解物体类别，也不负责避障。

## 本机重新启动

先关闭独立相机预览，避免同时拉取多个视频流。需要系统 ROS 2 Jazzy、OpenCV、CvBridge；厂家颜色包已单独编译。

终端 1：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=49
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export PYTHONPATH="/home/wsb/data/ros2/MicroROS_V2/mircoros_v2/src/microros_v2_bringup:${PYTHONPATH:-}"
python3 -m microros_v2_bringup.camera_driver --ros-args \
  -p camera_url:=http://192.168.20.30:81/stream -p startup_delay:=0.0
```

相机地址可能变化，需按实际地址替换。当前未提供该相机实测标定文件，因此不会发布有效的标定 CameraInfo；不能拿默认内参当作这台相机的标定结果。

终端 2：

```bash
source /opt/ros/jazzy/setup.bash
source /home/wsb/data/ros2/MicroROS_V2/mircoros_v2/install/local_setup.bash
export ROS_DOMAIN_ID=49
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 run microros_v2_opencv_visual_pkg detect_color_node --ros-args \
  -p hsv_file:=/home/wsb/data/ros2/MicroROS_V2/local_state/visual_color_hsv.txt \
  -p publish_debug_image:=true -p window_name:='Yahboom Color Detection' \
  -p Smax:=255 -p Vmax:=255
```

首次在其他环境使用，应先构建厂家的 `microros_v2_opencv_visual_pkg`。启动颜色节点本身不需要 Agent；Agent 用于底盘数据和指令的通信。

## 本次验证与后续

一次 8 秒采样收到原图 54 条、检测图 55 条（不同话题独立采样，数量可略有差异），检测日志报告 1 个颜色目标，`/cmd_vel` 发布节点为空。这里证明图像链路和检测代码已运行，不代表已验证识别准确率或端到端延迟。

厂家相机驱动发布的原图为 640×480，颜色节点处理图为 320×240；驱动含缩放处理，不能据发布图像尺寸推断传感器原生分辨率。

本机还可进一步尝试厂家人脸检测和二维码识别。YOLO 当前缺少模型权重及 `torch`、`ultralytics` 等推理依赖，本次没有启动 YOLO；MediaPipe 依赖也尚未安装。
