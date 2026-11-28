#!/usr/bin/env bash
set -e
task_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$task_workspace/install/setup.bash"
for task_package in controller_manager gz_ros2_control; do
  if ! ros2 pkg prefix "$task_package" >/dev/null 2>&1; then
    echo "缺少仿真控制依赖，请先在终端执行："
    echo "sudo apt install ros-jazzy-controller-manager ros-jazzy-gz-ros2-control"
    exit 1
  fi
done
exec ros2 launch robot_bringup robot_nav2.launch.xml "$@"
