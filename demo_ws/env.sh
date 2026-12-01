#!/usr/bin/env bash
# 在每个演示终端中执行：source env.sh
_demo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# 只注册系统 ROS 与本目录内的包，避免误用外层工作空间同名包。
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_PACKAGE_PATH
source /opt/ros/jazzy/setup.bash
if [[ -f "${_demo_root}/install/local_setup.bash" ]]; then
  source "${_demo_root}/install/local_setup.bash"
fi
export ROS_DOMAIN_ID=43
export ROS_LOCALHOST_ONLY=1
unset _demo_root
