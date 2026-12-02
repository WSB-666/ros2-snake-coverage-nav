#!/usr/bin/env bash
# 只读检测；不启动 Agent，也不发布运动指令。
set -eo pipefail
_check_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROBOT_DOMAIN_ID:-49}"
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
exec /usr/bin/python3 "${_check_root}/sensor_check.py" "$@"
