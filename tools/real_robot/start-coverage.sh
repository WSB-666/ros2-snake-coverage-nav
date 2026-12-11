#!/usr/bin/env bash
# Saved-map coverage. Default: all velocity output goes to a test topic.
# ./start-coverage.sh motion:=true  enables the physical motor topic after localization.
set -eo pipefail
TOOLS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SNAKE_WS="$(cd -- "$TOOLS/../.." && pwd)"
ROBOT_ROOT="${ROBOT_ROOT:-${HOME}/data/ros2/MicroROS_V2}"
source /opt/ros/jazzy/setup.bash
source "$SNAKE_WS/install/local_setup.bash"
# Vendor robot_description must take precedence over the simulation model.
source "$ROBOT_ROOT/mircoros_v2/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROBOT_DOMAIN_ID:-49}"
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
mkdir -p "$ROBOT_ROOT/local_state"
exec 9>"$ROBOT_ROOT/local_state/coverage.lock"
flock -n 9 || { echo '覆盖栈已在运行，请复用或先关闭旧会话。'; exit 1; }
MAP_ARG=()
[[ -z "${MAP:-}" ]] || MAP_ARG=(map:="$MAP")
printf '原始传感器时间戳；EKF/AMCL 各自发布唯一坐标变换。默认速度只输出到 /coverage/test_cmd_vel。\n'
exec ros2 launch "$TOOLS/coverage_runtime/bringup.launch.py" robot_root:="$ROBOT_ROOT" "${MAP_ARG[@]}" "$@"
