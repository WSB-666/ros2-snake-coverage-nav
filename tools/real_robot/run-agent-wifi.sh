#!/usr/bin/env bash
# 只启动通信桥接，不启动遥控、建图或导航。
set -eo pipefail
_agent_root="${ROBOT_AGENT_WS:-${HOME}/data/ros2/micro_ros_agent_ws}"
if [[ ! -f "${_agent_root}/env.sh" ]]; then
    printf '找不到 Agent 环境：%s/env.sh，请设置 ROBOT_AGENT_WS。\n' "${_agent_root}" >&2
    exit 1
fi
source "${_agent_root}/env.sh"
set -u
export ROS_DOMAIN_ID="${ROBOT_DOMAIN_ID:-49}"
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
_agent_port="${ROBOT_AGENT_PORT:-8090}"
_agent_verbosity="${ROBOT_AGENT_VERBOSITY:-2}"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/microros-agent-${UID}-${_agent_port}.lock"
if ! flock -n 9; then
    printf 'UDP %s 的 Agent 已启动，请复用现有进程。\n' "${_agent_port}" >&2
    exit 1
fi
# 同时识别旧脚本启动、没有持有上述进程锁的 Agent。
python3 - "${_agent_port}" <<'PY'
import socket
import sys
try:
    port = int(sys.argv[1])
    if not 1 <= port <= 65535:
        raise ValueError('port out of range')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('0.0.0.0', port))
except (ValueError, OSError) as exc:
    print(f'Agent 端口检查失败：{exc}；如已有 Agent，请复用它。', file=sys.stderr)
    sys.exit(1)
PY
printf 'micro-ROS Agent：domain=%s，UDP=%s，日志级别=%s\n' \
    "${ROS_DOMAIN_ID}" "${_agent_port}" "${_agent_verbosity}"
ip -4 -brief address show scope global
printf '接收端启动不代表小车已连上；请另开终端运行 check-sensors.sh。\n'
exec ros2 run micro_ros_agent micro_ros_agent udp4 --port "${_agent_port}" -v "${_agent_verbosity}"
