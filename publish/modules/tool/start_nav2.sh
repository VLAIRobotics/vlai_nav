#!/usr/bin/env bash
set -euo pipefail

# 板端运行：MID360 + FAST-LIO + Patchwork++ + FastDEM + Nav2
# 全局规划器：Theta*；局部控制器：TEB
# 用法: ./start_nav2.sh sensor_height:=0.30 visualize:=true
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/logging.sh"
start_tool_logging "start_nav2"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
WORKSPACE_SETUP="${WORKSPACE_SETUP:-${SCRIPT_DIR}/../install/setup.bash}"

python3 "${SCRIPT_DIR}/check_workspace.py" "${SCRIPT_DIR}/.."

[[ -r "${ROS_SETUP}" ]] || { echo "ROS setup not found: ${ROS_SETUP}" >&2; exit 1; }

source_setup() {
  local setup_file="$1"
  set +u
  source "${setup_file}"
  set -u
}

source_setup "${ROS_SETUP}"
if [[ -r "${WORKSPACE_SETUP}" ]]; then
  source_setup "${WORKSPACE_SETUP}"
else
  echo "[!] 找不到工作区环境: ${WORKSPACE_SETUP}" >&2
  echo "[!] 请先在工作区根目录执行: colcon build --symlink-install" >&2
fi

navigation_params_file="$(ros2 pkg prefix bringup)/share/bringup/config/nav2_theta_teb.yaml"
for argument in "$@"; do
  case "${argument}" in
    params_file:=*) navigation_params_file="${argument#params_file:=}" ;;
  esac
done
python3 "${SCRIPT_DIR}/check_workspace.py" "${SCRIPT_DIR}/.." \
  --plugin-config "${navigation_params_file}"

if [[ "${NAV2_AUTO_RESTART:-1}" != "1" ]]; then
  exec ros2 launch bringup nav2_theta_teb.launch.py "$@"
fi

max_restarts="${NAV2_MAX_RESTARTS:-3}"
restart_window="${NAV2_RESTART_WINDOW_SEC:-300}"
restart_count=0
window_started="$(date +%s)"
stopping=0
trap 'stopping=1' INT TERM

while (( stopping == 0 )); do
  set +e
  ros2 launch bringup nav2_theta_teb.launch.py "$@"
  launch_status=$?
  set -e

  (( stopping == 1 )) && break
  now="$(date +%s)"
  if (( now - window_started >= restart_window )); then
    restart_count=0
    window_started="${now}"
  fi
  if (( restart_count >= max_restarts )); then
    echo "[!] Nav2 stopped ${restart_count} times within ${restart_window}s; refusing another automatic restart (last status ${launch_status})." >&2
    exit "${launch_status}"
  fi
  backoff=(2 5 10)
  delay="${backoff[$restart_count]:-10}"
  restart_count=$((restart_count + 1))
  echo "[!] Nav2 stack stopped (status ${launch_status}); restarting in ${delay}s (${restart_count}/${max_restarts})." >&2
  for ((remaining=delay; remaining>0 && stopping==0; remaining--)); do
    sleep 1
  done
done
