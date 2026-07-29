#!/usr/bin/env bash
set -e

MODULE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$(cd "$MODULE_ROOT/.." && pwd)"
CONFIG="${PIPELINE_CONFIG:-$MODULE_ROOT/config/pipeline_runtime.yaml}"

source /opt/ros/jazzy/setup.bash
source "$WS_ROOT/install/setup.bash"
eval "$(python3 "$MODULE_ROOT/scripts/pipeline_config.py" "$CONFIG")"

terminate_matching() {
  local pattern="$1" label="$2" pids
  pids="$(pgrep -u "$(id -u)" -f "$pattern" || true)"
  [[ -z "$pids" ]] && return
  echo "Stopping $label: ${pids//$'\n'/ }"
  kill -TERM $pids 2>/dev/null || true
  sleep 1
  pids="$(pgrep -u "$(id -u)" -f "$pattern" || true)"
  [[ -z "$pids" ]] || kill -KILL $pids 2>/dev/null || true
}

terminate_matching '/aura_data_acquisition/(aura_runtime|aura_hover_runtime|aura_moving_runtime|aura_collect|collect_vehicle)' AURA
terminate_matching '/wise_observer/wise_shadow' WISE
terminate_matching '/aegis_control/aegis_shadow' AEGIS
terminate_matching '/opt/ros/jazzy/bin/ros2 run (aura_data_acquisition|wise_observer|aegis_control) ' 'ROS wrappers'
terminate_matching "ros2 bag record -o $MODULE_ROOT" 'pipeline rosbag'

ros2 run aura_data_acquisition stop_stack.sh >/dev/null 2>&1 || true
echo "PIPELINE_PROCESSES_STOPPED"
