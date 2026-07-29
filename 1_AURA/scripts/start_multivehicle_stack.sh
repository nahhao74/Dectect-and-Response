#!/usr/bin/env bash
set -euo pipefail

DEBUG=0
for argument in "$@"; do
  case "$argument" in
    --debug) DEBUG=1 ;;
    *) echo "Usage: $0 [--debug]" >&2; exit 2 ;;
  esac
done

export ROS_DOMAIN_ID="${AURA_DOMAIN_ID:-${ROS_DOMAIN_ID:-41}}"
export AURA_DOMAIN_ID="$ROS_DOMAIN_ID"
export AURA_AGENT_PORT="${AURA_AGENT_PORT:-8888}"
export PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
[[ "$DEBUG" -eq 1 ]] && export AURA_STARTUP_OUTPUT=terminal

ros2 run aura_data_acquisition check_dependencies.sh
ros2 run aura_data_acquisition prepare_worlds --px4-dir "$PX4_DIR"
ros2 run aura_data_acquisition start_shared_agent.sh
ros2 run aura_data_acquisition start_vehicle.sh A
sleep 2
ros2 run aura_data_acquisition start_vehicle.sh B

READY_TIMEOUT="${AURA_READY_TIMEOUT:-90}"
if ! ROS_DOMAIN_ID="$ROS_DOMAIN_ID" ros2 run aura_data_acquisition check_stack \
  --timeout "$READY_TIMEOUT" --namespaces uav_a uav_b; then
  echo "Stack topic readiness failed. Processes are left running for diagnosis." >&2
  echo "Run: ros2 run aura_data_acquisition diagnose_imu.sh" >&2
  [[ "${AURA_CLEANUP_ON_FAIL:-0}" == "1" ]] && ros2 run aura_data_acquisition stop_stack.sh || true
  exit 10
fi

for ns in uav_a uav_b; do
  ROS_DOMAIN_ID="$ROS_DOMAIN_ID" ros2 run aura_data_acquisition check_sensor_timestamps \
    --namespace "$ns" --duration 3 --min-samples 10
done

echo "AURA_STACK_READY: True"
