#!/usr/bin/env bash
set -u

DOMAIN="${AURA_DOMAIN_ID:-${ROS_DOMAIN_ID:-41}}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
RUNTIME_ROOT="${AURA_RUNTIME_ROOT:-/tmp/aura_data_acquisition/stack}"

echo "=== px4_msgs interface ==="
ros2 interface show px4_msgs/msg/SensorCombined || true

echo
echo "=== Required PX4 server.config systems ==="
server_config="$PX4_DIR/src/modules/simulation/gz_bridge/server.config"
if [[ -f "$server_config" ]]; then
  grep -E \
    'gz-sim-(imu|physics|air-pressure|magnetometer|apply-link-wrench)-system' \
    "$server_config" || true
else
  echo "Missing: $server_config"
fi

echo
echo "=== Package-managed PIDs ==="
find "$RUNTIME_ROOT" -type f -name '*.pid' -print -exec cat {} \; 2>/dev/null || true

echo
echo "=== Processes ==="
pgrep -af 'MicroXRCEAgent|build/px4_sitl_default/bin/px4|gz sim|ros_gz_bridge' || true

for vehicle in A B; do
  pid_file="$RUNTIME_ROOT/$vehicle/px4_group.pid"
  echo
  echo "=== PX4 environment $vehicle ==="
  if [[ -f "$pid_file" ]]; then
    pid="$(cat "$pid_file")"
    if [[ -r "/proc/$pid/environ" ]]; then
      tr '\0' '\n' < "/proc/$pid/environ" | \
        grep -E \
        '^(ROS_DOMAIN_ID|PX4_UXRCE_DDS_PORT|PX4_UXRCE_DDS_NS|GZ_PARTITION|PX4_GZ_WORLD|PX4_GZ_STANDALONE|PX4_SIM_MODEL|PX4_SYS_AUTOSTART|HEADLESS|PX4_PARAM_MAV_SYS_ID|PX4_PARAM_COM_RC_IN_MODE|PX4_PARAM_COM_RCL_EXCEPT|PX4_PARAM_NAV_DLL_ACT|PX4_PARAM_NAV_RCL_ACT)=' \
        || true
      if tr '\0' '\n' < "/proc/$pid/environ" | grep -q '^PX4_GZ_STANDALONE='; then
        echo "FAIL: PX4_GZ_STANDALONE is set. This package requires PX4 to launch Gazebo."
      else
        echo "PX4_GZ_STANDALONE is unset: OK"
      fi
    fi
  fi
done

echo
echo "=== ROS PX4 topics ==="
ROS_DOMAIN_ID="$DOMAIN" ros2 topic list | sort | grep -E '(^/uav_[ab]/fmu/|^/fmu/)' || true

echo
echo "=== Gazebo A topics relevant to IMU/model ==="
GZ_PARTITION=sim_collect_a gz topic -l 2>/dev/null | \
  grep -Ei 'imu|sparrow|clock|world' | head -n 80 || true

echo
echo "=== Gazebo B topics relevant to IMU/model ==="
GZ_PARTITION=sim_collect_b gz topic -l 2>/dev/null | \
  grep -Ei 'imu|sparrow|clock|world' | head -n 80 || true

echo
echo "=== Timestamp A ==="
ROS_DOMAIN_ID="$DOMAIN" \
ros2 run aura_data_acquisition check_sensor_timestamps \
  --namespace uav_a --duration 3 --min-samples 10 || true

echo
echo "=== Timestamp B ==="
ROS_DOMAIN_ID="$DOMAIN" \
ros2 run aura_data_acquisition check_sensor_timestamps \
  --namespace uav_b --duration 3 --min-samples 10 || true
