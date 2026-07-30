#!/usr/bin/env bash
set -eo pipefail

MODULE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$(cd "$MODULE_ROOT/.." && pwd)"
CONFIG="${PIPELINE_CONFIG:-$MODULE_ROOT/config/pipeline_runtime.yaml}"
GAZEBO_GUI=-1
while [[ "${1:-}" == --* ]]; do
  case "$1" in
    --gazebo) GAZEBO_GUI=1 ;;
    --no-gazebo) GAZEBO_GUI=0 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done
CAMPAIGN="${1:-hover_capability_10n_$(date +%Y%m%d_%H%M%S)}"
[[ "$CAMPAIGN" =~ ^[A-Za-z0-9._-]+$ ]] || {
  echo "Campaign name may contain only letters, numbers, dot, underscore, and dash" >&2
  exit 2
}
CAMPAIGN_ROOT="$MODULE_ROOT/1_AURA/data/raw/$CAMPAIGN"
REPORT="$MODULE_ROOT/1_AURA/artifacts/current/reports/${CAMPAIGN}_capability_report.json"
SCENARIO_DIR="$(mktemp -d /tmp/aura_hover_capability.XXXXXX)"
collect_pid=""
gui_pid=""

cleanup() {
  if [[ -n "$collect_pid" ]]; then
    kill -TERM "$collect_pid" 2>/dev/null || true
    wait "$collect_pid" 2>/dev/null || true
    "$MODULE_ROOT/scripts/stop_pipeline.sh" >/dev/null 2>&1 || true
  fi
  [[ -z "$gui_pid" ]] || kill -TERM -- "-$gui_pid" 2>/dev/null || true
  rm -rf -- "$SCENARIO_DIR"
}
trap cleanup EXIT INT TERM

source /opt/ros/jazzy/setup.bash
eval "$(python3 "$MODULE_ROOT/scripts/pipeline_config.py" "$CONFIG")"
(( GAZEBO_GUI < 0 )) && GAZEBO_GUI="$PIPELINE_GAZEBO_GUI"
read -r -a directions <<< "$PIPELINE_CAPABILITY_DIRECTIONS_DEG"
unset AURA_WIND_FORCE_N AURA_WIND_DIRECTION_DEG
export AEGIS_ACTIVE=0 PIPELINE_MODE=HOVER
export AURA_MPC_TILTMAX_AIR_DEG="$PIPELINE_CAPABILITY_PX4_TILT_LIMIT_DEG"

cd "$WS_ROOT"
colcon build --symlink-install --packages-select aura_data_acquisition
source install/setup.bash

ros2 run aura_data_acquisition aura_build_scenarios \
  --hover-capability --output-dir "$SCENARIO_DIR" \
  --maximum-force-n "$PIPELINE_CAPABILITY_MAXIMUM_FORCE_N" \
  --rise-seconds "$PIPELINE_CAPABILITY_RISE_SECONDS" \
  --directions-deg "${directions[@]}" \
  --position-error-threshold-m "$PIPELINE_CAPABILITY_POSITION_ERROR_THRESHOLD_M" \
  --motor-headroom-threshold "$PIPELINE_CAPABILITY_MOTOR_HEADROOM_THRESHOLD" \
  --soft-abort-tilt-deg "$PIPELINE_CAPABILITY_SOFT_ABORT_TILT_DEG"

echo "CAPABILITY_TEST_START=$CAMPAIGN max_force=${PIPELINE_CAPABILITY_MAXIMUM_FORCE_N}N"
ros2 run aura_data_acquisition aura_collect \
  --config "$AURA_COLLECTION_CONFIG" --scenario-dir "$SCENARIO_DIR" \
  --profile full --campaign-id "$CAMPAIGN" --stages 05_validation --raw-only &
collect_pid=$!

if (( GAZEBO_GUI )) && [[ -n "${DISPLAY:-}" ]]; then
  deadline=$((SECONDS + 180))
  while (( SECONDS < deadline )); do
    ros2 topic list 2>/dev/null | grep -Fxq "/uav_a/fmu/out/vehicle_local_position" && break
    sleep 1
  done
  if (( SECONDS < deadline )); then
    setsid env -u LD_PRELOAD -u GTK_PATH -u QT_PLUGIN_PATH \
      -u QT_QPA_PLATFORM_PLUGIN_PATH GZ_PARTITION=sim_collect_a gz sim -g \
      </dev/null >/tmp/${CAMPAIGN}_gazebo.log 2>&1 &
    gui_pid=$!
    echo "CAPABILITY_GAZEBO_GUI=$CAMPAIGN vehicle=A"
  else
    echo "CAPABILITY_GAZEBO_GUI_SKIPPED=topic_timeout" >&2
  fi
fi

if wait "$collect_pid"; then
  collect_code=0
else
  collect_code=$?
fi
collect_pid=""

if find "$CAMPAIGN_ROOT" -name '*.trials.csv' -type f -print -quit 2>/dev/null | grep -q .; then
  python3 "$MODULE_ROOT/scripts/hover_capability_report.py" \
    "$CAMPAIGN_ROOT" --output "$REPORT"
fi
echo "CAPABILITY_TEST_EXIT=$collect_code campaign=$CAMPAIGN"
exit "$collect_code"
