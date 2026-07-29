#!/usr/bin/env bash
set -e

MODULE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$(cd "$MODULE_ROOT/.." && pwd)"
CONFIG="${PIPELINE_CONFIG:-$MODULE_ROOT/config/pipeline_runtime.yaml}"
CAMPAIGN="${1:-hover_compensation_diagnostic_$(date +%Y%m%d_%H%M%S)}"
AEGIS_ACTIVE="${2:-1}"
if [[ "$AEGIS_ACTIVE" != "0" && "$AEGIS_ACTIVE" != "1" ]]; then
  echo "Usage: $0 [campaign_id] [0|1]" >&2
  exit 2
fi
RAW="$MODULE_ROOT/1_AURA/data/raw/$CAMPAIGN"
BAG="$MODULE_ROOT/3_AEGIS/data/diagnostic/$CAMPAIGN"
REPORT="$MODULE_ROOT/3_AEGIS/artifacts/current/reports/${CAMPAIGN}_runtime_report.json"

source /opt/ros/jazzy/setup.bash
eval "$(python3 "$MODULE_ROOT/scripts/pipeline_config.py" "$CONFIG")"
source "$WS_ROOT/install/setup.bash"
cd "$WS_ROOT"
colcon build --symlink-install --packages-select aegis_control
source install/setup.bash

export PIPELINE_MODE=HOVER
export AEGIS_ACTIVE
export WISE_OBSERVER="$WISE_HOVER_OBSERVER"
export WISE_HGDO_EPSILON="$WISE_HOVER_HGDO_EPSILON"
export WISE_UIO_BANDWIDTH_RAD_S="$WISE_HOVER_UIO_BANDWIDTH_RAD_S"

AURA_EXE="$(ros2 pkg prefix aura_data_acquisition)/lib/aura_data_acquisition/aura_runtime"
WISE_EXE="$(ros2 pkg prefix wise_observer)/lib/wise_observer/wise_shadow"
AEGIS_EXE="$(ros2 pkg prefix aegis_control)/lib/aegis_control/aegis_shadow"
PIDS=()
COLLECT_PID=""
BAG_PID=""

stop_pid() {
  local pid="${1:-}" signal="${2:-TERM}"
  [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null || return 0
  kill -"$signal" -- "-$pid" 2>/dev/null || kill -"$signal" "$pid" 2>/dev/null || true
}

cleanup() {
  stop_pid "$BAG_PID" INT
  for _ in $(seq 1 100); do
    [[ -n "$BAG_PID" ]] && kill -0 "$BAG_PID" 2>/dev/null || break
    sleep 0.1
  done
  stop_pid "$BAG_PID" TERM
  [[ -z "$BAG_PID" ]] || wait "$BAG_PID" 2>/dev/null || true
  for pid in "${PIDS[@]}"; do stop_pid "$pid" TERM; done
  [[ -z "$COLLECT_PID" ]] || stop_pid "$COLLECT_PID" TERM
  "$MODULE_ROOT/scripts/stop_pipeline.sh" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

wait_stream() {
  local topic="$1" deadline=$((SECONDS + 180))
  while (( SECONDS < deadline )); do
    if ros2 topic list 2>/dev/null | grep -Fxq "$topic" &&
       timeout 4 ros2 topic echo "$topic" --once >/dev/null 2>&1; then
      echo "READY_TOPIC=$topic"
      return 0
    fi
    sleep 1
  done
  echo "MISSING_TOPIC=$topic" >&2
  return 1
}

"$MODULE_ROOT/scripts/stop_pipeline.sh"
[[ ! -e "$RAW" && ! -e "$BAG" ]] || {
  echo "DIAGNOSTIC_OUTPUT_EXISTS=$CAMPAIGN" >&2
  exit 2
}
mkdir -p "$(dirname "$BAG")" "$(dirname "$REPORT")"

ros2 run aura_data_acquisition aura_collect \
  --profile smoke --campaign-id "$CAMPAIGN" --stages 03_hover_wind \
  --raw-only --scenario-dir "$MODULE_ROOT/1_AURA/scenarios" &
COLLECT_PID=$!
wait_stream /uav_a/fmu/out/vehicle_local_position
wait_stream /uav_b/fmu/out/vehicle_local_position

for vehicle in uav_a uav_b; do
  setsid "$AURA_EXE" --ros-args \
    -p vehicle_namespace:="$vehicle" \
    -p artifacts_dir:="$AURA_ARTIFACTS_DIR" \
    -p hover_persistent_hold_max_s:="$AURA_HOVER_PERSISTENT_HOLD_MAX_S" \
    </dev/null >/dev/null 2>&1 &
  PIDS+=("$!")
done
wait_stream /uav_a/aura/detection
wait_stream /uav_b/aura/detection

for vehicle in uav_a uav_b; do
  setsid "$WISE_EXE" --ros-args \
    -p vehicle_namespace:="$vehicle" -p mode:=HOVER \
    </dev/null >/dev/null 2>&1 &
  PIDS+=("$!")
done
wait_stream /uav_a/wise/hgdo/disturbance_ned
wait_stream /uav_b/wise/hgdo/disturbance_ned

for vehicle in uav_a uav_b; do
  setsid "$AEGIS_EXE" --ros-args \
    -p vehicle_namespace:="$vehicle" -p mode:=HOVER \
    -p preferred_observer:=HGDO \
    </dev/null >/dev/null 2>&1 &
  PIDS+=("$!")
done
wait_stream /uav_a/aegis/compensation_shadow_ned
wait_stream /uav_b/aegis/compensation_shadow_ned

ros2 bag record -o "$BAG" --topics \
  /uav_a/aura/detection /uav_b/aura/detection \
  /uav_a/wise/hgdo/disturbance_ned /uav_b/wise/hgdo/disturbance_ned \
  /uav_a/wise/diagnostics /uav_b/wise/diagnostics \
  /uav_a/aegis/compensation_shadow_ned /uav_b/aegis/compensation_shadow_ned \
  /uav_a/aegis/diagnostics /uav_b/aegis/diagnostics \
  /uav_a/fmu/in/trajectory_setpoint /uav_b/fmu/in/trajectory_setpoint \
  /uav_a/fmu/out/vehicle_local_position /uav_b/fmu/out/vehicle_local_position \
  </dev/null >/dev/null 2>&1 &
BAG_PID=$!
sleep 2

if wait "$COLLECT_PID"; then COLLECTION_CODE=0; else COLLECTION_CODE=$?; fi
COLLECT_PID=""
echo "HOVER_DIAGNOSTIC_COLLECTION_EXIT=$COLLECTION_CODE"
(( COLLECTION_CODE == 0 ))

stop_pid "$BAG_PID" INT
for _ in $(seq 1 100); do
  kill -0 "$BAG_PID" 2>/dev/null || break
  sleep 0.1
done
stop_pid "$BAG_PID" TERM
wait "$BAG_PID" 2>/dev/null || true
BAG_PID=""

[[ -f "$BAG/metadata.yaml" ]] || ros2 bag reindex -s mcap "$BAG"
ros2 run aegis_control aegis_validate_shadow \
  --bag "$BAG" --report "$REPORT" --mode HOVER --closed-loop

echo "HOVER_DIAGNOSTIC_PASS=$CAMPAIGN"
echo "HOVER_DIAGNOSTIC_AEGIS_ACTIVE=$AEGIS_ACTIVE"
echo "HOVER_DIAGNOSTIC_RAW=$RAW"
echo "HOVER_DIAGNOSTIC_BAG=$BAG"
echo "HOVER_DIAGNOSTIC_REPORT=$REPORT"
