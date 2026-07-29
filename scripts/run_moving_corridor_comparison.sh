#!/usr/bin/env bash
set -e

MODULE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$(cd "$MODULE_ROOT/.." && pwd)"
CONFIG="${PIPELINE_CONFIG:-$MODULE_ROOT/config/pipeline_runtime.yaml}"
PREFIX="${1:-moving_corridor_$(date +%Y%m%d_%H%M%S)}"
SEED="${2:-27072026}"
AXIS="${3:-cross}"
ROOT="$MODULE_ROOT/3_AEGIS/data/corridor"
BASELINE="$ROOT/${PREFIX}_baseline"
PIPELINE="$ROOT/${PREFIX}_pipeline"
SCENARIO="$MODULE_ROOT/3_AEGIS/artifacts/current/${PREFIX}_scenario.yaml"
REPORT="$MODULE_ROOT/3_AEGIS/artifacts/current/reports/${PREFIX}_report.json"
WALL_SDF="$MODULE_ROOT/3_AEGIS/config/moving_corridor_walls.sdf"
TEMPLATE="$MODULE_ROOT/1_AURA/scenarios/scenarios_aura_validation.yaml"
VISUAL="${PIPELINE_CORRIDOR_VISUAL:-1}"

source /opt/ros/jazzy/setup.bash
eval "$(python3 "$MODULE_ROOT/scripts/pipeline_config.py" "$CONFIG")"
export AEGIS_MOVING_GAIN="${PIPELINE_AEGIS_MOVING_GAIN:-$AEGIS_MOVING_GAIN}"
echo "CORRIDOR_AEGIS_MOVING_GAIN=$AEGIS_MOVING_GAIN"
PX4_DIR="${PX4_DIR:-/home/nahhao74/PX4-Autopilot}"
cd "$WS_ROOT"
colcon build --symlink-install --packages-select \
  aura_data_acquisition wise_observer aegis_control
source install/setup.bash

python3 "$MODULE_ROOT/3_AEGIS/aegis/corridor_test.py" generate \
  --template "$TEMPLATE" --output "$SCENARIO" --seed "$SEED" --axis "$AXIS"
echo "CORRIDOR_SEED=$SEED CORRIDOR_WIND_AXIS=$AXIS"

AURA_EXE="$(ros2 pkg prefix aura_data_acquisition)/lib/aura_data_acquisition/aura_runtime"
WISE_EXE="$(ros2 pkg prefix wise_observer)/lib/wise_observer/wise_shadow"
AEGIS_EXE="$(ros2 pkg prefix aegis_control)/lib/aegis_control/aegis_shadow"

stop_group() {
  local pid="${1:-}"
  [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null || return 0
  kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  for _ in $(seq 1 50); do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.1
  done
  kill -0 "$pid" 2>/dev/null && kill -KILL -- "-$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}

wait_stream() {
  local topic="$1" deadline=$((SECONDS + 120))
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

spawn_walls() {
  local service="/world/sim_world_a/create" deadline=$((SECONDS + 60))
  while (( SECONDS < deadline )); do
    if env GZ_PARTITION=sim_collect_a gz service -l 2>/dev/null | grep -Fxq "$service"; then
      env GZ_PARTITION=sim_collect_a gz service -s "$service" \
        --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
        --timeout 5000 --req "sdf_filename: \"$WALL_SDF\"" | grep -q 'data: true'
      echo "CORRIDOR_WALLS_READY=1"
      return 0
    fi
    sleep 1
  done
  echo "CORRIDOR_WALLS_READY=0" >&2
  return 1
}

run_case() (
  set -e
  local active="$1" output="$2" label="$3" collector_pid="" gui_pid=""
  local pids=()
  cleanup() {
    stop_group "$collector_pid"
    for pid in "${pids[@]}"; do stop_group "$pid"; done
    stop_group "$gui_pid"
    "$MODULE_ROOT/scripts/stop_pipeline.sh" >/dev/null 2>&1 || true
    ros2 run aura_data_acquisition stop_stack.sh >/dev/null 2>&1 || true
  }
  trap cleanup EXIT INT TERM

  "$MODULE_ROOT/scripts/stop_pipeline.sh"
  ros2 run aura_data_acquisition stop_stack.sh >/dev/null 2>&1 || true
  [[ ! -e "$output" ]] || { echo "CORRIDOR_OUTPUT_EXISTS=$output" >&2; exit 2; }
  mkdir -p "$output"

  export PIPELINE_MODE=MOVING AEGIS_ACTIVE="$active"
  export WISE_OBSERVER="$WISE_MOVING_OBSERVER"
  export WISE_HGDO_EPSILON="$WISE_MOVING_HGDO_EPSILON"
  export WISE_UIO_BANDWIDTH_RAD_S="$WISE_MOVING_UIO_BANDWIDTH_RAD_S"
  export AURA_SESSION_ID="$PREFIX-$label"
  export AURA_FLIGHT_ID="$PREFIX-$label-A"

  ros2 run aura_data_acquisition prepare_worlds --px4-dir "$PX4_DIR" >/dev/null
  ros2 run aura_data_acquisition start_shared_agent.sh
  ros2 run aura_data_acquisition start_vehicle.sh A
  ros2 run aura_data_acquisition check_stack --timeout 90 --namespaces uav_a
  spawn_walls

  if [[ "$VISUAL" == 1 && -n "${DISPLAY:-}" ]]; then
    GUI_LD_LIBRARY_PATH="$(printf '%s' "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | sed '\|^/snap/|d' | paste -sd: -)"
    setsid env -u LD_PRELOAD -u GTK_PATH -u QT_PLUGIN_PATH \
      -u QT_QPA_PLATFORM_PLUGIN_PATH GZ_PARTITION=sim_collect_a \
      LD_LIBRARY_PATH="$GUI_LD_LIBRARY_PATH" gz sim -g \
      </dev/null >/dev/null 2>&1 &
    gui_pid="$!"
    echo "CORRIDOR_GAZEBO_GUI=$label"
  fi

  if [[ "$active" == 1 ]]; then
    echo "CORRIDOR_PIPELINE_INITIALIZING=1"
    setsid "$AURA_EXE" --ros-args -p vehicle_namespace:=uav_a \
      -p artifacts_dir:="$AURA_ARTIFACTS_DIR" </dev/null >/dev/null 2>&1 &
    pids+=("$!")
    setsid "$WISE_EXE" --ros-args -p vehicle_namespace:=uav_a -p mode:=MOVING \
      </dev/null >/dev/null 2>&1 & pids+=("$!")
    setsid "$AEGIS_EXE" --ros-args -p vehicle_namespace:=uav_a -p mode:=MOVING \
      -p preferred_observer:=UIO </dev/null >/dev/null 2>&1 & pids+=("$!")
    wait_stream /uav_a/aura/detection
    wait_stream /uav_a/wise/diagnostics
    wait_stream /uav_a/aegis/compensation_shadow_ned
    setsid ros2 bag record -o "$output/runtime_bag" --topics \
      /uav_a/aura/detection \
      /uav_a/wise/uio/disturbance_ned /uav_a/wise/diagnostics \
      /uav_a/aegis/compensation_shadow_ned /uav_a/aegis/diagnostics \
      /uav_a/fmu/in/trajectory_setpoint \
      </dev/null >/dev/null 2>&1 & pids+=("$!")
    echo "CORRIDOR_PIPELINE_READY=1"
  fi

  echo "CORRIDOR_TAKEOFF_STARTING=$label"
  echo "CORRIDOR_CASE_START=$label pipeline=$active"
  ros2 run aura_data_acquisition collect_vehicle \
    --vehicle A --namespace uav_a --target-system 1 --px4-instance 0 \
    --uxrce-dds-key 1 --mav-sys-id 1 --gz-partition sim_collect_a \
    --world-name sim_world_a --entity-name sparrow_6cam_0 \
    --split validation --scenario-file "$SCENARIO" --output-dir "$output" \
    --operating-radius-m 20 --resume 0 &
  collector_pid="$!"
  if [[ "$active" == 1 ]]; then
    wait_stream /uav_a/wise/uio/disturbance_ned
    echo "CORRIDOR_MOVING_OBSERVER_READY=1"
  fi
  if wait "$collector_pid"; then code=0; else code=$?; fi
  collector_pid=""
  echo "CORRIDOR_CASE_EXIT=$code label=$label"
  (( code == 0 ))
)

run_case 0 "$BASELINE" baseline
run_case 1 "$PIPELINE" pipeline

python3 "$MODULE_ROOT/3_AEGIS/aegis/corridor_test.py" analyze \
  --baseline "$BASELINE" --pipeline "$PIPELINE" --report "$REPORT" --axis "$AXIS"
