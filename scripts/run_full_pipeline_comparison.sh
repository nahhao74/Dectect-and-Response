#!/usr/bin/env bash
set -e

MODULE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$(cd "$MODULE_ROOT/.." && pwd)"
CONFIG="${PIPELINE_CONFIG:-$MODULE_ROOT/config/pipeline_runtime.yaml}"
VISUAL_ONLY=0
NO_RVIZ=-1
MOVING_ONLY=0
GAZEBO_GUI=-1
RESPONSE_PLOT=-1
while [[ "${1:-}" == --* ]]; do
  case "$1" in
    --visual-only) VISUAL_ONLY=1 ;;
    --no-rviz) NO_RVIZ=1 ;;
    --rviz) NO_RVIZ=0 ;;
    --moving-only) MOVING_ONLY=1 ;;
    --gazebo) GAZEBO_GUI=1 ;;
    --no-gazebo) GAZEBO_GUI=0 ;;
    --plot) RESPONSE_PLOT=1 ;;
    --no-plot) RESPONSE_PLOT=0 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done
PREFIX="${1:-full_pipeline_compare_$(date +%Y%m%d_%H%M%S)}"
RAW_ROOT="$MODULE_ROOT/1_AURA/data/raw"
REPORT="$MODULE_ROOT/3_AEGIS/artifacts/current/reports/${PREFIX}_comparison_report.json"
PLOT="$MODULE_ROOT/3_AEGIS/artifacts/current/reports/${PREFIX}_response.html"
PAIRED_PLOTS="$MODULE_ROOT/3_AEGIS/artifacts/current/reports/${PREFIX}_paired_response_plots"
HOVER_SCENARIOS="$MODULE_ROOT/1_AURA/scenarios"

source /opt/ros/jazzy/setup.bash
eval "$(python3 "$MODULE_ROOT/scripts/pipeline_config.py" "$CONFIG")"
MOVING_SCENARIOS="${PIPELINE_COMPARE_MOVING_SCENARIOS:-$PIPELINE_SCENARIO_DIR}"
(( GAZEBO_GUI < 0 )) && GAZEBO_GUI="$PIPELINE_GAZEBO_GUI"
(( RESPONSE_PLOT < 0 )) && RESPONSE_PLOT="$PIPELINE_LIVE_PLOT"
(( NO_RVIZ < 0 )) && NO_RVIZ=$((1 - PIPELINE_RVIZ))

cd "$WS_ROOT"
colcon build --symlink-install --packages-select \
  aura_data_acquisition wise_observer aegis_control
source install/setup.bash

MOVING_SCENARIO_SHA256="$(
  find "$MOVING_SCENARIOS" -type f -name '*.yaml' -print0 |
    sort -z | xargs -0 sha256sum | sha256sum | cut -d' ' -f1
)"
echo "PIPELINE_MOVING_SCENARIO_SHA256=$MOVING_SCENARIO_SHA256"

AURA_EXE="$(ros2 pkg prefix aura_data_acquisition)/lib/aura_data_acquisition/aura_runtime"
WISE_EXE="$(ros2 pkg prefix wise_observer)/lib/wise_observer/wise_shadow"
AEGIS_EXE="$(ros2 pkg prefix aegis_control)/lib/aegis_control/aegis_shadow"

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

stop_group() {
  local pid="${1:-}"
  [[ -n "$pid" ]] || return 0
  kill -0 "$pid" 2>/dev/null || return 0
  kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  for _ in $(seq 1 50); do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.1
  done
  kill -0 "$pid" 2>/dev/null && kill -KILL -- "-$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}

run_case() (
  set -e
  local mode="$1" active="$2" campaign="$3" stage="$4" scenarios="$5"
  local collect_pid="" gui_pid="" plot_pid="" runtime_pids=() plot_options=() observer_topic observer

  cleanup_case() {
    [[ -z "$collect_pid" ]] || stop_group "$collect_pid"
    for pid in "${runtime_pids[@]}"; do stop_group "$pid"; done
    stop_group "$gui_pid"
    stop_group "$plot_pid"
    "$MODULE_ROOT/scripts/stop_pipeline.sh" >/dev/null 2>&1 || true
  }
  trap cleanup_case EXIT INT TERM

  "$MODULE_ROOT/scripts/stop_pipeline.sh"
  [[ ! -e "$RAW_ROOT/$campaign" ]] || {
    echo "IMMUTABLE_CAMPAIGN_EXISTS=$RAW_ROOT/$campaign" >&2
    exit 2
  }

  export PIPELINE_MODE="$mode"
  export AEGIS_ACTIVE="$active"
  if [[ "$mode" == HOVER ]]; then
    export AURA_WIND_FORCE_N="${PIPELINE_COMPARE_HOVER_FORCE_N:-${AURA_WIND_FORCE_N:-1.5}}"
    export WISE_OBSERVER="$WISE_HOVER_OBSERVER"
    export WISE_HGDO_EPSILON="$WISE_HOVER_HGDO_EPSILON"
    export WISE_UIO_BANDWIDTH_RAD_S="$WISE_HOVER_UIO_BANDWIDTH_RAD_S"
  else
    export AEGIS_MOVING_BINARY_CONFIDENCE="${PIPELINE_COMPARE_MOVING_BINARY_CONFIDENCE:-$AEGIS_MOVING_BINARY_CONFIDENCE}"
    export WISE_OBSERVER="$WISE_MOVING_OBSERVER"
    export WISE_HGDO_EPSILON="$WISE_MOVING_HGDO_EPSILON"
    export WISE_UIO_BANDWIDTH_RAD_S="$WISE_MOVING_UIO_BANDWIDTH_RAD_S"
  fi
  observer="$WISE_OBSERVER"
  observer_topic="${observer,,}"

  echo "PIPELINE_CASE_START=$campaign mode=$mode active=$active"
  ros2 run aura_data_acquisition aura_collect \
    --config "$AURA_COLLECTION_CONFIG" \
    --profile "$PIPELINE_PROFILE" --campaign-id "$campaign" --stages "$stage" \
    --raw-only --scenario-dir "$scenarios" &
  collect_pid=$!

  if (( GAZEBO_GUI || RESPONSE_PLOT )); then
    wait_stream /uav_a/fmu/out/vehicle_local_position
  fi

  if (( GAZEBO_GUI )); then
    if [[ -n "${DISPLAY:-}" ]]; then
      GUI_LD_LIBRARY_PATH="$(
        printf '%s' "${LD_LIBRARY_PATH:-}" | tr ':' '\n' |
          sed '\|^/snap/|d' | paste -sd: -
      )"
      setsid env -u LD_PRELOAD -u GTK_PATH -u QT_PLUGIN_PATH \
        -u QT_QPA_PLATFORM_PLUGIN_PATH GZ_PARTITION=sim_collect_a \
        LD_LIBRARY_PATH="$GUI_LD_LIBRARY_PATH" gz sim -g \
        </dev/null >/dev/null 2>&1 &
      gui_pid="$!"
      echo "PIPELINE_GAZEBO_GUI=$campaign"
    else
      echo "PIPELINE_GAZEBO_GUI_SKIPPED=no_DISPLAY"
    fi
  fi

  if (( RESPONSE_PLOT )); then
    if [[ -z "${DISPLAY:-}" ]]; then
      echo "PIPELINE_RUNTIME_PLOT_SKIPPED=no_DISPLAY"
    else
      plot_options=(
        --campaign "$RAW_ROOT/$campaign"
        --condition "$([[ "$active" == 1 ]] && echo PIPELINE || echo BASELINE)"
        --parameters "fast_gain=$AEGIS_MOVING_FAST_GAIN gain=$AEGIS_MOVING_GAIN duration=$AEGIS_MOVING_FAST_DURATION_S Kp=$AEGIS_MOVING_VELOCITY_FEEDBACK_GAIN_S_INV Ki=$AEGIS_MOVING_VELOCITY_INTEGRAL_GAIN_S2_INV Kd=$AEGIS_MOVING_VELOCITY_DERIVATIVE_GAIN max=$AEGIS_MAX_COMPENSATION_M_S2"
      )
      if [[ "$active" == 1 ]]; then
        plot_options+=(
          --baseline "$RAW_ROOT/${campaign%_pipeline}_baseline"
        )
      fi
      PLOT_LD_LIBRARY_PATH="$(
        printf '%s' "${LD_LIBRARY_PATH:-}" | tr ':' '\n' |
          sed '\|^/snap/|d' | paste -sd: -
      )"
      setsid env -u LD_PRELOAD -u GTK_PATH -u QT_PLUGIN_PATH \
        -u QT_QPA_PLATFORM_PLUGIN_PATH \
        LD_LIBRARY_PATH="$PLOT_LD_LIBRARY_PATH" \
        python3 "$MODULE_ROOT/3_AEGIS/aegis/live_response_plot.py" \
        "${plot_options[@]}" \
        </dev/null >"/tmp/${campaign}_live_plot.log" 2>&1 &
      plot_pid="$!"
      echo "PIPELINE_RUNTIME_PLOT=$campaign body_flu_force_and_velocity"
      echo "PIPELINE_RUNTIME_PLOT_LOG=/tmp/${campaign}_live_plot.log"
    fi
  fi

  if [[ "$active" == 1 ]]; then
    wait_stream /uav_a/fmu/out/vehicle_local_position
    wait_stream /uav_b/fmu/out/vehicle_local_position

    for vehicle in uav_a uav_b; do
      setsid "$AURA_EXE" --ros-args \
        -p vehicle_namespace:="$vehicle" \
        -p artifacts_dir:="$AURA_ARTIFACTS_DIR" \
        -p hover_persistent_hold_max_s:="$AURA_HOVER_PERSISTENT_HOLD_MAX_S" \
        </dev/null >/dev/null 2>&1 &
      runtime_pids+=("$!")
    done
    wait_stream /uav_a/aura/detection
    wait_stream /uav_b/aura/detection

    for vehicle in uav_a uav_b; do
      setsid "$WISE_EXE" --ros-args \
        -p vehicle_namespace:="$vehicle" -p mode:="$mode" \
        </dev/null >/dev/null 2>&1 &
      runtime_pids+=("$!")
    done
    wait_stream "/uav_a/wise/$observer_topic/disturbance_ned"
    wait_stream "/uav_b/wise/$observer_topic/disturbance_ned"

    for vehicle in uav_a uav_b; do
      setsid "$AEGIS_EXE" --ros-args \
        -p vehicle_namespace:="$vehicle" -p mode:="$mode" \
        -p preferred_observer:="$observer" \
        </dev/null >/dev/null 2>&1 &
      runtime_pids+=("$!")
    done
    wait_stream /uav_a/aegis/compensation_shadow_ned
    wait_stream /uav_b/aegis/compensation_shadow_ned
  fi

  if wait "$collect_pid"; then
    collect_code=0
  else
    collect_code=$?
  fi
  collect_pid=""
  echo "PIPELINE_CASE_EXIT=$collect_code campaign=$campaign"
  (( collect_code == 0 ))
)

HOVER_BASELINE="${PREFIX}_hover_baseline"
HOVER_PIPELINE="${PREFIX}_hover_pipeline"
MOVING_BASELINE="${PREFIX}_moving_baseline"
MOVING_PIPELINE="${PREFIX}_moving_pipeline"
if (( MOVING_ONLY )); then
  REFERENCE_PREFIX="${PIPELINE_COMPARE_REFERENCE_PREFIX:-$PIPELINE_HOVER_REFERENCE_PREFIX}"
  HOVER_BASELINE="${REFERENCE_PREFIX}_hover_baseline"
  HOVER_PIPELINE="${REFERENCE_PREFIX}_hover_pipeline"
fi

if (( ! VISUAL_ONLY )); then
  if (( ! MOVING_ONLY )); then
    run_case HOVER 0 "$HOVER_BASELINE" 03_hover_wind "$HOVER_SCENARIOS"
    run_case HOVER 1 "$HOVER_PIPELINE" 03_hover_wind "$HOVER_SCENARIOS"
  fi
  run_case MOVING 0 "$MOVING_BASELINE" "$PIPELINE_STAGE" "$MOVING_SCENARIOS"
  [[ "$(
    find "$MOVING_SCENARIOS" -type f -name '*.yaml' -print0 |
      sort -z | xargs -0 sha256sum | sha256sum | cut -d' ' -f1
  )" == "$MOVING_SCENARIO_SHA256" ]] || {
    echo "MOVING_SCENARIOS_CHANGED_BETWEEN_PAIR=1" >&2
    exit 2
  }
  run_case MOVING 1 "$MOVING_PIPELINE" "$PIPELINE_STAGE" "$MOVING_SCENARIOS"
fi

for campaign in "$HOVER_BASELINE" "$HOVER_PIPELINE" \
                "$MOVING_BASELINE" "$MOVING_PIPELINE"; do
  [[ -d "$RAW_ROOT/$campaign" ]] || {
    echo "MISSING_COMPARISON_CAMPAIGN=$RAW_ROOT/$campaign" >&2
    exit 2
  }
done

"$MODULE_ROOT/scripts/stop_pipeline.sh"
python3 -u "$MODULE_ROOT/3_AEGIS/aegis/comparison_visualizer.py" \
  --hover-baseline "$RAW_ROOT/$HOVER_BASELINE" \
  --hover-pipeline "$RAW_ROOT/$HOVER_PIPELINE" \
  --moving-baseline "$RAW_ROOT/$MOVING_BASELINE" \
  --moving-pipeline "$RAW_ROOT/$MOVING_PIPELINE" \
  --report "$REPORT" --report-only

echo "PIPELINE_COMPARISON_COMPLETE=$PREFIX"

if (( RESPONSE_PLOT )); then
  python3 "$MODULE_ROOT/3_AEGIS/aegis/response_plot.py" \
    --baseline "$RAW_ROOT/$MOVING_BASELINE" \
    --pipeline "$RAW_ROOT/$MOVING_PIPELINE" \
    --report "$REPORT" --output "$PLOT"
  python3 "$MODULE_ROOT/3_AEGIS/aegis/paired_response_plots.py" \
    --baseline "$RAW_ROOT/$MOVING_BASELINE" \
    --pipeline "$RAW_ROOT/$MOVING_PIPELINE" \
    --report "$REPORT" --output-dir "$PAIRED_PLOTS" \
    --parameters "fast_gain=$AEGIS_MOVING_FAST_GAIN gain=$AEGIS_MOVING_GAIN duration=$AEGIS_MOVING_FAST_DURATION_S Kp=$AEGIS_MOVING_VELOCITY_FEEDBACK_GAIN_S_INV Ki=$AEGIS_MOVING_VELOCITY_INTEGRAL_GAIN_S2_INV Kd=$AEGIS_MOVING_VELOCITY_DERIVATIVE_GAIN max=$AEGIS_MAX_COMPENSATION_M_S2"
  if [[ -n "${DISPLAY:-}" ]]; then
    setsid xdg-open "$PLOT" </dev/null >/dev/null 2>&1 &
    setsid xdg-open "$PAIRED_PLOTS" </dev/null >/dev/null 2>&1 &
  fi
fi

(( NO_RVIZ )) && exit 0

python3 -u "$MODULE_ROOT/3_AEGIS/aegis/comparison_visualizer.py" \
  --hover-baseline "$RAW_ROOT/$HOVER_BASELINE" \
  --hover-pipeline "$RAW_ROOT/$HOVER_PIPELINE" \
  --moving-baseline "$RAW_ROOT/$MOVING_BASELINE" \
  --moving-pipeline "$RAW_ROOT/$MOVING_PIPELINE" &
VISUALIZER_PID=$!
trap 'kill "$VISUALIZER_PID" 2>/dev/null || true' EXIT INT TERM

echo "RVIZ_COLOR_KEY=baseline:red pipeline:green reference:yellow wind:orange"
RVIZ_LD_LIBRARY_PATH="$(
  printf '%s' "${LD_LIBRARY_PATH:-}" | tr ':' '\n' |
    sed '\|^/snap/|d' | paste -sd: -
)"
env -u LD_PRELOAD -u GTK_PATH -u QT_PLUGIN_PATH \
  -u QT_QPA_PLATFORM_PLUGIN_PATH \
  LD_LIBRARY_PATH="$RVIZ_LD_LIBRARY_PATH" \
  /opt/ros/jazzy/bin/rviz2 \
  -d "$MODULE_ROOT/3_AEGIS/config/pipeline_comparison.rviz"
