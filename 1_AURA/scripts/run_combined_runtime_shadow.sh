#!/usr/bin/env bash

AURA_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$(cd "$AURA_ROOT/../.." && pwd)"
CAMPAIGN_ID="${1:-aura_combined_runtime_shadow_05}"
ARTIFACTS="$AURA_ROOT/artifacts/current"
SCENARIOS="$ARTIFACTS/combined_runtime_scenarios_01"
BAG="$AURA_ROOT/data/shadow/$CAMPAIGN_ID"
RAW="$AURA_ROOT/data/raw/$CAMPAIGN_ID"
REPORT="$ARTIFACTS/reports/detector_${CAMPAIGN_ID#aura_}_report.json"
RUNTIME="$WS_ROOT/install/aura_data_acquisition/lib/aura_data_acquisition/aura_runtime"
A_PID=""
B_PID=""
BAG_PID=""
BAG_CODE=0

stop_bag() {
    if [[ -z "$BAG_PID" ]] || ! kill -0 "$BAG_PID" 2>/dev/null; then
        BAG_PID=""
        return
    fi
    kill -INT "$BAG_PID" 2>/dev/null || true
    for _ in {1..100}; do
        kill -0 "$BAG_PID" 2>/dev/null || break
        sleep 0.1
    done
    if kill -0 "$BAG_PID" 2>/dev/null; then
        kill -TERM "$BAG_PID" 2>/dev/null || true
    fi
    wait "$BAG_PID" 2>/dev/null
    BAG_CODE=$?
    BAG_PID=""
}

stop_processes() {
    stop_bag
    for pid in "$A_PID" "$B_PID"; do
        if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
            kill -TERM "$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        fi
    done
    A_PID=""
    B_PID=""
}
trap stop_processes EXIT INT TERM

if [[ -e "$RAW" || -e "$BAG" ]]; then
    echo "AURA_COMBINED_ABORTED_EXISTING_OUTPUT=$CAMPAIGN_ID"
    exit 0
fi

cd "$WS_ROOT" || exit 0
source /opt/ros/jazzy/setup.bash
source "$WS_ROOT/install/setup.bash"
export ROS_DOMAIN_ID="${AURA_DOMAIN_ID:-${ROS_DOMAIN_ID:-41}}"

"$RUNTIME" --ros-args \
    -p vehicle_namespace:=uav_a \
    -p artifacts_dir:="$ARTIFACTS" \
    -p hover_persistent_hold_max_s:=0.75 \
    </dev/null >/dev/null 2>&1 &
A_PID=$!

"$RUNTIME" --ros-args \
    -p vehicle_namespace:=uav_b \
    -p artifacts_dir:="$ARTIFACTS" \
    -p hover_persistent_hold_max_s:=0.75 \
    </dev/null >/dev/null 2>&1 &
B_PID=$!

ros2 bag record -o "$BAG" --topics \
    /uav_a/aura/detection \
    /uav_b/aura/detection \
    </dev/null >/dev/null 2>&1 &
BAG_PID=$!

sleep 3
if ! kill -0 "$A_PID" 2>/dev/null \
    || ! kill -0 "$B_PID" 2>/dev/null \
    || ! kill -0 "$BAG_PID" 2>/dev/null \
    || [[ ! -d "$BAG" ]]; then
    echo "AURA_COMBINED_RUNTIME_READY=0"
    exit 0
fi
echo "AURA_COMBINED_RUNTIME_READY=1"

time ros2 run aura_data_acquisition aura_collect \
    --profile core \
    --campaign-id "$CAMPAIGN_ID" \
    --stages 05_validation \
    --raw-only \
    --scenario-dir "$SCENARIOS"
COLLECTION_CODE=$?
echo "AURA_COMBINED_COLLECTION_EXIT=$COLLECTION_CODE"

stop_bag
echo "AURA_COMBINED_BAG_EXIT=$BAG_CODE"

stop_processes
trap - EXIT INT TERM

if [[ ! -f "$BAG/metadata.yaml" ]] && compgen -G "$BAG/*.mcap" >/dev/null; then
    ros2 bag reindex -s mcap "$BAG"
fi

if [[ "$COLLECTION_CODE" -eq 0 && -f "$BAG/metadata.yaml" ]]; then
    ros2 run aura_data_acquisition aura_validate_runtime \
        --bag "$BAG" \
        --campaign-root "$RAW" \
        --report "$REPORT" \
        --model-config "$AURA_ROOT/config/model.yaml" \
        --scenario-dir "$SCENARIOS"
    echo "AURA_COMBINED_VALIDATION_EXIT=$?"
else
    echo "AURA_COMBINED_VALIDATION_SKIPPED=1"
fi

exit 0
