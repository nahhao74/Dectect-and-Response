#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 A|B" >&2
  exit 2
fi

VEHICLE="${1^^}"
DOMAIN="${AURA_DOMAIN_ID:-${ROS_DOMAIN_ID:-41}}"
PORT="${AURA_AGENT_PORT:-8888}"
AGENT_IP="${AURA_AGENT_IP:-127.0.0.1}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PX4_BIN="${PX4_BIN:-$PX4_DIR/build/px4_sitl_default/bin/px4}"
MODEL_NAME="${AURA_MODEL_NAME:-sparrow_6cam}"
PX4_MODEL="${PX4_MODEL:-gz_sparrow_6cam}"
PX4_AUTOSTART="${PX4_AUTOSTART:-4013}"
GZ_IP="${GZ_IP:-127.0.0.1}"
SIM_SPEED="${PX4_SIM_SPEED_FACTOR:-1.0}"
COM_RC_IN_MODE="${AURA_COM_RC_IN_MODE:-4}"
COM_RCL_EXCEPT="${AURA_COM_RCL_EXCEPT:-4}"
NAV_DLL_ACT="${AURA_NAV_DLL_ACT:-0}"
NAV_RCL_ACT_OVERRIDE="${AURA_NAV_RCL_ACT_OVERRIDE:-}"
UXRCE_DDS_SYNCT="${AURA_UXRCE_DDS_SYNCT:-0}"
IMU_INTEG_RATE_OVERRIDE="${AURA_IMU_INTEG_RATE:-}"
MPC_TILTMAX_AIR_OVERRIDE="${AURA_MPC_TILTMAX_AIR_DEG:-}"
RUNTIME_ROOT="${AURA_RUNTIME_ROOT:-/tmp/aura_data_acquisition/stack}"
OUTPUT_MODE="${AURA_STARTUP_OUTPUT:-none}"

case "$VEHICLE" in
  A)
    NAMESPACE="uav_a"; PARTITION="sim_collect_a"; WORLD_NAME="sim_world_a"
    PX4_ID=0; TARGET_SYSTEM=1
    ENTITY_NAME="${AURA_ENTITY_A:-${MODEL_NAME}_0}"
    MODEL_POSE="${AURA_POSE_A:-0,0,0.2,0,0,0}"
    ;;
  B)
    NAMESPACE="uav_b"; PARTITION="sim_collect_b"; WORLD_NAME="sim_world_b"
    PX4_ID=1; TARGET_SYSTEM=2
    ENTITY_NAME="${AURA_ENTITY_B:-${MODEL_NAME}_1}"
    MODEL_POSE="${AURA_POSE_B:-0,0,0.2,0,0,0}"
    ;;
  *) echo "Vehicle must be A or B." >&2; exit 2 ;;
esac

UXRCE_DDS_KEY="$TARGET_SYSTEM"

# This campaign is physically frozen to the supplied Sparrow 6CAM geometry and
# exact 2.3 kg dynamics contract. Reject stale x500/Livox shell overrides.
if [[ "$MODEL_NAME" != "sparrow_6cam" || "$PX4_MODEL" != "gz_sparrow_6cam" ]]; then
  echo "FAIL-CLOSED: collection requires MODEL_NAME=sparrow_6cam and PX4_MODEL=gz_sparrow_6cam." >&2
  echo "Received MODEL_NAME=$MODEL_NAME PX4_MODEL=$PX4_MODEL" >&2
  exit 8
fi
expected_entity="sparrow_6cam_${PX4_ID}"
if [[ "$ENTITY_NAME" != "$expected_entity" ]]; then
  echo "FAIL-CLOSED: vehicle $VEHICLE requires entity=$expected_entity; received $ENTITY_NAME" >&2
  exit 8
fi

PID_DIR="$RUNTIME_ROOT/$VEHICLE"
PX4_PID_FILE="$PID_DIR/px4_group.pid"
BRIDGE_PID_FILE="$PID_DIR/wrench_bridge_group.pid"
PX4_PARAM_FILE="$PID_DIR/px4-rc.params"
PX4_PARAM_SNAPSHOT="$PID_DIR/px4-parameters.txt"
mkdir -p "$PID_DIR"

# Runtime PID/metadata files remain in /tmp, but console logs are disabled.
# Remove stale logs that may have been created by an older package version.
rm -f "$PID_DIR/px4.log" "$PID_DIR/wrench_bridge.log" "$PX4_PARAM_SNAPSHOT"

[[ -x "$PX4_BIN" ]] || { echo "PX4 SITL binary not found: $PX4_BIN" >&2; exit 3; }
ros2 run aura_data_acquisition prepare_worlds --px4-dir "$PX4_DIR" >/dev/null

for value_name in TARGET_SYSTEM UXRCE_DDS_KEY COM_RC_IN_MODE COM_RCL_EXCEPT NAV_DLL_ACT UXRCE_DDS_SYNCT; do
  value="${!value_name}"
  [[ "$value" =~ ^-?[0-9]+$ ]] || {
    echo "Invalid integer parameter override $value_name=$value" >&2
    exit 3
  }
done
if [[ -n "$NAV_RCL_ACT_OVERRIDE" && ! "$NAV_RCL_ACT_OVERRIDE" =~ ^-?[0-9]+$ ]]; then
  echo "Invalid integer parameter override NAV_RCL_ACT=$NAV_RCL_ACT_OVERRIDE" >&2
  exit 3
fi
if [[ -n "$IMU_INTEG_RATE_OVERRIDE" ]]; then
  [[ "$IMU_INTEG_RATE_OVERRIDE" =~ ^[0-9]+$ ]] || {
    echo "Invalid integer parameter override IMU_INTEG_RATE=$IMU_INTEG_RATE_OVERRIDE" >&2
    exit 3
  }
  if (( IMU_INTEG_RATE_OVERRIDE < 180 || IMU_INTEG_RATE_OVERRIDE > 1000 )); then
    echo "IMU_INTEG_RATE must be within [180, 1000] for spectral collection." >&2
    exit 3
  fi
fi
if [[ -n "$MPC_TILTMAX_AIR_OVERRIDE" ]]; then
  [[ "$MPC_TILTMAX_AIR_OVERRIDE" =~ ^[0-9]+$ ]] || {
    echo "MPC_TILTMAX_AIR override must be an integer" >&2
    exit 3
  }
  if (( MPC_TILTMAX_AIR_OVERRIDE < 45 || MPC_TILTMAX_AIR_OVERRIDE > 60 )); then
    echo "MPC_TILTMAX_AIR override must be within [45, 60] degrees" >&2
    exit 3
  fi
fi

# Current PX4 rcS sources px4-rc.params from PATH after loading the airframe.
# Give every PX4 instance its own file so DDS identity, MAV_SYS_ID, and safety
# overrides cannot collide when both vehicles share one host environment.
{
  echo "param set MAV_SYS_ID $TARGET_SYSTEM"
  echo "param set UXRCE_DDS_KEY $UXRCE_DDS_KEY"
  echo "param set COM_RC_IN_MODE $COM_RC_IN_MODE"
  echo "param set COM_RCL_EXCEPT $COM_RCL_EXCEPT"
  echo "param set NAV_DLL_ACT $NAV_DLL_ACT"
  echo "param set UXRCE_DDS_SYNCT $UXRCE_DDS_SYNCT"
  echo "param set SIM_BAT_MIN_PCT 100"
  if [[ -n "$NAV_RCL_ACT_OVERRIDE" ]]; then
    echo "param set NAV_RCL_ACT $NAV_RCL_ACT_OVERRIDE"
  fi
  if [[ -n "$IMU_INTEG_RATE_OVERRIDE" ]]; then
    echo "param set IMU_INTEG_RATE $IMU_INTEG_RATE_OVERRIDE"
  fi
  if [[ -n "$MPC_TILTMAX_AIR_OVERRIDE" ]]; then
    echo "param set MPC_TILTMAX_AIR $MPC_TILTMAX_AIR_OVERRIDE"
  fi
  echo "param show -a > $PX4_PARAM_SNAPSHOT"
} > "$PX4_PARAM_FILE"
chmod 600 "$PX4_PARAM_FILE"

agent_pid_file="$RUNTIME_ROOT/shared/agent.pid"
if [[ ! -f "$agent_pid_file" ]] || ! kill -0 "$(cat "$agent_pid_file")" 2>/dev/null; then
  echo "Shared Agent is not running. Start start_shared_agent.sh first." >&2
  exit 4
fi

if [[ -f "$PX4_PID_FILE" ]]; then
  old_pid="$(cat "$PX4_PID_FILE" 2>/dev/null || true)"
  if [[ -n "$old_pid" ]] && kill -0 "$old_pid" 2>/dev/null; then
    echo "Vehicle $VEHICLE already running pid=$old_pid"
    exit 0
  fi
fi

echo "Starting vehicle=$VEHICLE namespace=$NAMESPACE model=$PX4_MODEL entity=$ENTITY_NAME"
echo "partition=$PARTITION world=$WORLD_NAME px4_id=$PX4_ID target_system=$TARGET_SYSTEM"

run_px4() {
  cd "$PX4_DIR"
  local -a px4_env=(
    -u PX4_GZ_STANDALONE
    "ROS_DOMAIN_ID=$DOMAIN"
    "PX4_UXRCE_DDS_PORT=$PORT"
    "PX4_UXRCE_DDS_NS=$NAMESPACE"
    "GZ_PARTITION=$PARTITION"
    "GZ_IP=$GZ_IP"
    "HEADLESS=1"
    "PX4_SIMULATOR=gz"
    "PX4_SYS_AUTOSTART=$PX4_AUTOSTART"
    "PX4_SIM_MODEL=$PX4_MODEL"
    "PX4_GZ_WORLD=$WORLD_NAME"
    "PX4_GZ_MODEL_POSE=$MODEL_POSE"
    "PX4_SIM_SPEED_FACTOR=$SIM_SPEED"
    "PATH=$PID_DIR:$PATH"
  )
  exec setsid env "${px4_env[@]}" "$PX4_BIN" -i "$PX4_ID"
}

if [[ "$OUTPUT_MODE" == "terminal" ]]; then
  run_px4 &
else
  run_px4 >/dev/null 2>&1 &
fi
px4_pid=$!
echo "$px4_pid" > "$PX4_PID_FILE"
sleep 2
if ! kill -0 "$px4_pid" 2>/dev/null; then
  rm -f "$PX4_PID_FILE"
  echo "PX4 vehicle $VEHICLE exited during startup." >&2
  echo "For live startup output, rerun with AURA_STARTUP_OUTPUT=terminal." >&2
  exit 5
fi

if [[ "$AGENT_IP" != "127.0.0.1" ]]; then
  "$PX4_BIN" -i "$PX4_ID" uxrce_dds_client stop >/dev/null 2>&1 || true
  sleep 0.2
  "$PX4_BIN" -i "$PX4_ID" uxrce_dds_client start \
    -t udp -h "$AGENT_IP" -p "$PORT" -n "$NAMESPACE" >/dev/null 2>&1 || {
      echo "Failed to start XRCE-DDS client for agent $AGENT_IP:$PORT" >&2
      exit 6
    }
fi

bridge_spec="/world/${WORLD_NAME}/wrench@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench"
if [[ "$OUTPUT_MODE" == "terminal" ]]; then
  setsid env ROS_DOMAIN_ID="$DOMAIN" GZ_PARTITION="$PARTITION" \
    ros2 run ros_gz_bridge parameter_bridge "$bridge_spec" &
else
  setsid env ROS_DOMAIN_ID="$DOMAIN" GZ_PARTITION="$PARTITION" \
    ros2 run ros_gz_bridge parameter_bridge "$bridge_spec" \
    >/dev/null 2>&1 &
fi
bridge_pid=$!
echo "$bridge_pid" > "$BRIDGE_PID_FILE"
sleep 1
if ! kill -0 "$bridge_pid" 2>/dev/null; then
  echo "Wrench bridge for vehicle $VEHICLE exited during startup." >&2
  exit 7
fi

cat > "$PID_DIR/metadata.env" <<EOF
VEHICLE=$VEHICLE
ROS_DOMAIN_ID=$DOMAIN
PX4_UXRCE_DDS_PORT=$PORT
PX4_UXRCE_DDS_AGENT_IP=$AGENT_IP
PX4_UXRCE_DDS_NS=$NAMESPACE
GZ_PARTITION=$PARTITION
PX4_GZ_WORLD=$WORLD_NAME
PX4_SIM_MODEL=$PX4_MODEL
PX4_INSTANCE=$PX4_ID
TARGET_SYSTEM=$TARGET_SYSTEM
ENTITY_NAME=$ENTITY_NAME
MODEL_NAME=$MODEL_NAME
UXRCE_DDS_SYNCT=$UXRCE_DDS_SYNCT
UXRCE_DDS_KEY=$UXRCE_DDS_KEY
PX4_PARAMETER_OVERRIDE_METHOD=per-instance_px4-rc.params
PX4_PARAMETER_FILE=$PX4_PARAM_FILE
PX4_PARAMETER_SNAPSHOT=$PX4_PARAM_SNAPSHOT
MAV_SYS_ID=$TARGET_SYSTEM
COM_RC_IN_MODE=$COM_RC_IN_MODE
COM_RCL_EXCEPT=$COM_RCL_EXCEPT
NAV_DLL_ACT=$NAV_DLL_ACT
NAV_RCL_ACT=${NAV_RCL_ACT_OVERRIDE:-airframe_default}
IMU_INTEG_RATE=${IMU_INTEG_RATE_OVERRIDE:-simulator_default}
EXPECTED_TIMESTAMP_DOMAIN=${AURA_EXPECTED_TIMESTAMP_DOMAIN:-boot}
EOF

echo "Vehicle $VEHICLE startup processes created: px4_group=$px4_pid bridge_group=$bridge_pid"
