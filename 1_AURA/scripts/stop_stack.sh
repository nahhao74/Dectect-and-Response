#!/usr/bin/env bash
set -euo pipefail

RUNTIME_ROOT="${AURA_RUNTIME_ROOT:-/tmp/aura_data_acquisition/stack}"
AGENT_PORT="${AURA_AGENT_PORT:-8888}"

terminate_group() {
  local pid_file="$1"
  local label="$2"
  if [[ ! -f "$pid_file" ]]; then
    return
  fi
  local pid
  pid="$(cat "$pid_file" 2>/dev/null || true)"
  rm -f "$pid_file"
  if [[ -z "$pid" ]] || ! kill -0 "$pid" 2>/dev/null; then
    return
  fi
  echo "Stopping $label process-group=$pid"
  kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  for _ in $(seq 1 30); do
    if ! kill -0 "$pid" 2>/dev/null; then
      return
    fi
    sleep 0.1
  done
  kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
}

terminate_pid() {
  local pid_file="$1"
  local label="$2"
  if [[ ! -f "$pid_file" ]]; then
    return
  fi
  local pid
  pid="$(cat "$pid_file" 2>/dev/null || true)"
  rm -f "$pid_file"
  if [[ -z "$pid" ]] || ! kill -0 "$pid" 2>/dev/null; then
    return
  fi
  echo "Stopping $label pid=$pid"
  kill -TERM "$pid" 2>/dev/null || true
  for _ in $(seq 1 30); do
    if ! kill -0 "$pid" 2>/dev/null; then
      return
    fi
    sleep 0.1
  done
  kill -KILL "$pid" 2>/dev/null || true
}

for vehicle in A B; do
  terminate_group "$RUNTIME_ROOT/$vehicle/collector_group.pid" "collector $vehicle"
done

terminate_pid "$RUNTIME_ROOT/A/gz_gui.pid" "Gazebo GUI A"

for vehicle in A B; do
  terminate_group "$RUNTIME_ROOT/$vehicle/wrench_bridge_group.pid" "wrench bridge $vehicle"
done

for vehicle in A B; do
  terminate_group "$RUNTIME_ROOT/$vehicle/px4_group.pid" "PX4/Gazebo $vehicle"
done

# Gazebo can detach from the PX4 process group during startup. Limit fallback
# cleanup to AURA's two generated world files so unrelated simulations survive.
pkill -TERM -f '/Tools/simulation/gz/worlds/sim_world_[ab]\.sdf' 2>/dev/null || true
sleep 1
pkill -KILL -f '/Tools/simulation/gz/worlds/sim_world_[ab]\.sdf' 2>/dev/null || true

terminate_group "$RUNTIME_ROOT/shared/agent.pid" "shared MicroXRCEAgent"

# MicroXRCEAgent can detach from the recorded process group. Limit fallback
# cleanup to AURA's configured UDP port so unrelated agents survive.
agent_pattern="MicroXRCEAgent udp4 -p ${AGENT_PORT}([[:space:]]|$)"
pkill -TERM -f "$agent_pattern" 2>/dev/null || true
for _ in $(seq 1 30); do
  pgrep -f "$agent_pattern" >/dev/null 2>&1 || break
  sleep 0.1
done
pkill -KILL -f "$agent_pattern" 2>/dev/null || true

rm -rf "$RUNTIME_ROOT"
echo "AURA_STACK_STOPPED: True"
