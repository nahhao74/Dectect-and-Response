#!/usr/bin/env bash
set -euo pipefail

DOMAIN="${AURA_DOMAIN_ID:-${ROS_DOMAIN_ID:-41}}"
PORT="${AURA_AGENT_PORT:-8888}"
RUNTIME_ROOT="${AURA_RUNTIME_ROOT:-/tmp/aura_data_acquisition/stack}"
PID_DIR="$RUNTIME_ROOT/shared"
PID_FILE="$PID_DIR/agent.pid"
OUTPUT_MODE="${AURA_STARTUP_OUTPUT:-${V5_STARTUP_OUTPUT:-none}}"

mkdir -p "$PID_DIR"

if [[ -f "$PID_FILE" ]]; then
  old_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [[ -n "$old_pid" ]] && kill -0 "$old_pid" 2>/dev/null; then
    echo "Shared MicroXRCEAgent already running pid=$old_pid domain=$DOMAIN port=$PORT"
    exit 0
  fi
  rm -f "$PID_FILE"
fi

if ! command -v MicroXRCEAgent >/dev/null 2>&1; then
  echo "MicroXRCEAgent not found in PATH." >&2
  exit 2
fi

if ss -lunp 2>/dev/null | grep -qE "[:.]${PORT}[[:space:]]"; then
  echo "UDP port $PORT is already occupied, but no valid package PID was found." >&2
  ss -lunp 2>/dev/null | grep -E "[:.]${PORT}[[:space:]]" >&2 || true
  exit 3
fi

echo "Starting shared MicroXRCEAgent domain=$DOMAIN port=$PORT"

if [[ "$OUTPUT_MODE" == "terminal" ]]; then
  setsid env ROS_DOMAIN_ID="$DOMAIN" \
    MicroXRCEAgent udp4 -p "$PORT" &
else
  setsid env ROS_DOMAIN_ID="$DOMAIN" \
    MicroXRCEAgent udp4 -p "$PORT" \
    >/dev/null 2>&1 &
fi

pid=$!
echo "$pid" > "$PID_FILE"

sleep 1
if ! kill -0 "$pid" 2>/dev/null; then
  rm -f "$PID_FILE"
  echo "MicroXRCEAgent exited during startup." >&2
  exit 4
fi

echo "Shared MicroXRCEAgent ready pid=$pid"
