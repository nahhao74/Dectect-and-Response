#!/usr/bin/env bash
set -e

MODULE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="${PIPELINE_CONFIG:-$MODULE_ROOT/config/pipeline_runtime.yaml}"

if [[ $# -eq 0 ]]; then
  echo "Usage: $0 command [args ...]" >&2
  exit 2
fi

eval "$(python3 "$MODULE_ROOT/scripts/pipeline_config.py" "$CONFIG")"
if [[ "$PIPELINE_KILL_EXISTING" == 1 ]]; then
  "$MODULE_ROOT/scripts/stop_pipeline.sh"
fi
exec "$@"
