#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 1 || $# -gt 2 ]]; then
  echo "Usage: $0 CAMPAIGN_ID [smoke|core|full]" >&2
  exit 2
fi
exec ros2 run aura_data_acquisition aura_collect --campaign-id "$1" --profile "${2:-full}" --resume
