#!/usr/bin/env bash
set -euo pipefail
PROFILE="${1:-full}"
CAMPAIGN_ID="${2:-}"
args=(--profile "$PROFILE")
[[ -n "$CAMPAIGN_ID" ]] && args+=(--campaign-id "$CAMPAIGN_ID")
exec ros2 run aura_data_acquisition aura_collect "${args[@]}"
