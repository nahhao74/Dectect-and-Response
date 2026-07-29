#!/usr/bin/env bash
set -euo pipefail
ROOT="${1:-$HOME/px4_ros2_ws/Detect_and_Respond_Module/1_AURA}"
exec ros2 run aura_data_acquisition aura_self_check --root "$ROOT"
