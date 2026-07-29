#!/usr/bin/env bash
set -euo pipefail

SOURCE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET_ROOT="${AURA_ROOT:-/home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA}"

if [[ "$SOURCE_ROOT" == "$TARGET_ROOT" ]]; then
  echo "AURA_SOURCE_ALREADY_AT_CANONICAL_PATH: $TARGET_ROOT"
  exit 0
fi

mkdir -p "$TARGET_ROOT/data/raw" "$TARGET_ROOT/data/current" "$TARGET_ROOT/data/metadata"

rsync -a --delete \
  --exclude '/data/raw/***' \
  --exclude '/data/current/***' \
  --exclude '/data/metadata/***' \
  --exclude '/build/***' \
  --exclude '/install/***' \
  --exclude '/log/***' \
  "$SOURCE_ROOT/" "$TARGET_ROOT/"

echo "AURA_SOURCE_UPDATED: $TARGET_ROOT"
echo "PRESERVED: data/raw data/current data/metadata"
