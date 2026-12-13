#!/usr/bin/env bash
# Preserve SceneBroadcaster acquisition stamps with the pinned Humble bridge.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
patch_file="$root/patches/ros_gz_pose_sample_time.patch"
if git -C "$root/src/ros_gz" apply --reverse --check "$patch_file" 2>/dev/null; then
  exit 0
fi
git -C "$root/src/ros_gz" apply --check "$patch_file"
git -C "$root/src/ros_gz" apply "$patch_file"
