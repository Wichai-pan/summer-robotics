#!/usr/bin/env bash
set -euo pipefail

# Ten-minute living-room keyboard mapping run with the validated camera pose.
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

exec bash "$repo_root/scripts/jetson_slam_supervised_mapping.sh" \
  --duration 600 \
  --config configs/slam/base_to_gemini_mapping_down_20deg_candidate.yaml \
  --gimbal-reference /data/config/gemini_gimbal_mapping_down_20deg_v1.json \
  --xy-speed-mps 0.04 \
  --theta-speed-deg-s 12 \
  --camera-width 640 \
  --camera-height 480 \
  --camera-fps 30
