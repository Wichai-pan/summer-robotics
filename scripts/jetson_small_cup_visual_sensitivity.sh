#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
timestamp="$(date -u +%Y%m%dT%H%M%SZ)"
output="/data/diagnostics/small-cup-pick-visual-sensitivity-$timestamp.json"
cd "$repo_root"

./scripts/jetson_robot_exec.sh -- \
  python3 tools/act_visual_position_sensitivity.py \
    --checkpoint /data/models/act_small_cup_pick_006000 \
    --dataset-root /data/act/small_measuring_cup_pick_workspace10cm_v1 \
    --repo-id local/small_measuring_cup_pick_workspace10cm_v1 \
    --device cuda \
    --output "$output"

echo "VISUAL_SENSITIVITY_REPORT=$output"
