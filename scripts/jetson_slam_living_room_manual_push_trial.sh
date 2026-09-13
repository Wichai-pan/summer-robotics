#!/usr/bin/env bash
set -euo pipefail

# First, deliberately short manual-push mapping trial for the living room.
# The delegated mapper exposes Gemini and the read-only head board only. It
# cannot enable or command the three base wheels.
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cat <<'EOF'
Living-room manual-push trial (60 seconds).

The wheel motors remain mechanically connected to their gearboxes even when
torque is disabled. Stop immediately if the cart needs noticeable force, a
drive wheel slides instead of rolling, or the base makes an abnormal sound.
Do not try to finish the route by pushing harder.
EOF

exec bash "$repo_root/scripts/jetson_slam_manual_push_mapping.sh" \
  --duration 60 \
  --config configs/slam/base_to_gemini_mapping_down_20deg_candidate.yaml \
  --gimbal-reference /data/config/gemini_gimbal_mapping_down_20deg_v1.json \
  --camera-width 640 \
  --camera-height 480 \
  --camera-fps 30
