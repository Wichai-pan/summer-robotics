#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_root"
source "$repo_root/scripts/forestbridge_operator_status.sh"
forestbridge_operator_status_set preparing "Preparing table-to-sofa route"
trap 'forestbridge_operator_status_set needs_assistance "Table-to-sofa workflow stopped or failed"' ERR

mission_id="$(./scripts/jetson_white_board_mission_id.sh)"
[[ "$mission_id" =~ ^[0-9a-f]{32}$ ]] || {
  echo "Invalid active white-board mission id: $mission_id" >&2
  exit 1
}

forestbridge_operator_status_set set_mapping_camera "Setting camera for navigation"
echo "[1/2] Gemini -> navigation pose"
FORESTBRIDGE_DEMO_ARMED=1 \
  ./scripts/jetson_robot_exec.sh --black -- \
  python3 tools/gemini_gimbal_pose.py \
    --reference /data/config/gemini_gimbal_mapping_down_20deg_v1.json \
    return --deadband-deg 0.75 --final-tolerance-deg 0.75 --execute

forestbridge_operator_status_set navigating "Navigating from table to sofa"
echo "[2/2] Table workspace -> sofa workspace (automatic PLAN/MOVE authorization)"
FORESTBRIDGE_DEMO_ARMED=1 \
  ./scripts/jetson_home_route_broker.sh table-to-sofa \
    --white-board-socket /data/runtime/forestbridge-white-board.sock \
    --mission-id "$mission_id" \
    --skip-gimbal-check

forestbridge_operator_status_set holding "At sofa; maintaining carry hold"
echo "SMALL_CUP_AT_SOFA mission_id=$mission_id"
./scripts/jetson_white_board_status.sh
