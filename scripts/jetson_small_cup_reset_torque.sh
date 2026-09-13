#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_root"
source "$repo_root/scripts/forestbridge_operator_status.sh"
forestbridge_operator_status_set needs_assistance "Resetting torque; operator supervision required"
trap 'forestbridge_operator_status_set needs_assistance "Torque reset stopped or failed"' ERR

mission_id="$(./scripts/jetson_white_board_mission_id.sh)"
[[ "$mission_id" =~ ^[0-9a-f]{32}$ ]] || {
  echo "Invalid active white-board mission id: $mission_id" >&2
  exit 1
}

echo "[1/2] Stop and release white base wheel torque through the broker"
./scripts/jetson_robot_exec.sh -- \
  python3 tools/white_board_client.py \
    --socket /data/runtime/forestbridge-white-board.sock \
    stop-base-active

echo "[2/2] Release white arm torque; Gemini broker remains running"
./scripts/jetson_robot_exec.sh -- \
  python3 tools/white_board_client.py \
    --socket /data/runtime/forestbridge-white-board.sock \
    emergency-release-all --mission-id "$mission_id"

echo "SMALL_CUP_TORQUE_RESET_COMPLETE"
./scripts/jetson_white_board_status.sh
forestbridge_operator_status_set idle "Torque reset complete"
