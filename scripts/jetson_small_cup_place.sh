#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
data_root="${FORESTBRIDGE_DATA_ROOT:-/home/jetsonl7/robot-data}"
mission_file="$data_root/runtime/forestbridge-small-cup-mission-id"

cd "$repo_root"
mission_id="$(./scripts/jetson_white_board_mission_id.sh)"
source "$repo_root/scripts/forestbridge_operator_status.sh"
forestbridge_operator_status_set preparing "Preparing place workflow"
trap 'forestbridge_operator_status_set needs_assistance "Place workflow stopped or failed"' ERR
[[ "$mission_id" =~ ^[0-9a-f]{32}$ ]] || {
  echo "Invalid active white-board mission id: $mission_id" >&2
  exit 1
}

fixed_place_args=()
if [[ -n "${FORESTBRIDGE_FIXED_PLACE_JSON:-}" ]]; then
  fixed_place_args+=(--fixed-place-json "$FORESTBRIDGE_FIXED_PLACE_JSON")
fi

wrist_device_args=(--wrist-a)
wrist_shared_env=()
if [[ -n "${FORESTBRIDGE_WHITE_WRIST_SHARED_DIR:-}" ]]; then
  wrist_device_args=()
  wrist_shared_env+=(
    "FORESTBRIDGE_WHITE_WRIST_SHARED_DIR=$FORESTBRIDGE_WHITE_WRIST_SHARED_DIR"
  )
fi

if [[ "${FORESTBRIDGE_SKIP_PLACE_GIMBAL:-0}" == "1" ]]; then
  forestbridge_operator_status_set set_grasp_camera "Using current camera angle for placement"
  echo "[1/2] Preserve Gemini navigation angle; no place-angle adjustment"
else
  forestbridge_operator_status_set set_grasp_camera "Setting camera for placement"
  echo "[1/2] Gemini -> small-cup place pose"
  FORESTBRIDGE_DEMO_ARMED=1 \
    ./scripts/jetson_robot_exec.sh --black -- \
    python3 tools/gemini_gimbal_pose.py \
      --reference /data/config/gemini_gimbal_grasp_pose_v1.json \
      return --deadband-deg 0.75 --final-tolerance-deg 0.75 --execute
fi

forestbridge_operator_status_set placing "Running place policy"
echo "[2/2] ACT small-cup Place (automatic CONTINUE authorization)"
FORESTBRIDGE_DEMO_ARMED=1 \
  ./scripts/jetson_robot_exec.sh --host-network "${wrist_device_args[@]}" -- \
  env FORESTBRIDGE_GEMINI_SHARED_DIR=/dev/shm/forestbridge-gemini \
  "${wrist_shared_env[@]}" \
  python3 tools/run_with_shared_gemini.py \
    --script tools/act_white_short_rollout.py \
    --task "Move the held small measuring cup to the target, release it, and return the empty arm." \
    --checkpoint /data/models/act_small_cup_place_006000 \
    --dataset-root /data/act/small_measuring_cup_place_workspace10cm_v1 \
    --repo-id local/small_measuring_cup_place_workspace10cm_v1 \
    --device cuda --steps 500 --fps 20 \
    --white-board-socket /data/runtime/forestbridge-white-board.sock \
    --broker-phase place --mission-id "$mission_id" --start-from-current \
    --white-wrist-device /dev/wrist-2-4-1 \
    --camera-width 640 --camera-height 480 --camera-fps 30 \
    --max-arm-step-deg 1.5 --max-gripper-step 3 \
    --max-total-arm-travel-deg 100 \
    --max-total-elbow-travel-deg 130 \
    --max-total-gripper-travel 60 \
    "${fixed_place_args[@]}" \
    --endpoint-pose-json /workspace/configs/act/small_cup_place_endpoint_v1.json \
    --require-endpoint --execute

mkdir -p "$(dirname "$mission_file")"
: >"$mission_file"
chmod 600 "$mission_file"
echo "SMALL_CUP_PLACE_COMPLETE"
./scripts/jetson_white_board_status.sh
forestbridge_operator_status_set idle "Place workflow complete"
