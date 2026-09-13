#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
data_root="${FORESTBRIDGE_DATA_ROOT:-/home/jetsonl7/robot-data}"
mission_file="$data_root/runtime/forestbridge-small-cup-mission-id"
pick_steps="${FORESTBRIDGE_PICK_STEPS:-600}"

cd "$repo_root"
mkdir -p "$(dirname "$mission_file")"
source "$repo_root/scripts/forestbridge_operator_status.sh"
forestbridge_operator_status_set preparing "Preparing pick workflow"
trap 'forestbridge_operator_status_set needs_assistance "Pick workflow stopped or failed"' ERR
: >"$mission_file"

[[ "$pick_steps" =~ ^[1-9][0-9]*$ ]] && ((pick_steps <= 2000)) || {
  echo "FORESTBRIDGE_PICK_STEPS must be an integer in [1, 2000]: $pick_steps" >&2
  exit 2
}

soft_object_args=()
if [[ "${FORESTBRIDGE_SOFT_OBJECT_GRASP:-0}" == "1" ]]; then
  echo "Soft-object grasp supervision enabled; transport endpoint remains mandatory."
  soft_object_args+=(
    --grasp-supervisor
    --grasp-contact-min-position "${FORESTBRIDGE_GRASP_CONTACT_MIN_POSITION:-7}"
    --grasp-contact-load-percent "${FORESTBRIDGE_GRASP_CONTACT_LOAD_PERCENT:-15}"
    --grasp-contact-current-raw "${FORESTBRIDGE_GRASP_CONTACT_CURRENT_RAW:-15}"
    --grasp-contact-confirm-s "${FORESTBRIDGE_GRASP_CONTACT_CONFIRM_S:-0.3}"
    --grasp-hold-offset "${FORESTBRIDGE_GRASP_HOLD_OFFSET:-0.5}"
    --grasp-release-position "${FORESTBRIDGE_GRASP_RELEASE_POSITION:-20}"
    --grasp-release-confirm-s "${FORESTBRIDGE_GRASP_RELEASE_CONFIRM_S:-0.2}"
    --grasp-max-hold-s "${FORESTBRIDGE_GRASP_MAX_HOLD_S:-15}"
  )
fi

fixed_lift_args=()
if [[ -n "${FORESTBRIDGE_FIXED_POST_GRASP_LIFT_JSON:-}" ]]; then
  echo "Fixed post-grasp lift enabled; no load, current, or contact judgment will be used."
  fixed_lift_args+=(
    --fixed-post-grasp-lift-json "$FORESTBRIDGE_FIXED_POST_GRASP_LIFT_JSON"
  )
fi

wrist_device_args=(--wrist-a)
wrist_shared_env=()
if [[ -n "${FORESTBRIDGE_WHITE_WRIST_SHARED_DIR:-}" ]]; then
  wrist_device_args=()
  wrist_shared_env+=(
    "FORESTBRIDGE_WHITE_WRIST_SHARED_DIR=$FORESTBRIDGE_WHITE_WRIST_SHARED_DIR"
  )
fi

forestbridge_operator_status_set set_grasp_camera "Setting camera for object pickup"
echo "[1/3] Gemini -> small-cup grasp pose"
FORESTBRIDGE_DEMO_ARMED=1 \
  ./scripts/jetson_robot_exec.sh --black -- \
  python3 tools/gemini_gimbal_pose.py \
    --reference /data/config/gemini_gimbal_grasp_pose_v1.json \
    return --deadband-deg 0.75 --final-tolerance-deg 0.75 --execute

forestbridge_operator_status_set grasping "Running pick policy"
echo "[2/3] ACT small-cup Pick (automatic ROLLOUT authorization)"
FORESTBRIDGE_DEMO_ARMED=1 \
  ./scripts/jetson_robot_exec.sh --host-network "${wrist_device_args[@]}" -- \
  env FORESTBRIDGE_GEMINI_SHARED_DIR=/dev/shm/forestbridge-gemini \
  "${wrist_shared_env[@]}" \
  python3 tools/run_with_shared_gemini.py \
    --script tools/act_white_short_rollout.py \
    --task "Pick up the small measuring cup while keeping it level, retract slightly, and hold the grasp." \
    --checkpoint /data/models/act_small_cup_pick_006000 \
    --dataset-root /data/act/small_measuring_cup_pick_workspace10cm_v1 \
    --repo-id local/small_measuring_cup_pick_workspace10cm_v1 \
    --device cuda --steps "$pick_steps" --fps 20 \
    --white-board-socket /data/runtime/forestbridge-white-board.sock \
    --broker-phase pick \
    --folded-pose-json /data/act/config/white_empty_folded_pose_v2.json \
    --white-wrist-device /dev/wrist-2-4-1 \
    --camera-width 640 --camera-height 480 --camera-fps 30 \
    --max-arm-step-deg 1.5 --max-gripper-step 3 \
    --max-total-arm-travel-deg 100 \
    --max-total-elbow-travel-deg 130 \
    --max-total-gripper-travel 60 \
    "${soft_object_args[@]}" \
    "${fixed_lift_args[@]}" \
    --endpoint-pose-json /workspace/configs/act/small_cup_pick_endpoint_v1.json \
    --require-endpoint --execute

echo "[3/3] Capture active white-board mission id"
forestbridge_operator_status_set holding "Object grasped; maintaining carry hold"
mission_id="$(./scripts/jetson_white_board_mission_id.sh)"
[[ "$mission_id" =~ ^[0-9a-f]{32}$ ]] || {
  echo "Invalid mission id returned by white-board broker: $mission_id" >&2
  exit 1
}
printf '%s\n' "$mission_id" >"$mission_file"
chmod 600 "$mission_file"
echo "SMALL_CUP_PICK_READY mission_id=$mission_id"
./scripts/jetson_white_board_status.sh
