#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
data_root="${FORESTBRIDGE_DATA_ROOT:-/home/jetsonl7/robot-data}"
recording_root="${FORESTBRIDGE_TASK_RECORDING_ROOT:-${FORESTBRIDGE_GEMINI_RECORDING_ROOT:-$data_root/recordings/paper-tissue-task}}"
shared_gemini="${FORESTBRIDGE_GEMINI_SHARED_DIR:-/dev/shm/forestbridge-gemini}"
shared_wrist="${FORESTBRIDGE_WHITE_WRIST_SHARED_DIR:-/dev/shm/forestbridge-white-wrist}"
cd "$repo_root"

recording_timestamp="$(date -u +%Y%m%dT%H%M%SZ)"
gemini_video_path="$recording_root/paper-tissue-gemini-$recording_timestamp.mp4"
wrist_video_path="$recording_root/paper-tissue-white-wrist-$recording_timestamp.mp4"
gemini_video_log="${gemini_video_path%.mp4}.log"
wrist_video_log="${wrist_video_path%.mp4}.log"
wrist_broker_log="$recording_root/paper-tissue-white-wrist-broker-$recording_timestamp.log"
gemini_video_ready="/tmp/forestbridge-gemini-video-$$_$recording_timestamp.ready"
wrist_video_ready="/tmp/forestbridge-white-wrist-video-$$_$recording_timestamp.ready"
wrist_broker_ready="$shared_wrist/ready-$$_$recording_timestamp.json"
gemini_recorder_pid=""
wrist_recorder_pid=""
wrist_broker_pid=""

finish_video_recording() {
  local task_status=$?
  trap - EXIT
  for recorder_pid in "$gemini_recorder_pid" "$wrist_recorder_pid"; do
    [[ -n "$recorder_pid" ]] || continue
    kill -0 "$recorder_pid" 2>/dev/null && kill -INT "$recorder_pid" 2>/dev/null || true
  done
  for recorder_pid in "$gemini_recorder_pid" "$wrist_recorder_pid"; do
    [[ -n "$recorder_pid" ]] || continue
    wait "$recorder_pid" 2>/dev/null || true
  done
  if [[ -n "$wrist_broker_pid" ]] && kill -0 "$wrist_broker_pid" 2>/dev/null; then
    kill -TERM "$wrist_broker_pid" 2>/dev/null || true
  fi
  if [[ -n "$wrist_broker_pid" ]]; then
    wait "$wrist_broker_pid" 2>/dev/null || true
  fi
  if [[ -s "$gemini_video_path" ]]; then
    echo "GEMINI_TASK_VIDEO=$gemini_video_path"
    echo "GEMINI_TASK_VIDEO_METADATA=${gemini_video_path%.mp4}.json"
  else
    echo "Gemini task video was not finalized; recorder log: $gemini_video_log" >&2
    tail -80 "$gemini_video_log" >&2 2>/dev/null || true
  fi
  if [[ -s "$wrist_video_path" ]]; then
    echo "WHITE_WRIST_TASK_VIDEO=$wrist_video_path"
    echo "WHITE_WRIST_TASK_VIDEO_METADATA=${wrist_video_path%.mp4}.json"
  else
    echo "White-wrist task video was not finalized; recorder log: $wrist_video_log" >&2
    tail -80 "$wrist_video_log" >&2 2>/dev/null || true
  fi
  exit "$task_status"
}
trap finish_video_recording EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

mkdir -p "$recording_root"

wait_for_ready() {
  local description="$1"
  local ready_file="$2"
  local process_pid="$3"
  local log_file="$4"
  local deadline=$((SECONDS + 10))
  until [[ -s "$ready_file" ]]; do
    if ! kill -0 "$process_pid" 2>/dev/null || ((SECONDS >= deadline)); then
      echo "$description did not become ready." >&2
      tail -80 "$log_file" >&2 2>/dev/null || true
      return 1
    fi
    sleep 0.1
  done
}

./scripts/jetson_robot_exec.sh --wrist-a --session-role white-wrist-rgb-broker -- \
  python3 tools/share_opencv_rgb_camera.py \
    --device /dev/wrist-2-4-1 \
    --shared-dir "$shared_wrist" \
    --ready-file "$wrist_broker_ready" \
    --width 640 --height 480 --camera-fps 30 --shared-max-hz 10 \
  >"$wrist_broker_log" 2>&1 &
wrist_broker_pid=$!
wait_for_ready "White-wrist shared camera" "$wrist_broker_ready" "$wrist_broker_pid" "$wrist_broker_log"

python3 tools/record_shared_gemini_video.py \
  --shared-dir "$shared_gemini" \
  --stream-name gemini_rgb \
  --output "$gemini_video_path" \
  --ready-file "$gemini_video_ready" \
  --fps 10 --width 640 --height 480 \
  >"$gemini_video_log" 2>&1 &
gemini_recorder_pid=$!

python3 tools/record_shared_gemini_video.py \
  --shared-dir "$shared_wrist" \
  --stream-name white_wrist_rgb \
  --output "$wrist_video_path" \
  --ready-file "$wrist_video_ready" \
  --fps 10 --width 640 --height 480 \
  >"$wrist_video_log" 2>&1 &
wrist_recorder_pid=$!

wait_for_ready "Gemini task recorder" "$gemini_video_ready" "$gemini_recorder_pid" "$gemini_video_log"
wait_for_ready "White-wrist task recorder" "$wrist_video_ready" "$wrist_recorder_pid" "$wrist_video_log"
echo "Gemini full-task recording started: $gemini_video_path"
echo "White-wrist full-task recording started: $wrist_video_path"

echo "[1/3] Prepare Gemini, run a 600-step soft-object Pick, and acquire the carry mission"
FORESTBRIDGE_PICK_STEPS=600 \
FORESTBRIDGE_FIXED_POST_GRASP_LIFT_JSON=/workspace/configs/act/paper_tissue_fixed_post_grasp_lift_v1.json \
FORESTBRIDGE_WHITE_WRIST_SHARED_DIR="$shared_wrist" \
  ./scripts/jetson_small_cup_prepare_pick.sh
kill -0 "$gemini_recorder_pid" 2>/dev/null && \
  kill -0 "$wrist_recorder_pid" 2>/dev/null && \
  kill -0 "$wrist_broker_pid" 2>/dev/null || {
  echo "A task recorder stopped during Pick." >&2
  exit 1
}

mission_id="$(./scripts/jetson_white_board_mission_id.sh)"
[[ "$mission_id" =~ ^[0-9a-f]{32}$ ]] || {
  echo "Invalid active white-board mission id: $mission_id" >&2
  exit 1
}

echo "[2/3] Set Gemini navigation pose and move table workspace -> sofa waiting area"
FORESTBRIDGE_DEMO_ARMED=1 \
  ./scripts/jetson_robot_exec.sh --black -- \
  python3 tools/gemini_gimbal_pose.py \
    --reference /data/config/gemini_gimbal_mapping_down_20deg_v1.json \
    return --deadband-deg 0.75 --final-tolerance-deg 0.75 --execute

FORESTBRIDGE_DEMO_ARMED=1 \
  ./scripts/jetson_home_route_broker.sh table-to-sofa-waiting \
    --white-board-socket /data/runtime/forestbridge-white-board.sock \
    --mission-id "$mission_id" \
    --skip-gimbal-check
kill -0 "$gemini_recorder_pid" 2>/dev/null && \
  kill -0 "$wrist_recorder_pid" 2>/dev/null && \
  kill -0 "$wrist_broker_pid" 2>/dev/null || {
  echo "A task recorder stopped during navigation." >&2
  exit 1
}

echo "[3/3] Keep Gemini unchanged; extend once, release once, and retract once"
echo "NOTICE: sofa waiting area is not marked as an arm work pose; keep the base stationary and confirm the target is reachable and the arm sweep is clear."
FORESTBRIDGE_SKIP_PLACE_GIMBAL=1 \
FORESTBRIDGE_FIXED_PLACE_JSON=/workspace/configs/act/paper_tissue_sofa_waiting_fixed_place_v1.json \
FORESTBRIDGE_WHITE_WRIST_SHARED_DIR="$shared_wrist" \
  ./scripts/jetson_small_cup_place.sh

echo "SMALL_CUP_SOFA_WAITING_PLACE_COMPLETE"
