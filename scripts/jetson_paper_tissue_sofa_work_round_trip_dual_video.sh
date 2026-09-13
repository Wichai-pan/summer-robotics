#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
data_root="${FORESTBRIDGE_DATA_ROOT:-/home/jetsonl7/robot-data}"
recording_root="${FORESTBRIDGE_TASK_RECORDING_ROOT:-$data_root/recordings/paper-tissue-sofa-work-round-trip}"
shared_gemini="${FORESTBRIDGE_GEMINI_SHARED_DIR:-/dev/shm/forestbridge-gemini}"
shared_wrist="${FORESTBRIDGE_WHITE_WRIST_SHARED_DIR:-/dev/shm/forestbridge-white-wrist}"
workspace_config="configs/nav2/home_workspaces_20260902T194820Z.yaml"
empty_route_file="configs/nav2/sofa_to_table_continuous_20260902T194820Z.yaml"
map_timestamp="${JETSON_HOME_MAP_TIMESTAMP:-20260902T194820Z}"
white_lock="${FORESTBRIDGE_HARDWARE_LOCK_DIR:-/tmp/forestbridge-xlerobot-locks}/white.lock"
cd "$repo_root"

recording_timestamp="$(date -u +%Y%m%dT%H%M%SZ)"
wrist_session_role="white-wrist-rgb-$PPID-$$"
gemini_video_path="$recording_root/paper-tissue-round-trip-gemini-$recording_timestamp.mp4"
wrist_video_path="$recording_root/paper-tissue-round-trip-white-wrist-$recording_timestamp.mp4"
gemini_video_log="${gemini_video_path%.mp4}.log"
wrist_video_log="${wrist_video_path%.mp4}.log"
wrist_broker_log="$recording_root/paper-tissue-round-trip-white-wrist-broker-$recording_timestamp.log"
gemini_video_ready="/tmp/forestbridge-tissue-round-trip-gemini-$$_$recording_timestamp.ready"
wrist_video_ready="/tmp/forestbridge-tissue-round-trip-wrist-$$_$recording_timestamp.ready"
wrist_broker_ready="$shared_wrist/ready-tissue-round-trip-$$_$recording_timestamp.json"
gemini_recorder_pid=""
wrist_recorder_pid=""
wrist_broker_pid=""
white_broker_restart_needed=false

read_white_board_status() {
  ./scripts/jetson_white_board_status.sh 2>&1
}

require_idle_white_board() {
  local status_output state holding arm_enabled
  status_output="$(read_white_board_status)" || {
    printf '%s\n' "$status_output" >&2
    echo "White-board broker must be available before the empty outbound route." >&2
    return 1
  }
  read -r state holding arm_enabled < <(
    python3 -c '
import json, sys
text = sys.stdin.read()
start = text.find("{")
if start < 0:
    raise SystemExit("white-board status contains no JSON")
status, _ = json.JSONDecoder().raw_decode(text[start:])
print(
    status.get("state"),
    str(bool(status.get("holding"))).lower(),
    str(bool(status.get("arm_enabled"))).lower(),
)
' <<<"$status_output"
  )
  if [[ "$state" != "IDLE" || "$holding" != "false" || "$arm_enabled" != "false" ]]; then
    printf '%s\n' "$status_output" >&2
    echo "Refusing empty travel: white-board must be IDLE with arm torque off." >&2
    return 1
  fi
}

stop_idle_white_broker() {
  local sessions=() session role command_json
  require_idle_white_board
  mapfile -t sessions < <(docker ps --format '{{.Names}}' | sed -n '/^forestbridge-session-/p')
  local white_sessions=()
  for session in "${sessions[@]}"; do
    role="$(docker inspect --format '{{index .Config.Labels "forestbridge.session.role"}}' "$session" 2>/dev/null || true)"
    command_json="$(docker inspect --format '{{json .Config.Cmd}}' "$session" 2>/dev/null || true)"
    if [[ "$role" == "white-board-broker" || "$command_json" == *"white_board_broker.py"* ]]; then
      white_sessions+=("$session")
    fi
  done
  ((${#white_sessions[@]} == 1)) || {
    echo "Expected exactly one idle white-board broker, got ${#white_sessions[@]}." >&2
    return 1
  }
  white_broker_restart_needed=true
  echo "Temporarily stopping idle white-board broker for empty-arm navigation."
  docker stop --time 10 "${white_sessions[0]}" >/dev/null

  local deadline=$((SECONDS + 15))
  until flock -n "$white_lock" true 2>/dev/null; do
    if ((SECONDS >= deadline)); then
      echo "White controller lock was not released after stopping its idle broker." >&2
      return 1
    fi
    sleep 0.2
  done
}

restore_white_broker() {
  [[ "$white_broker_restart_needed" == true ]] || return 0
  echo "Restoring shared white-board broker."
  ./scripts/jetson_small_cup_system_prepare.sh
  white_broker_restart_needed=false
}

stop_wrist_broker() {
  local containers=()
  mapfile -t containers < <(
    docker ps \
      --filter "label=forestbridge.session.role=$wrist_session_role" \
      --format '{{.Names}}' 2>/dev/null
  )
  if ((${#containers[@]})); then
    docker stop --time 10 "${containers[@]}" >/dev/null 2>&1 || true
  fi
  if [[ -n "$wrist_broker_pid" ]] && kill -0 "$wrist_broker_pid" 2>/dev/null; then
    for _attempt in {1..30}; do
      kill -0 "$wrist_broker_pid" 2>/dev/null || break
      sleep 0.1
    done
  fi
  if [[ -n "$wrist_broker_pid" ]] && kill -0 "$wrist_broker_pid" 2>/dev/null; then
    kill -TERM -- "-$wrist_broker_pid" 2>/dev/null || true
  fi
  if [[ -n "$wrist_broker_pid" ]]; then
    wait "$wrist_broker_pid" 2>/dev/null || true
  fi
}

finish_task() {
  local task_status=$?
  trap - EXIT
  set +e

  for recorder_pid in "$gemini_recorder_pid" "$wrist_recorder_pid"; do
    [[ -n "$recorder_pid" ]] || continue
    kill -0 "$recorder_pid" 2>/dev/null && kill -INT "$recorder_pid" 2>/dev/null
  done
  for recorder_pid in "$gemini_recorder_pid" "$wrist_recorder_pid"; do
    [[ -n "$recorder_pid" ]] || continue
    wait "$recorder_pid" 2>/dev/null
  done
  stop_wrist_broker
  restore_white_broker
  rm -f "$gemini_video_ready" "$wrist_video_ready" "$wrist_broker_ready"

  if [[ -s "$gemini_video_path" ]]; then
    echo "GEMINI_TASK_VIDEO=$gemini_video_path"
    echo "GEMINI_TASK_VIDEO_METADATA=${gemini_video_path%.mp4}.json"
  else
    echo "Gemini task video was not finalized; recorder log: $gemini_video_log" >&2
    tail -80 "$gemini_video_log" >&2 2>/dev/null
  fi
  if [[ -s "$wrist_video_path" ]]; then
    echo "WHITE_WRIST_TASK_VIDEO=$wrist_video_path"
    echo "WHITE_WRIST_TASK_VIDEO_METADATA=${wrist_video_path%.mp4}.json"
  else
    echo "White-wrist task video was not finalized; recorder log: $wrist_video_log" >&2
    tail -80 "$wrist_video_log" >&2 2>/dev/null
  fi
  exit "$task_status"
}
trap finish_task EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

wait_for_ready() {
  local description="$1" ready_file="$2" process_pid="$3" log_file="$4"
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

require_process() {
  local description="$1" process_pid="$2" log_file="$3"
  if ! kill -0 "$process_pid" 2>/dev/null; then
    echo "$description stopped before the task completed." >&2
    tail -80 "$log_file" >&2 2>/dev/null || true
    return 1
  fi
}

require_recording_stack() {
  require_process "Gemini recorder" "$gemini_recorder_pid" "$gemini_video_log"
  require_process "White-wrist recorder" "$wrist_recorder_pid" "$wrist_video_log"
  require_process "White-wrist camera broker" "$wrist_broker_pid" "$wrist_broker_log"
}

# Refuse before starting cameras if a previous mission or temperature fault is active.
./scripts/jetson_small_cup_system_prepare.sh
require_idle_white_board

mkdir -p "$recording_root"
setsid ./scripts/jetson_robot_exec.sh \
  --wrist-a --session-role "$wrist_session_role" -- \
  python3 tools/share_opencv_rgb_camera.py \
    --device /dev/wrist-2-4-1 \
    --shared-dir "$shared_wrist" \
    --ready-file "$wrist_broker_ready" \
    --width 640 --height 480 --camera-fps 30 --shared-max-hz 10 \
  >"$wrist_broker_log" 2>&1 &
wrist_broker_pid=$!
wait_for_ready \
  "White-wrist shared camera" "$wrist_broker_ready" \
  "$wrist_broker_pid" "$wrist_broker_log"

python3 tools/record_shared_gemini_video.py \
  --shared-dir "$shared_gemini" --stream-name gemini_rgb \
  --output "$gemini_video_path" --ready-file "$gemini_video_ready" \
  --fps 10 --width 640 --height 480 \
  >"$gemini_video_log" 2>&1 &
gemini_recorder_pid=$!
python3 tools/record_shared_gemini_video.py \
  --shared-dir "$shared_wrist" --stream-name white_wrist_rgb \
  --output "$wrist_video_path" --ready-file "$wrist_video_ready" \
  --fps 10 --width 640 --height 480 \
  >"$wrist_video_log" 2>&1 &
wrist_recorder_pid=$!
wait_for_ready \
  "Gemini task recorder" "$gemini_video_ready" \
  "$gemini_recorder_pid" "$gemini_video_log"
wait_for_ready \
  "White-wrist task recorder" "$wrist_video_ready" \
  "$wrist_recorder_pid" "$wrist_video_log"
echo "Gemini full-task recording started: $gemini_video_path"
echo "White-wrist full-task recording started: $wrist_video_path"

echo "[1/5] Set Gemini navigation pose at the sofa work area"
FORESTBRIDGE_DEMO_ARMED=1 \
  ./scripts/jetson_robot_exec.sh --black -- \
  python3 tools/gemini_gimbal_pose.py \
    --reference /data/config/gemini_gimbal_mapping_down_20deg_v1.json \
    return --deadband-deg 0.75 --final-tolerance-deg 0.75 --execute

echo "[2/5] Move empty arm from sofa work area -> table work area"
read -r start_x start_y start_yaw < <(
  python3 tools/resolve_home_workspace_pose.py \
    --config "$workspace_config" --pose-id right_c.work_pose --tsv
)
stop_idle_white_broker
FORESTBRIDGE_DEMO_ARMED=1 \
  ./scripts/jetson_slam_nav2_broker_execute.sh \
    --database "/workspace/artifacts/slam/${map_timestamp}/navigation-work/rtabmap-candidate-working.db" \
    --route-file "$empty_route_file" --workspace-config "$workspace_config" \
    --expected-start-x "$start_x" --expected-start-y "$start_y" \
    --expected-start-yaw-deg "$start_yaw" \
    --initial-map-pose-x "$start_x" --initial-map-pose-y "$start_y" \
    --initial-map-pose-yaw-deg "$start_yaw" \
    --expected-start-max-position-error-m 0.25 \
    --expected-start-max-yaw-error-deg 25 \
    --duration 30 --robot-radius-m 0.30 \
    --max-path-m 3.00 --max-runtime-s 180 --max-tracked-travel-m 3.25 \
    --control-pose-source wheel \
    --dock-yaw-align-tolerance-deg 2 --dock-yaw-realign-tolerance-deg 5 \
    --position-tolerance-m 0.03 --yaw-tolerance-deg 2 \
    --skip-gimbal-check
restore_white_broker
require_recording_stack

echo "[3/5] Pick paper tissue once at the lowest point, then lift"
FORESTBRIDGE_PICK_STEPS=600 \
FORESTBRIDGE_FIXED_POST_GRASP_LIFT_JSON=/workspace/configs/act/paper_tissue_fixed_post_grasp_lift_v1.json \
FORESTBRIDGE_WHITE_WRIST_SHARED_DIR="$shared_wrist" \
  ./scripts/jetson_small_cup_prepare_pick.sh
require_recording_stack

echo "[4/5] Carry paper tissue from table work area -> sofa work area"
./scripts/jetson_small_cup_to_sofa.sh
require_recording_stack

echo "[5/5] Keep Gemini unchanged; extend fully, release once, and retract"
FORESTBRIDGE_SKIP_PLACE_GIMBAL=1 \
FORESTBRIDGE_FIXED_PLACE_JSON=/workspace/configs/act/paper_tissue_sofa_waiting_fixed_place_v1.json \
FORESTBRIDGE_WHITE_WRIST_SHARED_DIR="$shared_wrist" \
  ./scripts/jetson_small_cup_place.sh

echo "PAPER_TISSUE_SOFA_WORK_ROUND_TRIP_COMPLETE"
