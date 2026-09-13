#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
data_root="${FORESTBRIDGE_DATA_ROOT:-/home/jetsonl7/robot-data}"
runtime_dir="$data_root/runtime"
white_log="$runtime_dir/forestbridge-white-board-broker.log"
gemini_log="$runtime_dir/forestbridge-gemini-broker-launch.log"
gemini_ready="$runtime_dir/forestbridge-gemini-broker.ready"
gemini_shared="${FORESTBRIDGE_GEMINI_SHARED_DIR:-/dev/shm/forestbridge-gemini}"

cd "$repo_root"
mkdir -p "$runtime_dir"
source "$repo_root/scripts/forestbridge_operator_status.sh"
forestbridge_operator_status_set preparing "Starting shared robot services"
trap 'forestbridge_operator_status_set needs_assistance "System preparation stopped or failed"' ERR

container_exists() {
  local wanted_role="$1"
  local command_marker="$2"
  local container role command_json

  while IFS= read -r container; do
    [[ -n "$container" ]] || continue
    role="$(docker inspect --format '{{index .Config.Labels "forestbridge.session.role"}}' "$container" 2>/dev/null || true)"
    command_json="$(docker inspect --format '{{json .Config.Cmd}}' "$container" 2>/dev/null || true)"
    if [[ "$role" == "$wanted_role" || "$command_json" == *"$command_marker"* ]]; then
      return 0
    fi
  done < <(docker ps --format '{{.Names}}' | sed -n '/^forestbridge-session-/p')
  return 1
}

white_ready() {
  ./scripts/jetson_white_board_status.sh >/dev/null 2>&1
}

gemini_ready() {
  local now frame_mtime age
  [[ -s "$gemini_ready" && -s "$gemini_shared/latest.jpg" && -s "$gemini_shared/latest.json" ]] || return 1
  now="$(date +%s)"
  frame_mtime="$(stat -c %Y "$gemini_shared/latest.json" 2>/dev/null || printf '0')"
  age=$((now - frame_mtime))
  ((age >= 0 && age <= 3))
}

wait_until() {
  local description="$1"
  local check_function="$2"
  local log_file="$3"
  local deadline=$((SECONDS + 45))

  until "$check_function"; do
    if ((SECONDS >= deadline)); then
      echo "$description did not become ready within 45 seconds." >&2
      tail -80 "$log_file" >&2 2>/dev/null || true
      return 1
    fi
    sleep 1
  done
}

echo "[1/2] White-board broker"
if white_ready; then
  echo "White-board broker is already ready; preserving it."
else
  if ! container_exists white-board-broker white_board_broker.py; then
    nohup ./scripts/jetson_white_board_broker.sh >"$white_log" 2>&1 </dev/null &
  fi
  wait_until "White-board broker" white_ready "$white_log"
  echo "White-board broker ready."
fi

echo "[2/2] Gemini RGB-D broker"
if gemini_ready; then
  echo "Gemini RGB-D broker is already ready; preserving it."
else
  if ! container_exists gemini-rgbd-broker gemini_rgbd_broker_container.sh; then
    nohup ./scripts/jetson_gemini_rgbd_broker.sh >"$gemini_log" 2>&1 </dev/null &
  fi
  wait_until "Gemini RGB-D broker" gemini_ready "$gemini_log"
  echo "Gemini RGB-D broker ready."
fi

echo "SMALL_CUP_SYSTEM_READY"
./scripts/jetson_white_board_status.sh
forestbridge_operator_status_set idle "Shared robot services are ready"
