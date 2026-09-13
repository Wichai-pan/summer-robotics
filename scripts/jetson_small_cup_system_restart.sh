#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_root"

status_output="$(./scripts/jetson_white_board_status.sh 2>&1)" || {
  printf '%s\n' "$status_output" >&2
  echo "Cannot safely restart: white-board broker status is unavailable." >&2
  exit 1
}

read -r state holding arm_enabled < <(
  python3 -c '
import json, sys
text = sys.stdin.read()
start = text.find("{")
if start < 0:
    raise SystemExit("white-board status output contains no JSON")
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
  echo "Refusing to restart brokers while the arm may be holding or enabled." >&2
  echo "First place the load safely, or support the arm and run jetson_small_cup_reset_torque.sh." >&2
  exit 1
fi

mapfile -t sessions < <(docker ps --format '{{.Names}}' | sed -n '/^forestbridge-session-/p')
broker_sessions=()
for session in "${sessions[@]}"; do
  role="$(docker inspect --format '{{index .Config.Labels "forestbridge.session.role"}}' "$session" 2>/dev/null || true)"
  command_json="$(docker inspect --format '{{json .Config.Cmd}}' "$session" 2>/dev/null || true)"
  if [[ "$role" == "white-board-broker" || "$role" == "gemini-rgbd-broker" || \
        "$command_json" == *"white_board_broker.py"* || \
        "$command_json" == *"gemini_rgbd_broker_container.sh"* ]]; then
    broker_sessions+=("$session")
  fi
done

if ((${#broker_sessions[@]})); then
  echo "Stopping existing brokers: ${broker_sessions[*]}"
  docker stop --time 10 "${broker_sessions[@]}" >/dev/null
fi

# Allow the foreground wrappers to release their device locks after Docker exits.
sleep 2

echo "Starting and verifying both brokers"
./scripts/jetson_small_cup_system_prepare.sh
echo "SMALL_CUP_SYSTEM_RESTARTED"
