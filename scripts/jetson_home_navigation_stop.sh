#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export FORESTBRIDGE_IMAGE="${FORESTBRIDGE_SLAM_IMAGE:-forestbridge-xlerobot:slam-humble}"

# Stop navigation/diagnostic sessions first, but never stop either persistent
# broker. The white broker may be holding a cup, and the Gemini broker should
# remain warm so a reset can immediately begin another workflow.
mapfile -t sessions < <(docker ps --format '{{.Names}}' | sed -n '/^forestbridge-session-/p')
ordinary_sessions=()
broker_sessions=()
gemini_broker_sessions=()
for session in "${sessions[@]}"; do
  role="$(docker inspect --format '{{index .Config.Labels "forestbridge.session.role"}}' "$session")"
  command_json="$(docker inspect --format '{{json .Config.Cmd}}' "$session")"
  if [[ "$role" == "white-board-broker" ]]; then
    broker_sessions+=("$session")
  elif [[ "$role" == "gemini-rgbd-broker" || "$command_json" == *'gemini_rgbd_broker_container.sh'* ]]; then
    # The command check also preserves a broker started before the dedicated
    # session-role label was introduced.
    gemini_broker_sessions+=("$session")
  else
    ordinary_sessions+=("$session")
  fi
done
if ((${#ordinary_sessions[@]})); then
  docker stop --time 10 "${ordinary_sessions[@]}" >/dev/null
fi
if ((${#gemini_broker_sessions[@]})); then
  echo "Gemini RGB-D broker preserved: ${gemini_broker_sessions[*]}"
fi

if ((${#broker_sessions[@]})); then
  ((${#broker_sessions[@]} == 1)) || {
    echo "Multiple white-board brokers are running; use the 12 V cutoff." >&2
    exit 1
  }
  stop_output="$("$repo_root/scripts/jetson_robot_exec.sh" -- \
    python3 tools/white_board_client.py \
    --socket /data/runtime/forestbridge-white-board.sock \
    stop-base-active)"
  printf '%s\n' "$stop_output"
  if [[ "$stop_output" == *'"holding": true'* && "$stop_output" == *'"arm_enabled": true'* ]]; then
    echo "Base stopped through broker; white arm hold was preserved."
  elif [[ "$stop_output" == *'"state": "IDLE"'* && "$stop_output" == *'"arm_enabled": false'* ]]; then
    echo "Base stop complete; no active carry mission and white arm torque is already released."
  else
    echo "Base stop request completed; inspect the broker state above before approaching the robot."
  fi
else
  "$repo_root/scripts/jetson_robot_exec.sh" --white -- \
    python3 tools/base_emergency_stop.py
fi
