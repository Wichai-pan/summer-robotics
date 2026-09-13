#!/usr/bin/env bash
set -euo pipefail

# In direct mode this exposes the white controller. In carry-broker mode the
# broker already owns that controller, so this container maps only Gemini and
# the black gimbal board and sends wheel commands over /data/runtime.
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$repo_root/scripts/forestbridge_task_preview_env.sh"
source "$repo_root/scripts/forestbridge_task_guard.sh"
export FORESTBRIDGE_IMAGE="${FORESTBRIDGE_SLAM_IMAGE:-forestbridge-xlerobot:slam-humble}"

trap forestbridge_task_guard_end EXIT
forestbridge_task_guard_begin
device_args=(--gemini --black)
for argument in "$@"; do
  if [[ "$argument" == "--white-board-socket" ]]; then
    broker_mode=true
    break
  fi
done
if [[ "${broker_mode:-false}" != true ]]; then
  device_args+=(--white)
fi
"$repo_root/scripts/jetson_slam_exec.sh" \
  "${device_args[@]}" --interactive -- \
  bash scripts/slam_nav2_supervised_execute_container.sh "$@"
