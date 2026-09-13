#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$repo_root/scripts/forestbridge_task_preview_env.sh"
source "$repo_root/scripts/forestbridge_broker_task_guard.sh"
export FORESTBRIDGE_IMAGE="${FORESTBRIDGE_SLAM_IMAGE:-forestbridge-xlerobot:slam-humble}"

trap forestbridge_broker_task_guard_end EXIT
forestbridge_broker_task_guard_begin

robot_device_args=(--host-network)
using_white_board_broker=false
skip_gimbal_check=false
for argument in "$@"; do
  if [[ "$argument" == "--white-board-socket" ]]; then
    using_white_board_broker=true
  elif [[ "$argument" == "--skip-gimbal-check" ]]; then
    skip_gimbal_check=true
  fi
done
if [[ "$skip_gimbal_check" != true ]]; then
  robot_device_args+=(--black)
fi
if [[ "$using_white_board_broker" != true ]]; then
  robot_device_args+=(--white)
fi

"$repo_root/scripts/jetson_robot_exec.sh" \
  "${robot_device_args[@]}" --interactive -- \
  bash scripts/slam_nav2_supervised_execute_container.sh \
    --external-camera "$@"
