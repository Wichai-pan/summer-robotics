#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$repo_root/scripts/forestbridge_task_guard.sh"
export FORESTBRIDGE_TASK_GUARD_WAIT_S="${FORESTBRIDGE_TASK_GUARD_WAIT_S:-60}"
black_link="/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B3D043224-if00"
white_link="/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B3D040988-if00"

[[ -e "$black_link" ]] || {
  echo "Missing black arm: $black_link" >&2
  exit 2
}
[[ -e "$white_link" ]] || {
  echo "Missing white arm: $white_link" >&2
  exit 2
}
black_port="$(readlink -f "$black_link")"
white_port="$(readlink -f "$white_link")"

trap forestbridge_task_guard_end EXIT
forestbridge_task_guard_begin

"$repo_root/scripts/jetson_robot_exec.sh" \
  --black --white --interactive -- \
  env PYTHONPATH=/workspace/tools:/opt/lerobot/src \
  python3 tools/vr_dual_arm_control.py \
  --black-port "$black_port" \
  --white-port "$white_port" \
  "$@"
