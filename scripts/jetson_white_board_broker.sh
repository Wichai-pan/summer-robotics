#!/usr/bin/env bash
set -euo pipefail

# Keep this foreground process alive for the whole Pick -> navigation -> Place
# mission. It is the only process allowed to open the shared white controller.
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
socket_path="${FORESTBRIDGE_WHITE_BOARD_SOCKET:-/data/runtime/forestbridge-white-board.sock}"

exec "$repo_root/scripts/jetson_robot_exec.sh" --white --session-role white-board-broker -- \
  python3 tools/white_board_broker.py \
  --socket "$socket_path" \
  "$@"
