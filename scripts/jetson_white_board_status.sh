#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
socket_path="${FORESTBRIDGE_WHITE_BOARD_SOCKET:-/data/runtime/forestbridge-white-board.sock}"

exec "$repo_root/scripts/jetson_robot_exec.sh" -- \
  python3 tools/white_board_client.py --socket "$socket_path" status
