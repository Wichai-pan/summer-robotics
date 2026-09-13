#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# Deliberately request no --black/--white/--ports-readonly device flags.  The
# container receives no robot serial device and the Python harness imports no
# LeRobot RobotInterface code.
exec "$repo_root/scripts/jetson_robot_exec.sh" -- \
  env PYTHONPATH=/workspace/external/telegrip \
  python3 /workspace/tools/telegrip_ik_ab_harness.py "$@"
