#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# The broker socket is intentionally not world-accessible on the host. Query it
# through the normal container wrapper, then strip the NVIDIA entrypoint banner
# and emit exactly one value suitable for command substitution.
status_output="$($repo_root/scripts/jetson_white_board_status.sh 2>&1)" || {
  printf '%s\n' "$status_output" >&2
  exit 1
}

python3 -c '
import json
import sys

text = sys.stdin.read()
start = text.find("{")
if start < 0:
    raise SystemExit("white-board status output contains no JSON")
status, _ = json.JSONDecoder().raw_decode(text[start:])
mission_id = status.get("mission_id")
if not isinstance(mission_id, str) or not mission_id:
    state = status.get("state")
    raise SystemExit(
        f"white-board broker has no active mission (state={state!r})"
    )
print(mission_id)
' <<<"$status_output"
