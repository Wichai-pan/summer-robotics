#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
echo "This compatibility entry now runs the black-arm J1-J6 test window."
exec "$script_dir/jetson_telegrip_black_j1_j6_window.sh" "$@"
