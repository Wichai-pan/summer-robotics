#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_root"

source "$repo_root/scripts/forestbridge_operator_status.sh"

on_error() {
  forestbridge_operator_status_set \
    needs_assistance \
    "Pick-hold-place stopped; the arm may still be holding the cup"
}

on_interrupt() {
  on_error
  exit 130
}

trap on_error ERR
trap on_interrupt INT TERM

echo "[1/4] Verify the persistent white-board and Gemini brokers"
./scripts/jetson_small_cup_system_prepare.sh

echo "[2/4] Move Gemini to the fixed grasp/down pose and run the 500-step Pick policy"
FORESTBRIDGE_PICK_STEPS=500 \
  ./scripts/jetson_small_cup_prepare_pick.sh

forestbridge_operator_status_set holding "Holding the small cup for 10 seconds"
echo "[3/4] Hold the grasp for 10 seconds"
for remaining in 10 9 8 7 6 5 4 3 2 1; do
  echo "Hold: ${remaining}s remaining"
  sleep 1
done

echo "[4/4] Run Place at the same workspace; navigation and recording are disabled"
# Pick already put Gemini at the exact pose used by Place, so preserve it and
# avoid an unnecessary second gimbal command.
FORESTBRIDGE_SKIP_PLACE_GIMBAL=1 \
  ./scripts/jetson_small_cup_place.sh

trap - ERR INT TERM
forestbridge_operator_status_set idle "Pick-hold-place cycle complete"
echo "SMALL_CUP_PICK_HOLD_10S_PLACE_COMPLETE"
