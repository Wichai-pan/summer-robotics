#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_root"
source "$repo_root/scripts/forestbridge_operator_status.sh"
forestbridge_operator_status_set preparing "Starting full pickup and return cycle"
trap 'forestbridge_operator_status_set needs_assistance "Full workflow stopped or failed"' ERR

echo "[1/4] Prepare Gemini, Pick, and acquire the carry mission"
./scripts/jetson_small_cup_prepare_pick.sh

echo "[2/4] Set Gemini navigation pose and move table -> sofa"
./scripts/jetson_small_cup_to_sofa.sh

echo "[3/4] Set Gemini navigation pose and move sofa -> table"
./scripts/jetson_small_cup_to_table.sh

echo "[4/4] Set Gemini place pose and run Place"
./scripts/jetson_small_cup_place.sh

echo "SMALL_CUP_FULL_CYCLE_COMPLETE"
forestbridge_operator_status_set idle "Full workflow complete"
