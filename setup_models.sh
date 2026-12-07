#!/usr/bin/env bash
set -euo pipefail
ROOT="$(pwd)"
python3 "$ROOT/scripts/prepare_models.py"
export GAZEBO_MODEL_PATH="$ROOT/models"
echo "GAZEBO_MODEL_PATH includes $ROOT/models"
echo "Keep this shell open while launching Gazebo."
