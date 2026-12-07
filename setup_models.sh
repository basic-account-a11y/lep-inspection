#!/usr/bin/env bash
set -euo pipefail
ROOT="$(pwd)"
python3 "$ROOT/scripts/prepare_models.py"
export GZ_SIM_RESOURCE_PATH="$ROOT/models"
echo "GZ_SIM_RESOURCE_PATH includes $ROOT/models"
