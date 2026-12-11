#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$ROOT"
unset PYTHONPATH PYTHONHOME
exec "${ISAAC_PYTHON:-python3}" -u view_isaac.py "$@"
