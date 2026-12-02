#!/bin/bash
# 执行完整测量流程。--launch-sim 时由程序自动拥有并清理仿真进程。
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export PIPER_SPAD_SCENE=measurement
exec "$here/env.sh" /usr/bin/python3 "$here/scripts/run_measurement.py" "$@"
