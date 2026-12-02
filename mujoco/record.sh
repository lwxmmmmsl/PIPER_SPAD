#!/bin/bash
# 录制 MuJoCo 渲染画面，供 run_measurement.sh 后台调用。
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec "$here/env.sh" /usr/bin/python3 "$here/scripts/record_video.py" "$@"
