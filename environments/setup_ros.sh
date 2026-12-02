#!/bin/bash
# Compatibility entry: validate installed system ROS; never create a venv.
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    echo '请直接执行 setup_ros.sh，不要 source。' >&2
    return 2
fi
exec "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/run.sh" ros --check
