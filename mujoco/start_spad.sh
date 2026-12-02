#!/bin/bash
# 启动 MuJoCo、robot_state_publisher 和 MoveIt。
# 终端保持运行，测量程序在另一个终端连接这些 ROS 服务。
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec "$here/env.sh" ros2 launch "$here/spad_moveit.launch.py" "$@"
