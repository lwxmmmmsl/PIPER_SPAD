#!/bin/bash
# Execute a command in system ROS + the user's MuJoCo overlay; no Conda/venv.
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then echo '请执行 env.sh，不要 source' >&2; return 2; fi
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
workspace=${PIPER_SPAD_MUJOCO_WS:-$root/../agilex_arm/agilex_ws}
exec env -i HOME="$HOME" USER="${USER:-user}" LANG="${LANG:-C.UTF-8}" DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" PATH=/usr/bin:/bin:/usr/sbin:/sbin ROS_DOMAIN_ID="${PIPER_SPAD_ROS_DOMAIN_ID:-91}" PIPER_SPAD_ROS_DOMAIN_ID="${PIPER_SPAD_ROS_DOMAIN_ID:-91}" ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$root/runs/mujoco-ros-logs" PIPER_SPAD_MUJOCO_EXEC="${PIPER_SPAD_MUJOCO_EXEC:-$root/../agilex_arm/agilex_arm_mujoco/simulate/build/agilex_mujoco}" PIPER_SPAD_SCENE="${PIPER_SPAD_SCENE:-spad}" PIPER_SPAD_DIRECT_POSITION="${PIPER_SPAD_DIRECT_POSITION:-0}" PIPER_SPAD_ROOT="$root" PIPER_SPAD_MUJOCO_WS="$workspace" /bin/bash --noprofile --norc -c '
set -e
source /opt/ros/humble/setup.bash
if [[ -f "$PIPER_SPAD_ROOT/../piper_ros/install/local_setup.bash" ]]; then source "$PIPER_SPAD_ROOT/../piper_ros/install/local_setup.bash"; fi
source "$PIPER_SPAD_MUJOCO_WS/install/local_setup.bash"
export PYTHONPATH="$PIPER_SPAD_ROOT/common/src:$PIPER_SPAD_ROOT/ros2/src:${PYTHONPATH:-}"
exec "$@"
' piper-mujoco "$@"
