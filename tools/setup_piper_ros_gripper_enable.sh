#!/usr/bin/env bash
# 一键同步 Piper 驱动补丁，并可选重新编译 piper 包。
set -euo pipefail

if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    echo '请直接执行脚本，不要 source。' >&2
    exit 2
fi

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
PATCH_FILE="$ROOT/patches/piper_ros_enable_gripper_on_enable.patch"
if [[ -n "${PIPER_SPAD_PIPER_ROS_WS:-}" ]]; then
    PIPER_WS=$PIPER_SPAD_PIPER_ROS_WS
elif [[ -d "$ROOT/../piper_ros" ]]; then
    PIPER_WS="$ROOT/../piper_ros"
else
    PIPER_WS="$ROOT/external/src/piper_ros"
fi
BUILD=1

usage() {
    echo "用法: $0 [--piper-ros PATH] [--no-build]"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --piper-ros)
            [[ $# -ge 2 ]] || { echo '--piper-ros 需要路径' >&2; exit 2; }
            PIPER_WS=$2; shift 2 ;;
        --no-build)
            BUILD=0; shift ;;
        -h|--help)
            usage; exit 0 ;;
        *)
            echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
    esac
done

PIPER_WS=$(cd -- "$PIPER_WS" 2>/dev/null && pwd) || {
    echo "找不到 piper_ros 工作区: $PIPER_WS" >&2; exit 1;
}
TARGET="$PIPER_WS/src/piper/piper/piper_ctrl_single_node.py"
[[ -f "$PATCH_FILE" ]] || { echo "补丁不存在: $PATCH_FILE" >&2; exit 1; }
[[ -f "$TARGET" ]] || { echo "不是可识别的 piper_ros 工作区: $TARGET" >&2; exit 1; }

# 已应用时不重复修改；这样脚本可以反复执行。
if grep -q "enable_gripper_on_enable" "$TARGET" && grep -q "def enable_gripper" "$TARGET"; then
    echo "补丁已存在: $TARGET"
else
    git -C "$PIPER_WS" apply --check "$PATCH_FILE"
    git -C "$PIPER_WS" apply "$PATCH_FILE"
    echo "已应用补丁: $TARGET"
fi

if [[ "$BUILD" -eq 1 ]]; then
    [[ -f /opt/ros/humble/setup.bash ]] || { echo '找不到 ROS 2 Humble' >&2; exit 1; }
    cd "$PIPER_WS"
    # 只编译驱动包，不重编译整个工作区。
    source /opt/ros/humble/setup.bash
    colcon build --symlink-install --packages-select piper
    echo
    echo '编译完成。新终端启动驱动前执行：'
    echo "source /opt/ros/humble/setup.bash"
    echo "source $PIPER_WS/install/local_setup.bash"
else
    echo '已跳过编译；启动前必须重新编译 piper 包。'
fi
