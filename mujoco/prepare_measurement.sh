#!/bin/bash
# 重建植物、SPAD安装模型和带相机的测量场景。
# 该脚本只负责准备文件，不启动仿真；--config/--calib 必须和运行时一致。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
for variant in left right; do
  PIPER_SPAD_VARIANT="$variant" "$root/mujoco/env.sh" /usr/bin/python3 "$root/mujoco/scripts/build_spad_model.py" --variant "$variant"
done
"$root/environments/run.sh" perception -- python "$root/mujoco/scripts/convert_plant.py" "$@"
for variant in left right; do
  PIPER_SPAD_VARIANT="$variant" /usr/bin/python3 "$root/mujoco/scripts/build_measurement_scene.py" "$@"
done
exe=${PIPER_SPAD_MUJOCO_EXEC:-$root/../agilex_arm/agilex_arm_mujoco/simulate/build/agilex_mujoco}
native=$(cd -- "$(dirname -- "$exe")/../mujoco" && pwd)
libs=("$native"/lib/libmujoco.so.*)
mkdir -p "$root/mujoco/build"
g++ -std=c++17 -O2 "$root/mujoco/scripts/render_video.cc" -I"$native/include" "${libs[0]}" -Wl,-rpath,"$native/lib" -lEGL -o "$root/mujoco/build/render_video"
