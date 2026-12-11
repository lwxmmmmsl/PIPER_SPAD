#!/bin/bash
set -euo pipefail
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    echo '请执行脚本，不要 source。' >&2
    return 2
fi
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
conda_bin=${PIPER_SPAD_CONDA_BIN:-$(command -v conda || true)}
if [[ -z "$conda_bin" ]]; then
    echo '找不到 conda；请先安装 Conda，或设置 PIPER_SPAD_CONDA_BIN。' >&2
    exit 1
fi
prefix=${PIPER_SPAD_PERCEPTION_PREFIX:-$root/.conda/perception}
if [[ -e "$prefix" ]]; then
    echo "目标目录已存在，不覆盖：$prefix" >&2
    exit 1
fi
"$conda_bin" create --prefix "$prefix" --override-channels -c conda-forge python=3.10 pip -y
export PYTHONNOUSERSITE=1
unset PYTHONHOME PYTHONPATH
"$prefix/bin/python" -m pip install torch==2.6.0 torchvision==0.21.0 --index-url https://download.pytorch.org/whl/cpu
if [[ -f "$root/environments/perception.lock.txt" ]]; then
    "$prefix/bin/python" -m pip install --index-url https://pypi.org/simple -r "$root/environments/perception.lock.txt"
else
    "$prefix/bin/python" -m pip install --index-url https://pypi.org/simple -r "$root/environments/perception.requirements.txt"
fi
"$prefix/bin/python" -m pip check
