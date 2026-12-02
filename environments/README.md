# 环境与迁移

只保留两个Python环境。MuJoCo与真机都使用系统ROS；视觉和模型转换使用独立perception。不要在系统ROS中激活Conda。

| 用途 | 入口 | Python |
| --- | --- | --- |
| 真机ROS / 共用控制 | `./environments/run.sh ros -- …` | `/usr/bin/python3`，Humble |
| MuJoCo ROS | `./mujoco/env.sh …` | 系统Python，额外加载agilex_ws |
| YOLO/OCR/植物转换 | `./environments/run.sh perception -- …` | `.conda/perception` |

```bash
./environments/run.sh ros --check
./environments/run.sh perception --check
./environments/create_perception.sh  # 仅新机器/尚不存在的环境
```

perception新增 `trimesh==4.5.1`，用于glTF节点/材质转换。现有环境升级：
```bash
./environments/run.sh perception -- python -m pip install trimesh==4.5.1
```

迁移步骤：

1. 安装Ubuntu22.04、ROS2 Humble及MoveIt、系统NumPy/SciPy/Pillow/PyYAML、cv_bridge（如采集工具使用）、编译工具、FFmpeg和EGL开发包。
2. 在相邻目录安装并编译 `piper_ros`；MuJoCo还需相邻 `agilex_arm/agilex_ws` 与 `agilex_arm_mujoco/simulate`。不要复制旧build/install。
3. 安装Conda后运行create_perception.sh；配置 `PIPER_SPAD_CONDA_BIN` / `PIPER_SPAD_CONDA_SH` / `PIPER_SPAD_PERCEPTION_PREFIX` 可覆盖默认路径。不会复用外部env_perception。
4. 复制自行授权的资源和权重，更新assets/manifest.json、models/manifest.json及mujoco/config中的路径，运行tools/verify_resources.py。
5. `./mujoco/prepare_measurement.sh` 重建模型，然后运行仿真。
6. 真机单独填写config/real_robot/measurement.json，并完成真实标定和控制器验收。不要复制仿真的碰撞绕过配置。

真机驱动工作区可用 `PIPER_SPAD_PIPER_ROS_WS` 覆盖；仿真使用 `PIPER_SPAD_MUJOCO_WS` 和 `PIPER_SPAD_MUJOCO_EXEC`。源码和文档已不依赖Isaac；外部已安装的旧环境未删除。

ROS发现设置：默认 `ROS_LOCALHOST_ONLY=1`。连接现有 `ROS_LOCALHOST_ONLY=0` 的相机/机械臂时，启动命令前加 `PIPER_SPAD_ROS_LOCALHOST_ONLY=0`，并通过 `PIPER_SPAD_ROS_DOMAIN_ID` 匹配驱动域号。
