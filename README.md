# PIPER_SPAD

[![Platform](https://img.shields.io/badge/platform-Ubuntu%2022.04-orange)](https://releases.ubuntu.com/22.04/)
[![ROS](https://img.shields.io/badge/ROS-2%20Humble-blue)](https://docs.ros.org/en/humble/)
[![Simulation](https://img.shields.io/badge/simulation-MuJoCo-green)](https://mujoco.org/)

PIPER 搭载 SPAD 叶片测量系统，包含 MuJoCo 仿真、ROS 2 真机控制、RGB-D 感知、叶片目标计算和读数采集流程。

项目的核心测量顺序由 `common/` 统一实现，仿真和真机只替换硬件适配层：

```text
sleep
→ 夹爪闭合 3 秒并张开
→ RGB-D + YOLO 只检测一次
→ 按检测顺序选择叶片
→ MoveIt IK/规划到 approach
→ 插入目标位置
→ 闭合夹爪 3 秒并张开
→ retreat
→ readout 采集 15 帧并执行 OCR（可选 Qwen 后备）
→ 下一个叶片
→ 全部完成后回 sleep
```

> 当前项目不包含 Isaac Lab。大型模型、权重和运行产物不应直接提交到 Git；权重通过本地 `models/weights/` 或外部制品存储提供。

## 目录

- [项目状态](#项目状态)
- [目录结构](#目录结构)
- [外部工作区与 Git 子模块](#外部工作区与-git-子模块)
- [环境](#环境)
- [快速开始](#快速开始)
- [配置重点](#配置重点)
- [调试输出](#调试输出)
- [测试](#测试)
- [模型、权重和许可证](#模型权重和许可证)
- [安全提示](#安全提示)

## 项目状态

- MuJoCo 单叶片及多阶段流程：已实现并有自动化测试。
- ROS 2 Humble 真机适配：已实现官方 Piper topic/action bridge，需在实际硬件上继续验收。
- Azure Kinect RGB-D：支持真实采集和手眼标定结果输入。
- YOLO 叶片分割：支持 Ultralytics segmentation 权重。
- OCR：支持 SVTR-LCNet；可在配置中启用 Qwen 图像识别后备。
- 真实 SPAD 数值：必须以实际 OCR 结果为准；失败帧会保留在运行目录中。

## 目录结构

```text
PIPER_SPAD/
├── common/                 # 仿真和真机共用的测量状态机
├── perception/             # YOLO、深度几何、OCR
├── ros2/                   # ROS 2 运动适配和官方 topic/action bridge
├── real_robot/             # 真机启动、标定、视觉采集
├── mujoco/                 # MuJoCo 场景、模型转换和仿真入口
├── config/                 # 感知、OCR、真机配置
├── calibration/            # Azure Kinect 手眼标定结果
├── assets/                 # 植物、SPAD 和其他本地资源
├── models/                 # 模型清单和本地权重目录
├── environments/           # ROS/perception 环境隔离入口
├── tools/                  # 感知和资源检查工具
├── tests/                  # 单元测试和流程测试
├── debug/                  # 单图 OCR、模板匹配、Qwen 调试脚本
└── runs/                   # 运行产物（不提交）
```

## 外部工作区与 Git 子模块

ROS 驱动、RealSense 驱动和 MuJoCo 工作区通过 Git submodule 管理，统一放在 `external/src/`。这样主项目只记录外部仓库的提交指针，不复制外部源码，也不会提交 `build/`、`install/`、日志或模型权重。

首次克隆推荐直接初始化全部子模块：

```bash
git clone --recurse-submodules git@github.com:lwxmmmmsl/PIPER_SPAD.git
cd PIPER_SPAD
```

已有克隆执行：

```bash
git submodule sync --recursive
git submodule update --init --recursive
```

当前子模块：

| 路径 | 用途 |
| --- | --- |
| `external/src/piper_ros` | AgileX Piper ROS 2 驱动 |
| `external/src/realsense-ros` | Intel RealSense ROS 2 驱动 |
| `external/src/agilex_ws` | AgileX MuJoCo/ROS 工作区 |
| `external/src/agilex_arm_mujoco` | AgileX MuJoCo 仿真源码 |

### ROS 2 Piper 工作区

官方仓库：`git@github.com:agilexrobotics/piper_ros.git`

子模块路径：`external/src/piper_ros/`。

```bash
git submodule update --init --recursive
cd external
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/local_setup.bash
```

使用其他路径时设置：

```bash
export PIPER_SPAD_PIPER_ROS_WS=/path/to/piper_ros
```

默认环境脚本会优先使用 `PIPER_SPAD_PIPER_ROS_WS`，否则使用项目同级的 `../piper_ros`；当前子模块布局下请设置为 `$PWD/external/src/piper_ros`。

本项目使用的 Piper 驱动包含一个本地小补丁：
`src/piper/piper/piper_ctrl_single_node.py` 增加 ROS 参数
`enable_gripper_on_enable`。将它设为 `false` 时，机械臂使能阶段不会主动闭合夹爪；后续显式夹爪命令仍然有效。若使用官方上游原版，启动命令中的该参数会被拒绝或不起作用，请先把补丁同步到子模块并重新编译：

```bash
./tools/setup_piper_ros_gripper_enable.sh
```

如果使用当前子模块路径，执行：

```bash
./tools/setup_piper_ros_gripper_enable.sh --piper-ros external/src/piper_ros
```

只修改源码、不编译可使用 `--no-build`，但正式启动前仍必须重新编译。

真机启动示例：

```bash
ros2 run piper piper_single_ctrl --ros-args \
  -p auto_enable:=true -p enable_gripper_on_enable:=false \
  -p gripper_exist:=true -p gripper_val_mutiple:=1
```

该修改位于外部 `piper_ros` 工作区；本仓库用 `patches/piper_ros_enable_gripper_on_enable.patch` 固定补丁内容，不把外部工作区源码复制进来。

### MuJoCo 工作区

MuJoCo 依赖 AgileX 的 ROS workspace 和已编译的 simulator。当前脚本支持：

```bash
export PIPER_SPAD_MUJOCO_WS=/absolute/path/to/agilex_ws
export PIPER_SPAD_MUJOCO_EXEC=/absolute/path/to/agilex_mujoco
```

当前子模块布局下设置：

```bash
export PIPER_SPAD_MUJOCO_WS="$PWD/external/src/agilex_ws"
export PIPER_SPAD_MUJOCO_EXEC="$PWD/external/src/agilex_arm_mujoco/simulate/build/agilex_mujoco"
```

MuJoCo 二进制不提交到 Git，必须在本机按外部仓库说明编译。主项目只保存启动脚本和配置，不复制外部 `build/`、`install/` 或 ROS 日志。

> 注意：本仓库的 MuJoCo 入口是适配层，不会替外部仓库自动下载或编译 simulator。路径和编译版本不一致时，请先检查 `mujoco/README.md`。

## 环境

系统要求：Ubuntu 22.04、ROS 2 Humble、MoveIt 2、Python 3、Conda（仅 perception 环境）。

```bash
./environments/run.sh ros --check
./environments/run.sh perception --check
./environments/create_perception.sh  # 新机器创建 perception 环境
```

环境入口说明见 [environments/README.md](environments/README.md)。

## 快速开始

### 无硬件流程测试

```bash
/usr/bin/python3 tools/run_mock.py --count 2
```

### MuJoCo 仿真

```bash
git submodule update --init --recursive
export PIPER_SPAD_MUJOCO_WS=/absolute/path/to/agilex_ws
export PIPER_SPAD_MUJOCO_EXEC=/absolute/path/to/agilex_mujoco
./mujoco/prepare_measurement.sh
DISPLAY=:1 ./mujoco/run_measurement.sh --launch-sim --count 1 --output runs/measurement-001
```

详细说明见 [mujoco/README.md](mujoco/README.md) 和 [mujoco/MEASUREMENT.md](mujoco/MEASUREMENT.md)。

### 真机测量

真机需要三个终端：Azure Kinect 或 RealSense、官方 Piper 驱动、项目测量流程。先编译并 source 外部 ROS 工作区：

```bash
source /opt/ros/humble/setup.bash
cd external
colcon build --symlink-install
source install/local_setup.bash
cd ..
```

然后运行：

```bash
PIPER_SPAD_ROS_DOMAIN_ID=0 PIPER_SPAD_ROS_LOCALHOST_ONLY=0 \
./environments/run.sh ros -- python real_robot/scripts/run_measurement.py \
  --config config/real_robot/measurement.json --count 1 \
  --output runs/real-$(date +%Y%m%d-%H%M%S)
```

真机标定和三终端启动说明见 [real_robot/README.md](real_robot/README.md) 和 [calibration/README.md](calibration/README.md)。

## 配置重点

- `config/real_robot/measurement.json`：真机执行、相机采集、TCP 偏置、readout 帧数；修改 `camera_profile` 即可切换 Kinect/D435i。
- `config/robot_installation.json`：真机和 MuJoCo 共用的 SPAD 安装、TCP 偏置和坐标变换配置；`active_variant` 只能填写 `left` 或 `right`。其中 `target_position_offset_base_m` 是深度相机目标点误差补偿，单位米，按机械臂 `base_link` 坐标系的 `[x,y,z]` 添加到视觉目标点；默认 `[0,0,0]`。
- `camera_profile`：选择 `azure_kinect` 或 `realsense_d435i`；两台相机必须分别标定。
- `config/real_robot/camera_profiles.json`：两台相机的 RGB、对齐深度和 CameraInfo 主题。
- `config/ocr.local.yaml`：OCR ROI、模型路径和可选 Qwen 配置。不要把 API key 提交到 Git。
- `mujoco/config/measurement.json`：植物位置、旋转、相机和仿真测量参数。
- `models/manifest.json`：YOLO/OCR 权重路径和 SHA256。
- `calibration/*/result.json`：相机到机器人基座的手眼标定结果。

项目配置中的仓库内文件统一使用相对项目根目录的路径；启动脚本加载配置后才解析为绝对路径。只有外部工作区使用环境变量指定，例如 `PIPER_SPAD_PIPER_ROS_WS`、`PIPER_SPAD_MUJOCO_WS` 和 `PIPER_SPAD_MUJOCO_EXEC`。运行目录中的诊断 JSON 可能记录解析后的绝对路径，但 `runs/` 不属于源代码。

## 调试输出

每次运行输出到独立目录：

```text
events.jsonl       # 状态机、IK、MoveIt、执行反馈
summary.json       # 总体状态和失败原因
vision/             # RGB-D、分割结果、目标坐标
readout/            # readout 阶段保存的 15 帧和 OCR 日志
measurements.csv    # 测量记录
control.log         # MoveIt/bridge 日志
```

单图 OCR 调试：

```bash
./environments/run.sh perception -- python debug/ocr_image.py --image /path/to/image.png
```

模板匹配 + OCR 双重验证：

```bash
./environments/run.sh perception -- python debug/template_ocr.py \
  --image /path/to/image.png --roi X Y W H --output debug/template_result
```

## 测试

```bash
python3 -m unittest discover -s tests -p 'mujoco_measurement.py'
python3 -m unittest tests/test_measurement_sequence.py
python3 -m unittest tests/official_protocol.py
```

测试不需要真实机器人，但真实部署仍需单独验证相机标定、TCP 安装、驱动反馈和机械臂安全边界。

## 模型、权重和许可证

模型权重位于本地 `models/weights/`，该目录默认被 Git 忽略。植物、SPAD 网格、YOLO 权重和 OCR 模型的授权由使用者负责确认；详细说明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。

## 安全提示

真机运行前必须确认急停可用、夹爪安装牢固、TCP 偏置正确、相机标定有效，并确保只有一个控制节点向 Piper 发布命令。任何未验证的姿态或碰撞设置都不应直接用于无人值守运行。

## 贡献与问题反馈

提交问题时请附上：运行命令、配置文件（去除 API key）、`summary.json`、相关 `events.jsonl` 片段和软件版本。不要上传真实 API key、相机原始数据、机器人序列号或包含个人信息的运行录像。
