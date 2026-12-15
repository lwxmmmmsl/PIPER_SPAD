# MuJoCo 仿真

本目录只保留一条主流程：准备模型 → 启动 MuJoCo/MoveIt → 执行测量。
ROS 使用系统 ROS 2 Humble；YOLO、植物转换和图像处理使用独立 perception 环境。

主要文件：

- `prepare_measurement.sh`：根据配置生成植物、SPAD 和测量场景；不启动仿真。
- `start_spad.sh`：启动 MuJoCo、robot_state_publisher 和 MoveIt，终端必须保持运行。
- `run_measurement.sh`：执行视觉、目标姿态、MoveIt 规划、夹爪动作和结果保存。

## MoveIt 参数分离

仿真读取 `mujoco/config/moveit.json`；真机读取
`config/real_robot/moveit.json`。真机测量配置不再复制 MoveIt 参数。两者相互独立：修改仿真文件中的
`velocity_scale`、`acceleration_scale` 或 `operation_timeout_s` 不会改变真机运动参数。
真机速度请谨慎修改，建议先低速空载验证。

机器人和 SPAD 的固定安装关系现在来自 `config/robot_installation.json` 选中的
`assets/robots/piper_spad/robot_*.urdf`。`prepare_measurement.sh` 一次生成
`mujoco/models/spad/left`、`right` 以及对应的
`mujoco/models/measurement/left`、`right`；切换 `active_variant` 后不需要重新生成，
运行时会直接选择对应子目录。只有植物、相机或场景配置变化时才需要重新准备场景。
`spad_mount_*.json` 仍提供缩放、碰撞和初始状态等仿真参数，但不再覆盖资产 URDF 中的
`spad_body_fixed` 位姿。
- `scripts/measurement_config.py`：唯一的配置读取和相机标定入口。
- `scripts/run_measurement.py`：测量主流程；仿真与真机共用同一套目标和夹爪顺序。

```bash
./mujoco/prepare_measurement.sh
DISPLAY=:1 ./mujoco/run_measurement.sh --launch-sim --count 1 --output runs/measurement-001
```

复现真机相机位姿并使用直接位置控制（仅仿真调试）：

```bash
DISPLAY=:1 ./mujoco/run_measurement.sh --launch-sim \
  --calib calibration/azure-eye-to-hand-05/result.json \
  --debug-direct-position --count 1 --output runs/direct-position-001
```

`--debug-direct-position` 会启动 MuJoCo 的 Cartesian motion controller，直接发布每个目标的 `PoseStamped`。该模式不启动 `move_group`，不调用 MoveIt IK、规划场景、碰撞检查或 OMPL；仍等待 Cartesian 位姿反馈、执行夹爪动作和记录视频。它只适用于仿真，不能用于真机，也不绕过 MuJoCo 控制器本身的关节限位/动力学。

- [测量、参数与调试](MEASUREMENT.md)
- [SPAD模型与MoveIt接入](SPAD_MOVEIT.md)
- [环境迁移](../environments/README.md)

仅做模型预览也使用 `start_spad.sh`，但预览和测量不能同时占用同一 ROS domain。
真实机器人使用 `real_robot` 入口，不读取本目录的控制配置。
