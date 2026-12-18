# 真机：三个终端

代码结构保持简单：`run_measurement.py` 负责流程，`piper_spad_ros/real_backend.py`
负责真机适配，`execution.launch.py` 只启动 MoveIt 和桥接器，`run_vision.py` 只读相机。
调试时先看每次运行目录的 `events.jsonl`，再看 `control.log`；不要同时启动两个控制桥接器。

相机、官方机械臂驱动、测量流程各一个终端。第三个终端自动启动MoveIt、robot_state_publisher和项目桥接，不需要第四个终端。

## 终端1：相机（二选一）

### Azure Kinect

```bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
ros2 launch azure_kinect_ros_driver driver.launch.py
```

### RealSense D435i

```bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
source external/install/setup.bash
ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true enable_depth:=true align_depth.enable:=true
```

两种相机都输出同一套项目内部文件：`rgb.png`、`depth_m.npy` 和 `camera.json`。
运行前只需在 `config/real_robot/measurement.json` 修改：

```json
"camera_profile": "azure_kinect"
```

或：

```json
"camera_profile": "realsense_d435i"
```

RealSense 必须使用单独的手眼标定结果；不要复用 Azure Kinect 的 `T_base_cam`。
`camera_calibration_files` 已按 profile 分开配置，切换 `camera_profile` 后会自动选择对应标定文件；标定时使用 `config/calibration/realsense_d435i_apriltag.json`。

## SPAD 安装方式：left / right 安装模式

项目保留左指模型 `robot_left.urdf`，并提供右指模型 `robot_right.urdf`。右指模型的
`spad_body_fixed` 明确使用 `parent=link7`，相对于左指安装绕
`gripper_base` 的 Z 轴额外旋转 180°，测量口仍是 `spad_measurement_tip`。

生成或重新生成变体：

```bash
./tools/build_spad_variants.py
```

在统一配置 `config/robot_installation.json` 中切换：

```json
"active_variant": "right"
```

恢复默认安装：

```json
"active_variant": "left"
```

该文件同时驱动真机和 MuJoCo。两种方式都固定在右指 `link7`；
`right` 的 `tcp_offset_gripper_base_m` 为 `[-0.065, 0, 0.11]`，
`left` 为 `[0.05, 0, 0]`；右指的测量目标偏移也统一使用这一参数。
两种安装方式的额外 `mount_translation_m` 当前均为 `[0,0,0]`（米）；
需要重新标定安装位置时只修改统一配置中的这一项。
如果深度相机在基坐标系下存在固定的 XYZ 距离偏差，修改同一文件中的：

```json
"target_position_offset_base_m": [0.0, 0.0, 0.0]
```

三个数的单位是米，顺序为 `base_link` 的 `[x, y, z]`。该补偿只加到视觉计算的
测量目标点，并自动重新计算边缘到目标的方向和接近方向；它不会改变 SPAD 的
TCP 安装偏置。真机和 MuJoCo 使用同一参数。

如果 readout 姿态直接回 sleep 会碰到相机，可开启回程保护：

```json
"readout_to_sleep_via_joint1_offset": {
  "enabled": true,
  "joint1_delta_rad": -0.5
}
```

流程会先以 readout 关节目标为基准让 `joint1` 偏转 `-0.5 rad`，再发送原来的
sleep 关节目标。关闭 `enabled` 即恢复原流程。
右指变体的自动贴合面为世界坐标 `-Y` 表面，默认左指仍为世界坐标 `+Y` 表面。
右指测量目标使用 `gripper_base` 的 `-Y` 对齐叶片法向、`-X` 从边缘投影点指向目标；
目标偏移统一由 `tcp_offset_gripper_base_m` 提供，右指当前为 `[-0.065, 0, 0.11]` 米。
右指模式额外沿世界 `-Z` 平移 `0.076682142 m`，即缩放后 SPAD 本体 X 向长度
（约 `0.153364284 m`）的一半；该值与真机 URDF、MuJoCo 共用。

装配示意图：[SPAD 右指安装示意图](../docs/images/spad_right.svg)

![SPAD 右指安装示意图](../docs/images/spad_right.png)

这是几何预览，不代表真实 TCP 已重新标定。切换变体后必须重新核对
`spad_measurement_tip` 位置、相机目标、MoveIt 可达性和夹爪碰撞设置。

## 终端2：官方机械臂驱动

先退出旧的机械臂驱动，避免两个进程控制同一CAN。使用官方可执行程序，不使用会把控制输入重映射到joint_states的默认launch：

```bash
conda deactivate  # 当前没有激活Conda时跳过
source /opt/ros/humble/setup.bash
source "${PIPER_SPAD_PIPER_ROS_WS:-../piper_ros}/install/setup.bash"
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
ros2 run piper piper_single_ctrl --ros-args \
  -p can_port:=can0 -p auto_enable:=true -p enable_gripper_on_enable:=false \
  -p gripper_exist:=true -p gripper_val_mutiple:=1 --log-level warn
```

**auto_enable=true使能六轴；enable_gripper_on_enable=false禁止使能阶段发送夹爪指令。** 后续测量流程仍正常开合夹爪。该参数是本机 piper 驱动补丁，迁移后需同步修改并重新编译 piper 包；官方原版默认会闭爪。必须用夹爪倍率1。

在新机器或更新 `piper_ros` 后，可从项目根目录一键同步并编译补丁：

```bash
./tools/setup_piper_ros_gripper_enable.sh
```

## 设置 readout 位置

readout 是机械臂完成叶片测量后，用于观察 SPAD 屏幕的固定关节姿态。设置时不要启动测量流程，按以下步骤操作：

1. **启动官方机械臂驱动**（使用上面的“终端2”命令），确认机械臂已正常反馈并处于可安全拖动/控制状态。
2. **启动关节读取节点**：

   ```bash
   ros2 run piper piper_read_slave_joint --ros-args \
     -p can_port:=can0 -p gripper_exist:=true
   ```

3. 手动或通过控制命令将机械臂移动到期望的 readout 姿态，只读取一次关节数据：

   ```bash
   ros2 topic echo /joint_states sensor_msgs/msg/JointState --once
   ```

将输出中的 `joint1`～`joint6` 以及夹爪开度记录下来，填入
`config/real_robot/measurement.json` 的 `named_joint_targets.readout`。项目配置使用
`joint7` 和 `joint8` 表示两根夹指，通常令 `joint8 = -joint7`；不要把整段终端输出原样粘贴进 JSON。
设置完成后停止 `piper_read_slave_joint`，再启动相机和测量流程。sleep 姿态也可以用同样方法读取并填入 `named_joint_targets.sleep`。

## 终端3：测量流程

```bash
cd "$(git rev-parse --show-toplevel)"
PIPER_SPAD_ROS_DOMAIN_ID=0 PIPER_SPAD_ROS_LOCALHOST_ONLY=0 \
./environments/run.sh ros -- python real_robot/scripts/run_measurement.py \
  --config config/real_robot/measurement.json --count 1 \
  --output "runs/real-$(date +%Y%m%d-%H%M%S)"
```

### 真机可选：官方末端直控（不启动 MoveIt）

readout 和 sleep 关节目标现在位于统一配置 `config/robot_installation.json` 的
`left.readout_joint_targets`、`right.readout_joint_targets` 以及对应的
`sleep_joint_targets` 中。切换安装模式时会自动选择对应姿态，不再在
`config/real_robot/measurement.json` 中重复填写。

如果需要像仿真 debug 模式一样跳过 MoveIt，在同一个第三终端使用：

```bash
cd "$(git rev-parse --show-toplevel)"
PIPER_SPAD_ROS_DOMAIN_ID=0 PIPER_SPAD_ROS_LOCALHOST_ONLY=0 \
./environments/run.sh ros -- python real_robot/scripts/run_measurement.py \
  --direct-position --config config/real_robot/measurement.json --count 1 \
  --output "runs/real-direct-$(date +%Y%m%d-%H%M%S)"
```

该模式直接使用官方 `/pos_cmd`、`/end_pose_stamped` 和 `/joint_ctrl_single`，不启动 MoveIt 或项目桥接，也不做碰撞检查。默认命令仍使用 MoveIt；两种模式不要同时运行。

入口自动启动控制服务，等待实际反馈，再执行共用测量流程。退出时清理自己启动的MoveIt和桥接，不停止相机/官方驱动，也不自动失能。不要另行启动官方MoveIt demo或其他控制发布器。

真机 MoveIt 参数统一位于 `config/real_robot/moveit.json`；`measurement.json` 不再内嵌 MoveIt 配置。速度和加速度缩放会直接影响真实机械臂；仿真参数单独位于 `mujoco/config/moveit.json`。

`instrument_mount_left.json` 和 `instrument_mount_right.json` 是统一格式的安装记录，主要用于确认安装变体和检查文件存在；实际 TCP 偏置、URDF 和 MuJoCo 贴合参数由 `config/robot_installation.json` 统一驱动，不要在这两个记录文件中单独修改几何参数。

启动日志在本次输出目录的 `control.log`，测量记录在 `events.jsonl` / `summary.json`。`runtime_bridge.json` 和 `runtime_measurement.json` 保存此次控制配置。测量执行开关同时授权本次桥接，其他部署状态不自动修改；不需要单独编辑桥接开关。

外部已经管理MoveIt和桥接时可添加 `--external-control`；此时桥接启用配置仍需由外部管理。

## 接口与当前状态

- 官方驱动原始反馈：`/joint_states_single`，六关节加总开度gripper。
- 控制命令：`/joint_ctrl_single`，始终发送完整六轴及夹爪。
- 桥接反馈：`/piper/joint_states`，joint1..8；夹指是总开度的正负一半。
- `named_joint_targets` 配置readout和sleep，六轴走MoveIt关节目标，夹爪随后设置。用户指定目标不等于已经执行验证。
- 真机和仿真共用流程；真实OCR仍未接入，读数是明确标记的调试值。
- 当前相机外参精度问题仍存在。简化启动不等于完成标定或真实避碰验收；现有部署保护保留。

[相机标定](../calibration/README.md) · [只读视觉](VISION.md) · [空载实验](UNLOADED.md) · [环境迁移](../environments/README.md)

## RViz 中查看夹爪坐标和 SPAD TCP

不再依赖 MuJoCo 的 Interactive Marker。下面的节点只读取关节状态，并发布两个 TF：
`debug_gripper` 和 `debug_tcp`，不会发送任何运动命令。

仿真（使用仿真的 URDF）：

```bash
cd "$(git rev-parse --show-toplevel)"
./environments/run.sh ros -- python real_robot/scripts/publish_debug_frames.py \
  --urdf mujoco/models/measurement/right/robot.urdf \
  --joint-topic /joint_states
```

真机：

```bash
cd "$(git rev-parse --show-toplevel)"
./environments/run.sh ros -- python real_robot/scripts/publish_debug_frames.py \
  --joint-topic /piper/joint_states
```

再开 `rviz2`，Fixed Frame 设为 `base_link`，添加 `TF` 或两个 `Axes` 显示，选择
`debug_gripper`、`debug_tcp`。节点默认使用 `assets/robots/piper_spad/robot_left.urdf`；
仿真必须显式指定上面的 MuJoCo URDF。

坐标定义：`gripper_base` 原点是腕部夹爪基座中心；`+X` 指向夹指前方，
`+Y` 从左夹指（link7）指向右夹指（link8），`+Z = +X × +Y`。因此这是一
个右手坐标系。`debug_tcp` 是 URDF 中 SPAD 的 `spad_measurement_tip` 测量口坐标。

注意：当前模型把 SPAD 固定在右夹指 `link7` 上，所以夹爪开合时 TCP 会随右夹指
沿夹爪方向小幅移动；它相对 SPAD 本体是固定的，但不相对 `gripper_base` 严格固定。
若实物安装在不随夹指移动的位置，应把 URDF 的 SPAD 固定关节改为 `gripper_base`
（或提供实测固定变换），再用本节点核对两坐标系。

## MoveIt 失败日志

查看本次输出目录的 events.jsonl：

- MOVEIT_SCENE：场景物体名称、附着物体、OctoMap 数据大小和允许碰撞矩阵。视觉检测出的叶片目前不加入真机碰撞场景，因此没有基于分割结果的其他叶片碰撞检查；外部节点添加的障碍物仍保留。
- MOVEIT_IK_REQUEST / RESULT：法兰目标、工具目标、种子关节、旋转角、求解时限、返回码和耗时。
- MOVEIT_STATE_CHECK：状态有效性、关节值、碰撞双方名称、接触坐标和穿透深度。gripper_sweep 表示开合途中采样；diagnostic_solution 表示只用于诊断的解。
- MOVEIT_TCP_CHECK：工具实际位置/姿态误差及容差。
- MOVEIT_DIAGNOSTIC_IK：带碰撞 IK 失败后，再尝试不考虑碰撞的 IK，只诊断不执行。若得到解，再检查该解的碰撞；若仍无解，不能据此断言物理不可达。
- 返回 -31 表示在当前求解条件下未找到 IK 解，不等于已确认发生碰撞。诊断解的碰撞也不代表上一次搜索内部所有候选解的碰撞。

机械臂自身、SPAD及场景中其他障碍物的检查继续保留。旧日志未记录的碰撞对无法事后恢复。
