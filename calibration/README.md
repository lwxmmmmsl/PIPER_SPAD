# Azure Kinect + PIPER 眼在手外标定

相机固定不动，AprilTag牢固固定在末端。每次改变机械臂位置和朝向，**停稳后采样**；采样期间不要改变夹爪开度。

标签：`tagStandard41h12`，**ID 5**。每格5mm，整体9×9格；检测边界是5格，所以配置边长为 **0.025m**。请核实实际打印尺寸。

## 1. 启动相机和机械臂驱动

相机驱动终端：

```bash
ros2 launch azure_kinect_ros_driver driver.launch.py
```

如果标定 RealSense D435i，则改为：

```bash
ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true enable_depth:=true align_depth.enable:=true
```

机械臂驱动终端：

```bash
#export ROS_DOMAIN_ID=0
source "${PIPER_SPAD_PIPER_ROS_WS:-../piper_ros}/install/setup.bash"
ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 ros2 run piper piper_single_ctrl --ros-args \
  -p can_port:=can0 -p auto_enable:=false -p enable_gripper_on_enable:=false \
  -p gripper_exist:=true -p gripper_val_mutiple:=1 --log-level warn
```

## 2. 启动标签检测

新终端进入项目，设置通信参数：

```bash
cd "$(git rev-parse --show-toplevel)"
export PIPER_SPAD_ROS_DOMAIN_ID=0
export PIPER_SPAD_ROS_LOCALHOST_ONLY=0
./environments/run.sh ros -- python real_robot/scripts/apriltag_pose.py
```

保持终端运行。检测使用 `/rgb/image_raw` 和 `/rgb/camera_info`，处理畸变后发布 `/apriltag/pose`。在另一个终端检查：

```bash
ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 \
ros2 topic echo /apriltag/pose geometry_msgs/msg/PoseStamped --once
```

也可运行 `ros2 run rqt_image_view rqt_image_view`，选择 `/apriltag/image_raw`。

## 3. 采集并求解

另开终端，**同样设置两个通信参数**：

```bash
cd "$(git rev-parse --show-toplevel)"
export PIPER_SPAD_ROS_DOMAIN_ID=0
export PIPER_SPAD_ROS_LOCALHOST_ONLY=0
./environments/run.sh ros -- python real_robot/scripts/calibrate_eye_to_hand.py \
  --config config/calibration/azure_apriltag.json \
  --output calibration/azure-eye-to-hand-05
```

RealSense 使用：

```bash
./environments/run.sh ros -- python real_robot/scripts/calibrate_eye_to_hand.py \
  --config config/calibration/realsense_d435i_apriltag.json \
  --output calibration/realsense-d435i-eye-to-hand
```

失能机械臂或使用阻尼模式，移动到相机可完整看见标签的位置，使能机械臂，保存一组数据，重复这一过程采集最少15组数据，采集完后按c求解，q退出

```
失能机械臂
ros2 service call /enable_srv piper_msgs/srv/Enable enable_request:\ false\ 
使能机械臂
ros2 service call /enable_srv piper_msgs/srv/Enable enable_request:\ true\ 
```

目录名每次换新，避免覆盖。

- **Enter**：机械臂停稳、标签可见时保存一组。
- **d**：删除最后一组。
- **c**：求解并保存，至少15组。
- **q**：保存已有数据并退出。


建议20～30组，覆盖不同位置，并绕不同轴倾斜；不要只平移或始终正对相机。输出 `samples.json`（原始配对）、`config.json`（参数）、`result.json`（外参与误差）。

## 4. 检查结果

`T_base_cam` 将RGB光学坐标转换到机械臂基座：`p_base = T_base_cam × p_cam`。

`translation_rms_m` / `rotation_rms_deg` 是各组反算标签安装变换的一致性误差，不是独立定位精度。应再用未参与求解的姿态或已知位置验证。不要仅因成功生成矩阵就把 `validated` 改为true；SPAD工具安装仍需单独标定。

现有数据在 [azure-eye-to-hand-04/result.json](azure-eye-to-hand-04/result.json)：16组，平移RMS约35mm，尚未验证，仅用于只读视觉调试。后续操作见[真实视觉入口](../real_robot/VISION.md)。

## 常见问题

| 提示 | 检查 |
| --- | --- |
| 找不到 `/apriltag/pose` | 检测终端是否运行；域号和localhost设置是否一致 |
| Waiting for both stamped robot pose and tag pose | 采样终端也要设置上面的两个变量；确认 `/end_pose_stamped` 存在 |
| Stale / timestamps too far apart | 保持标签可见；检查时间戳和延迟 |
| Pose too similar | 换一个位置或明显改变末端朝向 |
| Insufficient rotations | 增加绕不同轴倾斜的姿态 |

配置文件：[azure_apriltag.json](../config/calibration/azure_apriltag.json)。普通ROS命令用 `ROS_DOMAIN_ID` / `ROS_LOCALHOST_ONLY`，项目环境入口用带 `PIPER_SPAD_` 前缀的变量。
