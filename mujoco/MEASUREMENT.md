# MuJoCo测量

## 启动

```bash
# 模型或配置变化后重建
./mujoco/prepare_measurement.sh
# 新输出目录，当前DISPLAY需实际可用
DISPLAY=:1 ./mujoco/run_measurement.sh --launch-sim --count 1 --output runs/measurement-001
# 仅相机分割，不做测量运动
DISPLAY=:1 ./mujoco/run_measurement.sh --launch-sim --vision-only --output runs/vision-001
```

用真机眼在手外标定位姿复现相机视角：

```bash
DISPLAY=:1 ./mujoco/run_measurement.sh --launch-sim --calib calibration/azure-eye-to-hand-05/result.json --count 1 --output runs/calib-05
```

`--calib` 读取 `T_base_cam` 并设置仿真 RGB-D 相机位姿，分辨率和视场角仍取当前配置。运行前会重建测量场景；省略参数时使用 `measurement.json` 中的相机位置和朝向。标定的相机坐标按 optical frame 解释，再转换到 MuJoCo 相机轴向。

读取 `mujoco/config/measurement.json`；可用 `--config custom.yaml` 覆盖部分字段，prepare与run需使用同一文件。模型/配置哈希不匹配会拒绝启动。Python源码修改通常不需重建；生成模型与配置修改需重建、关闭旧仿真并重启。

## 共用流程

首次RGB-D/YOLO → 目标计算 → 位姿筛选 → 直接规划到目标并确认法兰到位 → 发闭合指令 → 3秒后发张开指令并确认 → 沿基坐标 +X 撤离3 cm → readout/保存CSV → 下一目标 → sleep。没有二次拍照复检，也没有闭合期间的机械臂TCP补偿。实现位于common的measurement.py，与真机共用。

仿真的readout/sleep目前取启动时TCP位姿；真机必须单独标定。读数仍固定42.3，CSV为无效调试测量，不代表OCR或真实仪器触发通过。

## 配置

| 参数 | 含义 |
| --- | --- |
| `plant.source` | glTF/GLB文件路径，相对项目根目录；保留bin与纹理 |
| `plant.position_m` | 世界/基座XYZ位置，米 |
| `plant.rotation_rpy_deg` | XYZ固定轴角度，RzRyRx；绕模型原点旋转再平移 |
| `plant.scale` | 源模型缩放；不同模型不能直接沿用 |
| `camera.position_m`, `look_at_m` | 固定相机位置、朝向点；不会跟随植物 |
| `normal_rotation_angles_deg` | 绕径向正交投影后的叶片法向候选角度，目前固定180 |
| `gripper_base` / `spad_measurement_tip` | 先计算 SPAD 测量口 TCP 目标，再通过 URDF 固定安装变换反解夹爪目标，最后交给 MoveIt 的 `link6` |
| `flange_offset_base_m` | 工具→法兰转换后添加的基坐标XYZ经验偏移，米 |
| `position_tolerance_m`, `orientation_tolerance_rad` | 最终法兰位置范数与总旋转角的到位容差 |
| `planning_position_tolerance_m`, `planning_orientation_tolerance_rad` | 更严格的规划位置/逐轴角度容差，留出控制跟踪余量 |
| `flange_correction` | 超差分量的有限补偿次数、单步位置/角度上限、稳定等待时间 |
| `hold_s` | 闭合指令至张开指令的墙钟时间，默认3秒 |
| `position_priority_fallback` | 严格姿态无 IK 解时，是否允许用有界数值位置 IK 到达 SPAD 目标位置；仿真默认开启，真机默认关闭 |
| `ignore_plant_collisions` | 仿真允许接触整株植物、花盆与土壤 |
| `allow_leaf_contact`, `leaf_mesh_nodes` | 仅允许指定叶片节点接触；整株绕过优先 |

视觉目标仍记录局部叶片法向量和“叶片边缘→目标点”方向。目标姿态现在按 `gripper_base` 定义：`+Y` 与叶片法向量同向，`+X` 与边缘指向目标点同向，`+Z = +X × +Y`。随后通过 URDF 中固定的 `gripper_base→SPAD measurement tip` 变换，把这个夹爪姿态换算成 MoveIt/笛卡尔控制器需要的 SPAD 测量口姿态。仿真和真机共用这套转换规则。

位置与姿态分别补偿，合格分量不追加修正；全部法兰检查通过才进入下一阶段。SPAD TCP误差只记录。捕获的sleep/readout不重复增加经验偏移。普通模式所有运动经MoveIt，不绕过关节限位或反馈超时。需要复现目标位姿、排查 MoveIt IK 时，可使用 `--debug-direct-position`；该仿真模式直接发布 Cartesian 目标，不经过 MoveIt 碰撞/IK，仍保留控制器反馈等待和 MuJoCo 本身的约束。

`--ignore-collisions` 是额外的仿真诊断参数，要求 `--launch-sim`，会放开路径规划的自碰撞/环境碰撞；姿态筛选仍使用配置定义的碰撞规则。正常运行不需要此参数。

## 相机、模型和夹爪

原生渲染导出光轴Z深度、由fovy计算的K和相机到base变换。图像与深度使用同一关节快照；perception子进程输出掩码和三维候选。当前Potted Plant 02按节点保留花盆、土壤、叶片基础颜色纹理；未导入法线/粗糙度贴图，RGB贴图无alpha可能有黑边。MoveIt使用对应网格；原生植物没有柔性接触动力学。

SPAD在右指link8，link7与spad_body/spad_upper_jaw在MoveIt和原生预览模型均允许接触/穿透。上颚是固定预览模型，不是可动测量头。夹爪由ROS position_pid通过qfrc_applied驱动，原生两指位置执行器kp/kv必须为0，防止双重控制。不要根据直接写ctrl的测试调整ROS夹爪增益。

## 输出与验证

输出包括measurement.mp4及关节采样JSON、vision/observation-*的RGB/深度/内外参/分割图/leaves.json、events.jsonl、summary.json和measurements.csv。summary的COMPLETED仅代表调试流程，valid_measurement_count始终0。

已验证：共享顺序契约、几何/碰撞规则、法兰补偿、原生RGB-D测试、ROS夹爪初始张开及3秒闭合后释放。本次单叶片调试全流程已完成并生成视频（`runs/unified-flow-validation-002`）；不代表真实仪器测量或真机执行通过。失败时停止；尤其部分插入后不会盲目自动回家。MoveIt/native退出清理存在历史强制退出问题，不应把退出错误混同前面的失败阶段。
