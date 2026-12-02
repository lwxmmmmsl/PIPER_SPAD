# ROS 真机流程与调试点

`real_backend.py` 是硬件端唯一流程入口，`official_bridge.py` 只负责把 MoveIt action 转成 Piper 官方话题，不参与视觉决策。

## 执行顺序

1. `STARTUP_SLEEP_DIRECT_JOINT`：通过 `/joint_ctrl_single` 发送配置中的 `sleep` 关节目标。
2. `STARTUP_JOINT6_ROTATION_DIRECT`：仍通过官方关节话题，将 `joint6` 在 sleep 基础上旋转 `startup_joint6_rotation_deg`（默认 90°）。
3. `STARTUP_JOINT_PUBLISHER_RELEASED`：释放启动用发布器，避免与桥接器形成多个控制发布者。
4. `MOVEIT_READY`：确认 IK、状态有效性、规划场景和 action 服务可用。
5. `OBSERVE` / `DETECTED`：采集 RGB-D 并生成叶片目标。
6. `APPROACH`：TCP 到目标右侧 `retreat_distance_m`（默认 3 cm）。
7. `INSERT`：TCP 移动到目标点。
8. `CLOSE_HEAD`：夹爪闭合并保持 `hold_s`（默认 3 秒）。
9. `OPEN_HEAD`：释放夹爪并返回开爪反馈。
10. `RETREAT` → `READOUT`：退回后移动到 readout 关节姿态。
11. `OCR_CONFIRMED`：重复采图，直到 SVTR-LCNet 输出有效数字，再进入下一个目标。

## 常见失败定位

- 没有 `STARTUP_SLEEP_REACHED`：官方关节反馈或 `/joint_ctrl_single` 不通。
- 没有 `MOVEIT_READY`：MoveIt/桥接服务未启动。
- `MOVEIT_IK_RESULT=-31`：当前目标姿态在时限内没有 IK 解，不等价于碰撞。
- `APPROACH_REACHED` 缺失：先检查右侧 3 cm 预接近目标和法兰/TCP 固定变换。
- `OCR_RETRY` 连续出现：检查 `config/ocr.local.yaml` 的 ROI、模型和 readout 相机图像。

每次运行的 `events.jsonl` 是时序真相；`control.log` 是 MoveIt/桥接进程日志；readout 图像和 OCR 日志位于 `readout/`。
