# PIPER_SPAD

PIPER 携带 SPAD 的叶片测量项目。保留 **MuJoCo 仿真、ROS 2 真机接口、独立 perception 环境**。模型固定在右夹指 link8；安装参数仍是仿真预览，不是真机标定。

真机与仿真调用同一个测量流程：首次RGB-D → 分割/目标计算 → 姿态筛选 → 直接规划插入目标 → 闭合指令3秒 → 张开并确认 → +X撤离 → 读数/CSV → 下一目标 → sleep。法兰到位、限幅补偿、反馈失效与执行失败停止规则共用。

## 运行

```bash
# 项目根目录；无硬件、虚拟时间，验证共用流程
/usr/bin/python3 tools/run_mock.py --count 2
# 构建MuJoCo模型（植物转换在perception环境完成）
./mujoco/prepare_measurement.sh
# 仿真测量和录像
DISPLAY=:1 ./mujoco/run_measurement.sh --launch-sim --count 1 --output runs/measurement-001
# 真机部署检查：默认拒绝尚未标定/验证的配置，不启动硬件
./environments/run.sh ros -- python real_robot/scripts/run_measurement.py --check
```

## 目录

| 目录 | 用途 |
| --- | --- |
| `common/src/piper_spad_core` | 唯一测量顺序、目标姿态数学、数据契约、无硬件流程验证 |
| `ros2/src/piper_spad_ros` | 共用MoveIt/法兰到位/补偿；真机动作与采集适配 |
| `mujoco` | 仿真模型、相机、录像、场景碰撞策略和启动入口 |
| `real_robot` | 真机部署入口、规划启动说明 |
| `perception` | YOLO分割、深度几何、OCR工具 |
| `config/perception` | 共用视觉目标参数 |
| `config/real_robot` | 真机专用部署配置，默认禁用执行 |
| `assets`, `models`, `calibration` | 模型资源索引、权重、标定资料 |
| `environments` | 系统ROS与独立perception的环境入口 |
| `tests`, `tools` | 有针对性的测试与工具 |
| `runs`, `reports` | 运行产物、验证结果，不作为源代码 |

## 说明

- [相机标定](calibration/README.md)
- [真实叶片识别](real_robot/VISION.md)
- [环境安装与迁移](environments/README.md)
- [MuJoCo操作](mujoco/MEASUREMENT.md)
- [真机接入与未完成项](real_robot/README.md)
- [共用流程与接口](docs/architecture.md)
- [视觉目标规则](docs/vision_targets.md)

目前测量入口仍保存固定调试读数42.3，CSV标记 `valid_measurement=false`；OCR模块保留，但没有冒充真实测量。真机自动测量没有硬件验证，已添加官方 ROS 轨迹/夹爪桥接并通过模拟驱动接口测试；仍需真机验收、标定模型和相机采集适配。本次MuJoCo单叶片调试全流程已实测完成，包含闭合3秒、张开、撤离和返回；证据见 `runs/unified-flow-validation-002`。
