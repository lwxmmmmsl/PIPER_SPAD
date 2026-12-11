# 真实叶片识别（不运动）

保持Azure Kinect驱动运行，在项目根目录执行：

```bash
PIPER_SPAD_ROS_DOMAIN_ID=0 PIPER_SPAD_ROS_LOCALHOST_ONLY=0 \
./environments/run.sh ros -- python real_robot/scripts/run_vision.py \
  --calibration calibration/azure-eye-to-hand-04/result.json \
  --output runs/real-vision-002
```

输出目录每次换新。添加 `--capture-only` 可只采图。

Azure Kinect 使用 `/rgb/image_raw` 和 `/depth_to_rgb/image_raw`；RealSense D435i 使用 `/camera/color/image_raw` 和 `/camera/aligned_depth_to_color/image_raw`，两者都读取对应 CameraInfo。检查时间戳、坐标系和分辨率后，同时去畸变，将深度转成米；再调用现有 perception 环境的 CPU 分割和目标计算。通过 `config/real_robot/measurement.json` 的 `camera_profile` 切换。

| 查看文件 | 用途 |
| --- | --- |
| rgb.png、depth_m.npy、camera.json | 实际图像、深度与内外参 |
| leaves_overlay.png | 分割与目标可视化 |
| leaves.json | 候选、法向和拒绝原因 |
| targets_base.json | 基坐标目标，单位米 |
| vision_summary.json、inference.log | 状态与错误日志 |

检出叶片不一定产生有效目标。当前规则是从图像右侧叶缘向叶片中心内移3cm；叶片太小、深度无效或局部拟合不通过时拒绝。详细规则见[视觉几何](../docs/vision_targets.md)。

当前04号外参未验证，输出始终 `motion_allowed=false`。这些是诊断目标，不是已标定的SPAD执行位姿；该入口不发送任何机械臂控制命令。
