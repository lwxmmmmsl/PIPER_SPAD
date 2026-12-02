# 感知工具

真实RGB-D入口见 [real_robot/VISION.md](../real_robot/VISION.md)，几何规则见 [vision_targets.md](vision_targets.md)。分割权重记录在 `models/manifest.json`。

已保存的RGB-D可重复推理：

```bash
./environments/run.sh perception -- python tools/detect_rgbd_leaves.py --frame runs/real-vision-001
```

会覆盖该目录的派生掩码和检测结果，不修改原图/深度。

独立OCR：

```bash
./environments/run.sh perception -- python perception/src/piper_spad_perception/ocr.py \
  --image /path/to/screen.jpg --config config/ocr.local.yaml
```

OCR的屏幕ROI需按实际相机配置。当前测量流程尚未接入真实OCR，仍保存明确标记的固定调试读数。
