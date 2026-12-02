#!/usr/bin/env python3
"""用现有 SVTR-LCNet 模型识别一张仪器图片中的数字。

示例（使用 perception 环境）：
  ./environments/run.sh perception -- python debug/ocr_image.py \
      --image /path/to/readout.png

脚本不启动 ROS、不连接相机和机械臂。OCR 会在图片旁边保存同名的
`.roi.png`，便于检查裁剪区域是否覆盖完整显示屏。
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'perception/src'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, required=True, help='待识别的单张 RGB 图片')
    parser.add_argument('--config', type=Path,
                        default=ROOT / 'config/ocr.local.yaml',
                        help='OCR YAML 配置文件')
    parser.add_argument('--roi', type=int, nargs=4, metavar=('X', 'Y', 'W', 'H'),
                        help='覆盖配置中的 ROI：左上角 x y、宽度 w、高度 h')
    parser.add_argument('--rotate', type=int, choices=(0, 90, 180, 270),
                        help='覆盖配置中的旋转角度')
    parser.add_argument('--output', type=Path,
                        help='可选 JSON 输出路径；默认只打印识别结果')
    args = parser.parse_args()

    if not args.image.is_file():
        parser.error(f'图片不存在：{args.image}')
    if not args.config.is_file():
        parser.error(f'OCR 配置不存在：{args.config}')

    import yaml
    from piper_spad_perception.ocr import recognize

    cfg = yaml.safe_load(args.config.read_text()) or {}
    if args.roi is not None:
        cfg['roi_xywh'] = list(args.roi)
    if args.rotate is not None:
        cfg['rotate_deg'] = args.rotate

    try:
        result = recognize(args.image.resolve(), cfg)
    except Exception as exc:
        error = {'ok': False, 'image': str(args.image.resolve()), 'error': str(exc),
                 'roi_xywh': cfg.get('roi_xywh'), 'rotate_deg': cfg.get('rotate_deg', 0)}
        print(json.dumps(error, ensure_ascii=False, indent=2), file=sys.stderr)
        return 1

    result = {'ok': True, 'image': str(args.image.resolve()), **result}
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
