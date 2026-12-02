#!/usr/bin/env python3
"""固定仪器屏幕的“模板匹配 + OCR”双重验证实验脚本。

本脚本只用于 debug，不修改 perception 源码，也不启动 ROS。
模板目录需要包含 0.png ... 9.png；可用 --generate-templates 生成初始模板，
之后建议用真实仪器截图中的单字符图片替换它们。
"""
import argparse
import json
import re
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'perception/src'))


def norm(text):
    """只保留数字、小数点和符号，便于比较两个识别结果。"""
    return re.sub(r'[^0-9.+-]', '', text or '')


def make_templates(folder, size=(32, 56)):
    folder.mkdir(parents=True, exist_ok=True)
    for digit in '0123456789':
        image = np.zeros((size[1], size[0]), np.uint8)
        cv2.putText(image, digit, (3, size[1] - 8), cv2.FONT_HERSHEY_SIMPLEX,
                    1.7, 255, 3, cv2.LINE_AA)
        cv2.imwrite(str(folder / f'{digit}.png'), image)


def load_templates(folder, size):
    templates = {}
    for digit in '0123456789':
        path = folder / f'{digit}.png'
        if not path.is_file():
            raise FileNotFoundError(f'缺少模板：{path}')
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f'无法读取模板：{path}')
        templates[digit] = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
    return templates


def binarize(crop):
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    gray = cv2.createCLAHE(2.5, (8, 8)).apply(gray)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    # 同时保留黑字白底和白字黑底两种结果，实际选择字符数量较合理的一种。
    _, normal = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    inverted = 255 - normal
    return gray, normal, inverted


def connected_characters(binary, out_dir):
    count, labels, stats, _ = cv2.connectedComponentsWithStats(binary, 8)
    h, w = binary.shape
    boxes = []
    for i in range(1, count):
        x, y, bw, bh, area = stats[i]
        if area >= max(5, h * w * .001) and h * .12 <= bh <= h * .95 and bw <= w * .5:
            boxes.append((x, y, bw, bh))
    boxes.sort()
    if not boxes:
        raise ValueError('模板匹配未找到字符连通域，请缩小 --roi 或调整阈值')
    canvas = cv2.cvtColor(binary, cv2.COLOR_GRAY2BGR)
    for index, (x, y, bw, bh) in enumerate(boxes):
        cv2.rectangle(canvas, (x, y), (x + bw, y + bh), (0, 0, 255), 1)
        cv2.imwrite(str(out_dir / f'char_{index:02d}.png'), binary[y:y + bh, x:x + bw])
    cv2.imwrite(str(out_dir / 'characters_boxes.png'), canvas)
    return boxes


def template_read(binary, boxes, templates, size):
    text = []
    scores = []
    for x, y, w, h in boxes:
        char = cv2.resize(binary[y:y + h, x:x + w], size, interpolation=cv2.INTER_AREA)
        best_digit, best_score = None, -1.0
        for digit, template in templates.items():
            score = float(cv2.matchTemplate(char, template, cv2.TM_CCOEFF_NORMED)[0, 0])
            if score > best_score:
                best_digit, best_score = digit, score
        text.append(best_digit)
        scores.append(best_score)
    return ''.join(text), float(np.mean(scores))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, required=True)
    parser.add_argument('--ocr-config', type=Path, default=ROOT / 'config/ocr.local.yaml')
    parser.add_argument('--roi', type=int, nargs=4, required=True, metavar=('X', 'Y', 'W', 'H'),
                        help='只框选数字行，不要包含中文说明或 ON/OFF')
    parser.add_argument('--templates', type=Path, default=ROOT / 'debug/templates')
    parser.add_argument('--generate-templates', action='store_true')
    parser.add_argument('--output', type=Path, default=ROOT / 'debug/template_ocr_result')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.generate_templates:
        make_templates(args.templates)
        print(f'已生成初始模板：{args.templates}（建议替换为真实屏幕字符模板）')
    image = cv2.imread(str(args.image))
    if image is None:
        parser.error(f'无法读取图片：{args.image}')
    x, y, w, h = args.roi
    crop = image[y:y + h, x:x + w]
    if crop.size == 0:
        parser.error('ROI 超出图片范围')
    cv2.imwrite(str(args.output / 'roi.png'), crop)
    size = (32, 56)
    templates = load_templates(args.templates, size)
    gray, normal, inverted = binarize(crop)
    cv2.imwrite(str(args.output / 'gray.png'), gray)
    results = []
    for name, binary in [('normal', normal), ('inverted', inverted)]:
        try:
            boxes = connected_characters(binary, args.output / name)
        except FileNotFoundError:
            (args.output / name).mkdir(exist_ok=True)
            boxes = connected_characters(binary, args.output / name)
        text, score = template_read(binary, boxes, templates, size)
        results.append((score, text, name, len(boxes)))
    template_score, template_text, polarity, count = max(results)

    # 调用现有 OCR；失败时保留错误，不影响模板结果诊断。
    ocr_text = None
    ocr_error = None
    try:
        import yaml
        from piper_spad_perception.ocr import recognize
        cfg = yaml.safe_load(args.ocr_config.read_text()) or {}
        cfg['roi_xywh'] = list(args.roi)
        value = recognize(args.image.resolve(), cfg)
        ocr_text = norm(value.get('text', str(value.get('value', ''))))
    except Exception as exc:
        ocr_error = str(exc)
    passed = bool(ocr_text and norm(template_text) == ocr_text)
    result = dict(ok=passed, template_text=template_text, template_score=template_score,
                  template_polarity=polarity, character_count=count, ocr_text=ocr_text,
                  ocr_error=ocr_error, agreement=passed, roi=list(args.roi))
    (args.output / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
