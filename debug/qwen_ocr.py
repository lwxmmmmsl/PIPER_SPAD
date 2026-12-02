#!/usr/bin/env python3
"""裁剪/增强仪器屏幕图片后调用 Qwen 图像模型识别读数。

本脚本只属于 debug，不启动 ROS，也不修改 perception OCR。API key、模型和
prompt 都在 YAML 中配置。接口使用 DashScope 的 OpenAI-compatible API。
"""
import argparse
import base64
import json
import re
import urllib.request
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]


def preprocess(image, roi, output):
    x, y, w, h = roi
    crop = image[y:y + h, x:x + w]
    if crop.size == 0:
        raise ValueError('ROI 超出图片范围')
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8)).apply(gray)
    # 与 debug/image.png.roi_original_sharpen.png 相同思路：局部对比度+锐化。
    sharpen = cv2.addWeighted(clahe, 1.8,
                              cv2.GaussianBlur(clahe, (0, 0), 2), -0.8, 0)
    enhanced = cv2.cvtColor(sharpen, cv2.COLOR_GRAY2BGR)
    output.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output / 'roi.png'), crop)
    cv2.imwrite(str(output / 'roi_sharpen.png'), enhanced)
    return enhanced


def parse_json(text):
    text = text.strip().replace('```json', '').replace('```', '').strip()
    match = re.search(r'\{.*\}', text, re.S)
    if not match:
        raise ValueError('Qwen 返回内容中没有 JSON 对象: ' + text)
    result = json.loads(match.group(0))
    value = str(result.get('text', '')).strip()
    confidence = float(result.get('confidence', 0.0))
    if not re.fullmatch(r'[+-]?\d+\.\d{2}', value):
        raise ValueError(f'text 不是两位小数数字: {value!r}')
    if not 0.0 <= confidence <= 1.0:
        raise ValueError(f'confidence 不在 0..1: {confidence}')
    return {'text': value, 'confidence': round(confidence, 2)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=ROOT / 'debug/qwen_ocr.yaml')
    parser.add_argument('--roi', type=int, nargs=4, required=True,
                        metavar=('X', 'Y', 'W', 'H'))
    parser.add_argument('--output', type=Path, default=ROOT / 'debug/qwen_ocr_result')
    args = parser.parse_args()
    if not args.image.is_file():
        parser.error(f'图片不存在：{args.image}')
    cfg = yaml.safe_load(args.config.read_text()) or {}
    key = str(cfg.get('api_key', '')).strip()
    if not key:
        parser.error(f'请先在 {args.config} 配置 api_key')
    enhanced = preprocess(cv2.imread(str(args.image)), args.roi, args.output)
    ok, encoded = cv2.imencode('.png', enhanced)
    if not ok:
        raise RuntimeError('无法编码增强图片')
    data_url = 'data:image/png;base64,' + base64.b64encode(encoded.tobytes()).decode()
    payload = {
        'model': cfg.get('model', 'qwen4-max'),
        'messages': [{'role': 'user', 'content': [
            {'type': 'text', 'text': cfg.get('prompt', '')},
            {'type': 'image_url', 'image_url': {'url': data_url}},
        ]}],
        'temperature': 0,
    }
    endpoint = str(cfg.get('base_url', '')).rstrip('/') + '/chat/completions'
    request = urllib.request.Request(endpoint,
        data=json.dumps(payload).encode(),
        headers={'Authorization': 'Bearer ' + key, 'Content-Type': 'application/json'},
        method='POST')
    with urllib.request.urlopen(request, timeout=float(cfg.get('timeout_s', 60))) as response:
        body = json.loads(response.read().decode())
    raw = body['choices'][0]['message']['content']
    result = {'ok': True, 'model': payload['model'], 'image': str(args.image.resolve()),
              'roi': list(args.roi), 'raw': raw, **parse_json(raw)}
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
