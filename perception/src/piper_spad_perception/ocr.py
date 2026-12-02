# Adapted from widowx_codex_real/real_core/spad_ocr.py; see docs/migration_inventory.json.
"""PaddleOCR PP-OCRv3 en SVTR-LCNet 单行识别；仅对显式数值 ROI 推理。"""
import argparse
import base64
import contextlib
import json
import math
import re
import sys
import urllib.request
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[3]


def decode_ctc(probs,characters):
    indices=probs.argmax(axis=1);scores=probs.max(axis=1)
    text=[];confidence=[];previous=-1
    for index,score in zip(indices,scores):
        if index!=0 and index!=previous:
            if index>=len(characters):raise ValueError('Model/dictionary class mismatch')
            text.append(characters[index]);confidence.append(float(score))
        previous=index
    return ''.join(text),float(np.mean(confidence)) if confidence else 0.


def parse_number(text):
    text=text.strip()
    # 不做 O→0、补小数点等猜测，不从多个读数中抽取任意一个。
    if not re.fullmatch(r'[+-]?\d+(?:\.\d+)?',text):
        raise ValueError('ROI must contain exactly one numeric reading: '+repr(text))
    value=float(text)
    if not math.isfinite(value):raise ValueError('Nonfinite reading')
    return value


def qwen_fallback(image_path, crop, cfg):
    """使用配置启用的 Qwen 视觉模型作为低置信度 OCR 后备。"""
    qcfg=cfg.get('qwen',{}) or {}
    if not qcfg.get('enabled',False):
        raise ValueError('Qwen fallback disabled')
    key=str(qcfg.get('api_key','')).strip()
    if not key: raise ValueError('Qwen fallback enabled but api_key is empty')
    import cv2
    gray=cv2.cvtColor(crop,cv2.COLOR_BGR2GRAY)
    clahe=cv2.createCLAHE(2.5,(8,8)).apply(gray)
    sharpen=cv2.addWeighted(clahe,1.8,cv2.GaussianBlur(clahe,(0,0),2),-0.8,0)
    enhanced=cv2.cvtColor(sharpen,cv2.COLOR_GRAY2BGR)
    cv2.imwrite(str(image_path)+'.qwen_sharpen.png',enhanced)
    ok,encoded=cv2.imencode('.png',enhanced)
    if not ok: raise ValueError('Cannot encode Qwen image')
    data_url='data:image/png;base64,'+base64.b64encode(encoded.tobytes()).decode()
    payload={'model':qcfg.get('model','qwen4-max'),'messages':[{'role':'user','content':[
        {'type':'text','text':qcfg.get('prompt','屏幕中间的数字是什么？只回答 JSON：{"text":"一个两位小数数字","confidence":0.00}。')},
        {'type':'image_url','image_url':{'url':data_url}}]}],'temperature':0}
    endpoint=str(qcfg.get('base_url','https://dashscope.aliyuncs.com/compatible-mode/v1')).rstrip('/')+'/chat/completions'
    request=urllib.request.Request(endpoint,data=json.dumps(payload).encode(),headers={'Authorization':'Bearer '+key,'Content-Type':'application/json'},method='POST')
    with urllib.request.urlopen(request,timeout=float(qcfg.get('timeout_s',60))) as response:
        body=json.loads(response.read().decode())
    raw=body['choices'][0]['message']['content'].strip().replace('```json','').replace('```','').strip()
    match=re.search(r'\{.*\}',raw,re.S)
    if not match: raise ValueError('Qwen response is not JSON: '+raw)
    result=json.loads(match.group(0));text=str(result.get('text','')).strip();confidence=float(result.get('confidence',0))
    if not re.fullmatch(r'[+-]?\d+\.\d{2}',text): raise ValueError('Qwen text is not a two-decimal number: '+repr(text))
    value=float(text)
    if not cfg['min_value']<=value<=cfg['max_value']: raise ValueError('Qwen reading outside configured range')
    return dict(value=value,confidence=round(confidence,2),text=text,model=payload['model'],roi_xywh=cfg['roi_xywh'],qwen_fallback=True)


def recognize(image_path,cfg):
    import cv2
    from paddle import inference
    image=cv2.imread(str(image_path))
    if image is None:raise ValueError('Cannot decode image')
    roi=cfg.get('roi_xywh')
    if not isinstance(roi,list) or len(roi)!=4 or not all(type(v) is int for v in roi):
        raise ValueError('Configure ocr.roi_xywh=[x,y,width,height] around numeric display first')
    x,y,w,h=roi
    if min(x,y)<0 or min(w,h)<=0 or x+w>image.shape[1] or y+h>image.shape[0]:
        raise ValueError('OCR ROI outside image')
    crop=image[y:y+h,x:x+w]
    degrees=cfg.get('rotate_deg',0)
    if degrees not in (0,90,180,270):raise ValueError('rotate_deg must be 0/90/180/270')
    if degrees:crop=np.rot90(crop,k=degrees//90).copy()
    cv2.imwrite(str(image_path)+'.roi.png',crop)
    model=Path(cfg['model_dir'])
    settings=inference.Config(str(model/'inference.pdmodel'),str(model/'inference.pdiparams'))
    settings.disable_gpu();settings.set_cpu_math_library_num_threads(2)
    settings.disable_glog_info();settings.switch_use_feed_fetch_ops(False)
    predictor=inference.create_predictor(settings)
    # PaddleOCR RecResizeImg：BGR, height=48, width>=320，[-1,1]，右侧零填充。
    height,width=crop.shape[:2];output_width=max(320,int(48*width/height))
    resized_width=min(output_width,int(math.ceil(48*width/height)))
    resized=cv2.resize(crop,(resized_width,48)).astype('float32').transpose(2,0,1)/255.
    padded=np.zeros((3,48,output_width),dtype=np.float32)
    padded[:,:,:resized_width]=(resized-.5)/.5
    handle=predictor.get_input_handle(predictor.get_input_names()[0])
    batch=padded[None];handle.reshape(batch.shape);handle.copy_from_cpu(batch)
    predictor.run()
    probs=predictor.get_output_handle(predictor.get_output_names()[0]).copy_to_cpu()[0]
    chars=['blank']+Path(cfg['dictionary_path']).read_text().splitlines()+[' ']
    if probs.shape[1]!=len(chars):raise ValueError('Model/dictionary class count mismatch')
    text,confidence=decode_ctc(probs,chars)
    try:
        value=parse_number(text)
        if not cfg['min_value']<=value<=cfg['max_value']:raise ValueError('Reading outside configured range')
        minimum=float(cfg.get('min_confidence',0.30))
        if confidence<minimum:raise ValueError(f'OCR confidence {confidence:.3f} below {minimum:.3f}')
        return dict(value=value,confidence=confidence,text=text,model='en_PP-OCRv3_rec/SVTR_LCNet',roi_xywh=roi)
    except Exception as ocr_error:
        try:
            return qwen_fallback(image_path,crop,cfg)
        except Exception as qwen_error:
            raise ValueError(f'OCR failed: {ocr_error}; Qwen fallback failed: {qwen_error}') from qwen_error


def main():
    import yaml
    parser=argparse.ArgumentParser();parser.add_argument('--image',required=True)
    parser.add_argument('--config',required=True)
    args=parser.parse_args()
    try:
        cfg=yaml.safe_load(Path(args.config).read_text())
        with contextlib.redirect_stdout(sys.stderr):result=recognize(Path(args.image),cfg)
        print(json.dumps(result,ensure_ascii=False))
    except Exception as exc:
        print(str(exc),file=sys.stderr);raise SystemExit(1)

if __name__=='__main__':main()
