# Adapted from widowx_codex_real/real_core/spad_ocr.py; see docs/migration_inventory.json.
"""PaddleOCR PP-OCRv3 en SVTR-LCNet 单行识别；仅对显式数值 ROI 推理。"""
import argparse
import contextlib
import json
import math
import re
import sys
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
    handle=predictor.get_input_handle(predictor.get_input_names()[0])
    chars=['blank']+Path(cfg['dictionary_path']).read_text().splitlines()+[' ']

    def variants(image):
        """为高光、低对比度和轻微反光屏幕生成多个候选图。"""
        gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
        # 当前 ROI 往往包含仪器外壳。先寻找其中最大的亮色矩形显示屏，
        # 让数字在送入识别器前占据更多像素，避免被整块 ROI 缩小。
        base=[('original',image)]
        # 较高阈值可避开白色仪器外壳，只保留发亮的显示屏区域。
        bright=(gray>190).astype(np.uint8)*255
        bright=cv2.morphologyEx(bright,cv2.MORPH_CLOSE,np.ones((15,15),np.uint8))
        contours,_=cv2.findContours(bright,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        boxes=[]
        for contour in contours:
            bx,by,bw,bh=cv2.boundingRect(contour)
            touches_edge=(bx<=2 or by<=2 or bx+bw>=image.shape[1]-2 or by+bh>=image.shape[0]-2)
            if bw*bh>0.04*image.shape[0]*image.shape[1] and bw>bh and not touches_edge:
                boxes.append((bw*bh,bx,by,bw,bh))
        if boxes:
            _,bx,by,bw,bh=max(boxes)
            pad=max(3,int(min(bw,bh)*.06))
            x0=max(0,bx-pad);y0=max(0,by-pad);x1=min(image.shape[1],bx+bw+pad);y1=min(image.shape[0],by+bh+pad)
            base.append(('screen_crop',image[y0:y1,x0:x1]))
        result=[]
        for prefix,source in base:
            result.append((prefix,source))
            # 压低高光：gamma<1 会压缩过亮区域，保留屏幕中较暗的数字。
            for gamma in (0.55,0.75):
                table=np.array([255*((i/255.)**(1.0/gamma)) for i in range(256)],dtype=np.uint8)
                result.append((f'{prefix}_gamma_{gamma:g}',cv2.LUT(source,table)))
            source_gray=cv2.cvtColor(source,cv2.COLOR_BGR2GRAY)
            clahe=cv2.createCLAHE(clipLimit=2.5,tileGridSize=(8,8))
            enhanced=clahe.apply(source_gray)
            result.append((f'{prefix}_gray_clahe',cv2.cvtColor(enhanced,cv2.COLOR_GRAY2BGR)))
            # 仪器屏幕常带青绿色背光，分别尝试 B/G/R 通道，避免灰度转换
            # 把数字与背景的色差抵消。
            for channel,name in enumerate(('blue','green','red')):
                ch=source[:,:,channel]
                result.append((f'{prefix}_{name}',cv2.cvtColor(clahe.apply(ch),cv2.COLOR_GRAY2BGR)))
            sharp=cv2.addWeighted(enhanced,1.8,cv2.GaussianBlur(enhanced,(0,0),2),-0.8,0)
            result.append((f'{prefix}_sharpen',cv2.cvtColor(sharp,cv2.COLOR_GRAY2BGR)))
            blur=cv2.GaussianBlur(enhanced,(3,3),0)
            result.append((f'{prefix}_adaptive',cv2.cvtColor(cv2.adaptiveThreshold(blur,255,cv2.ADAPTIVE_THRESH_GAUSSIAN_C,cv2.THRESH_BINARY,31,5),cv2.COLOR_GRAY2BGR)))
            _,otsu=cv2.threshold(enhanced,0,255,cv2.THRESH_BINARY+cv2.THRESH_OTSU)
            result.append((f'{prefix}_otsu',cv2.cvtColor(otsu,cv2.COLOR_GRAY2BGR)))
            result.append((f'{prefix}_otsu_inv',cv2.cvtColor(255-otsu,cv2.COLOR_GRAY2BGR)))
        return result

    def infer(candidate):
        # PaddleOCR RecResizeImg：BGR, height=48, width>=320，[-1,1]，右侧零填充。
        height,width=candidate.shape[:2];output_width=max(320,int(48*width/height))
        resized_width=min(output_width,int(math.ceil(48*width/height)))
        resized=cv2.resize(candidate,(resized_width,48)).astype('float32').transpose(2,0,1)/255.
        padded=np.zeros((3,48,output_width),dtype=np.float32)
        padded[:,:,:resized_width]=(resized-.5)/.5
        batch=padded[None];handle.reshape(batch.shape);handle.copy_from_cpu(batch)
        predictor.run()
        probs=predictor.get_output_handle(predictor.get_output_names()[0]).copy_to_cpu()[0]
        if probs.shape[1]!=len(chars):raise ValueError('Model/dictionary class count mismatch')
        text,confidence=decode_ctc(probs,chars)
        value=parse_number(text)
        if not cfg['min_value']<=value<=cfg['max_value']:raise ValueError('Reading outside configured range')
        return value,confidence,text

    successes=[];errors=[]
    candidates=variants(crop)
    for name,candidate in candidates:
        # 保存每个候选，便于确认到底是哪种预处理恢复了数字。
        cv2.imwrite(str(image_path)+f'.roi_{name}.png',candidate)
        try:
            value,confidence,text=infer(candidate)
            successes.append((confidence,value,text,name))
        except Exception as exc:
            errors.append(f'{name}: {exc}')
    if not successes:
        raise ValueError('All OCR preprocessing candidates failed: '+'; '.join(errors))
    confidence,value,text,name=max(successes,key=lambda item:item[0])
    minimum_confidence=float(cfg.get('min_confidence',0.30))
    if confidence<minimum_confidence:
        raise ValueError(f'Best OCR candidate confidence {confidence:.3f} is below minimum {minimum_confidence:.3f}: {text!r}')
    return dict(value=value,confidence=confidence,text=text,model='en_PP-OCRv3_rec/SVTR_LCNet',roi_xywh=roi,preprocess=name,attempts=len(candidates))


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
