#!/usr/bin/env python3
"""Perception-process worker: read paired camera artifacts, write candidates/overlay."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'perception/src'))
import cv2
import numpy as np
from piper_spad_perception.segmentation import LeafSegmenter
from piper_spad_perception.leaf_targets import candidate
p=argparse.ArgumentParser();p.add_argument('--frame',type=Path,required=True);p.add_argument('--config',type=Path,default=ROOT/'config/perception/vision.json');a=p.parse_args()
config=json.loads(a.config.read_text());meta=json.loads((a.frame/'camera.json').read_text())
image=cv2.imread(str(a.frame/'rgb.png'));depth=np.load(a.frame/'depth_m.npy',allow_pickle=False)
if image is None or image.shape[:2]!=depth.shape: raise ValueError('Invalid aligned RGB-D input')
weights=json.loads((ROOT/'models/manifest.json').read_text())['models']['leaf_segmentation']['path']
items=LeafSegmenter(weights,confidence=config['confidence'],device='cpu').predict(image)
result={'source':'yolo_rgbd','detected_count':len(items),'candidates':[],'rejected':[],
        'frame':str(a.frame),'simulation_time_s':meta['simulation_time_s'],
        'weights_sha256':hashlib.sha256(Path(weights).read_bytes()).hexdigest(),
        'config':config,'motion_pose_calibrated':False}
overlay=image.copy()
for i,item in enumerate(items):
    mask=item['mask'];cv2.imwrite(str(a.frame/f'leaf_mask_{i}.png'),mask.astype(np.uint8)*255)
    overlay[mask]=(overlay[mask]*.6+np.array([0,160,0])*.4).astype(np.uint8)
    yy,xx=np.nonzero(mask)
    if len(xx):
        grid_x=np.indices(mask.shape)[1]
        right=mask & (grid_x>=np.median(xx))
        cv2.imwrite(str(a.frame/f'leaf_right_half_{i}.png'),right.astype(np.uint8)*255)
        overlay[right]=(overlay[right]*.6+np.array([255,160,0])*.4).astype(np.uint8)
    try:
        c=candidate(mask,depth,meta['K'],meta['T_robot_base_camera_optical'],config)
        c.update(detection_index=i,confidence=item['confidence']);result['candidates'].append(c)
        edge=tuple(np.rint(c['edge_pixel_xy']).astype(int));center=tuple(np.rint(c['leaf_center_pixel_xy']).astype(int))
        cv2.circle(overlay,edge,4,(255,255,0),-1);cv2.circle(overlay,center,4,(255,0,255),-1)
        cv2.arrowedLine(overlay,edge,tuple(c['pixel_xy']),(0,255,255),2)
        x,y=c['pixel_xy'];cv2.circle(overlay,(x,y),5,(0,0,255),-1)
        cv2.putText(overlay,str(i),(x+6,y),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,255),2)
    except ValueError as exc:
        result['rejected'].append({'detection_index':i,'reason':str(exc)})
        if len(xx):cv2.putText(overlay,f'{i}: rejected',(int(xx.min()),int(yy.min())),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,255),1)
cv2.imwrite(str(a.frame/'leaves_overlay.png'),overlay)
(a.frame/'leaves.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
print(json.dumps({'detected':len(items),'valid_candidates':len(result['candidates'])}))
