#!/usr/bin/env python3
"""Offline segmentation only: no inferred calibration or robot movement."""
import argparse
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'perception/src'))
p=argparse.ArgumentParser();p.add_argument('--image',type=Path,required=True)
p.add_argument('--weights',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
import cv2
import numpy as np
from piper_spad_perception.segmentation import LeafSegmenter
image=cv2.imread(str(a.image))
if image is None:raise ValueError('Cannot decode image')
a.output.mkdir(parents=True,exist_ok=False)
items=LeafSegmenter(a.weights).predict(image)
records=[]
for i,item in enumerate(items):
    path=a.output/f'mask_{i}.png'
    if not cv2.imwrite(str(path),item['mask'].astype(np.uint8)*255):raise IOError(path)
    records.append({k:v for k,v in item.items() if k!='mask'}|{'mask':str(path),'area_pixels':int(item['mask'].sum())})
report={'image':str(a.image),'weights':str(a.weights),'detected_leaves':len(records),'instances':records,
        'stable_leaf_ids':False,'robot_target_generation_validated':False}
(a.output/'segmentation.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
