"""Lazy YOLO adapter. Does not import Torch when the core workflow is imported."""
from pathlib import Path
import numpy as np
class LeafSegmenter:
    def __init__(self,weights,confidence=.4,device='cpu'):
        if not Path(weights).is_file():raise FileNotFoundError(weights)
        if not 0<=confidence<=1:raise ValueError('Invalid confidence')
        from ultralytics import YOLO
        self.model=YOLO(str(weights));self.confidence=confidence;self.device=device
    def predict(self,bgr):
        import cv2
        if bgr.ndim!=3 or bgr.shape[2]!=3:raise ValueError('Expected BGR HWC image')
        result=self.model.predict(bgr,conf=self.confidence,device=self.device,retina_masks=True,verbose=False)[0]
        if result.masks is None:return []
        items=[]
        for i,mask in enumerate(result.masks.data.cpu().numpy()):
            label=result.names[int(result.boxes.cls[i])]
            if label.casefold()!='leaf':continue
            if mask.shape!=bgr.shape[:2]:raise ValueError('Model mask is not aligned to source RGB')
            items.append({'mask':mask>.5,'confidence':float(result.boxes.conf[i]),'label':label,'observation_index':i})
        return items
