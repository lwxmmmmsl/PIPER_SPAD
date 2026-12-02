"""Real inference in the combined environment; no robot or camera startup."""
import json
from pathlib import Path
import shutil
import sys
import uuid
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'perception/src'))
report={'state':'FAIL','python':sys.executable,'hardware_connected':False,'device':'cpu'}
try:
    import cv2
    import yaml
    from piper_spad_perception.segmentation import LeafSegmenter
    from piper_spad_perception.ocr import recognize
    models=json.loads((ROOT/'models/manifest.json').read_text())['models']
    image=cv2.imread(str(ROOT.parent/'perception/leaf_rgb.png'))
    if image is None: raise ValueError('Missing leaf test image')
    items=LeafSegmenter(models['leaf_segmentation']['path'],device='cpu').predict(image)
    report['leaf_count']=len(items)
    if not items: raise AssertionError('Expected at least one leaf in reference image')
    target=ROOT/'runs'/('combined-perception-'+uuid.uuid4().hex[:8]);target.mkdir(parents=True)
    photo=target/'screen.jpg'
    shutil.copyfile(ROOT.parent/'widowx_codex_real/artifacts/validation/ocr/real_screen.jpg',photo)
    report['ocr']=recognize(photo,yaml.safe_load((ROOT/'config/ocr.local.yaml').read_text()))
    if abs(report['ocr']['value']-26.4)>.001: raise AssertionError('OCR reference mismatch')
    report['state']='PASS'
except Exception as exc:
    report['error']=repr(exc)
finally:
    (ROOT/'reports/perception_combined_validation.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
raise SystemExit(0 if report['state']=='PASS' else 1)
