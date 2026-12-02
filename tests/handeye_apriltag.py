"""Synthetic tests: real tag decoder, distorted PnP, eye-to-hand direction."""
import sys,unittest,ctypes
from pathlib import Path
import numpy as np
import cv2,apriltag
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'real_robot/scripts'))
from apriltag_pose import estimate
from calibrate_eye_to_hand import solve
class Tests(unittest.TestCase):
 def test_actual_family_id5_and_detection_size(self):
  class Image(ctypes.Structure):_fields_=[('width',ctypes.c_int),('height',ctypes.c_int),('stride',ctypes.c_int),('buf',ctypes.POINTER(ctypes.c_uint8))]
  lib=ctypes.CDLL(apriltag.__file__);lib.tagStandard41h12_create.restype=ctypes.c_void_p;family=lib.tagStandard41h12_create()
  lib.apriltag_to_image.argtypes=[ctypes.c_void_p,ctypes.c_int];lib.apriltag_to_image.restype=ctypes.POINTER(Image)
  im=lib.apriltag_to_image(family,5)
  try:
   a=np.ctypeslib.as_array(im.contents.buf,shape=(im.contents.height*im.contents.stride,)).reshape(im.contents.height,im.contents.stride)[:,:im.contents.width].copy()
   a=cv2.resize(a,None,fx=30,fy=30,interpolation=cv2.INTER_NEAREST);a=np.pad(a,60,constant_values=255)
   ds=apriltag.apriltag('tagStandard41h12',maxhamming=0).detect(a)
   self.assertEqual(len(ds),1);self.assertEqual(ds[0]['id'],5)
   edges=np.linalg.norm(np.roll(ds[0]['lb-rb-rt-lt'],-1,axis=0)-ds[0]['lb-rb-rt-lt'],axis=1)
   np.testing.assert_allclose(edges,150,atol=1) # 5 cells, NOT full 9-cell image
  finally:
   lib.image_u8_destroy.argtypes=[ctypes.POINTER(Image)];lib.image_u8_destroy(im)
   lib.tagStandard41h12_destroy.argtypes=[ctypes.c_void_p];lib.tagStandard41h12_destroy(family)
 def test_distorted_pnp(self):
  K=np.array([[900.,0,640],[0,900,360],[0,0,1]]);D=np.array([.2,-.1,.001,.002,.03,.01,0,0]);size=.025
  obj=np.array([[-1,1,0],[1,1,0],[1,-1,0],[-1,-1,0]],float)*size/2
  r=np.array([.3,-.2,.1]);t=np.array([.1,.05,.4]);corners=cv2.projectPoints(obj,r,t,K,D)[0]
  T,e=estimate(corners,K,D,size);np.testing.assert_allclose(T[:3,3],t,atol=1e-6);np.testing.assert_allclose(T[:3,:3],cv2.Rodrigues(r)[0],atol=1e-5);self.assertLess(e,.001)
 def samples(self,diverse=True):
  rng=np.random.default_rng(12)
  def tf(r,t):
   T=np.eye(4);T[:3,:3]=Rotation.from_rotvec(r).as_matrix();T[:3,3]=t;return T
  X=tf([.2,-.3,.1],[.3,.4,.5]);M=tf([.1,.2,.3],[.02,.01,.08]);samples=[]
  for i in range(20):
   B=tf(rng.uniform(-.8,.8,3) if diverse else [0,0,0],rng.uniform(-.2,.2,3))
   C=np.linalg.inv(X)@B@M;samples.append({'T_base_ee':B.tolist(),'T_cam_tag':C.tolist()})
  return X,samples
 def test_eye_to_hand_direction(self):
  X,s=self.samples();r=solve(s);np.testing.assert_allclose(r['T_base_cam'],X,atol=1e-8);self.assertLess(r['translation_rms_m'],1e-8);self.assertFalse(r['validated'])
 def test_translation_only_is_rejected(self):
  _,s=self.samples(False)
  with self.assertRaisesRegex(ValueError,'rotations'):solve(s)
if __name__=='__main__':unittest.main()
