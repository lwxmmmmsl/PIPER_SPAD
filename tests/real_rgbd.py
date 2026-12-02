import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'real_robot/scripts'))
from run_vision import depth_metres,rectify
class Tests(unittest.TestCase):
 def test_mm(self):
  out=depth_metres(np.array([[0,1000,250]],np.uint16),'16UC1')
  self.assertTrue(np.isnan(out[0,0]));np.testing.assert_allclose(out[0,1:],[1,.25])
 def test_metres(self):
  out=depth_metres(np.array([[.5,0,-1,np.inf]],np.float32),'32FC1')
  self.assertEqual(out[0,0],.5);self.assertTrue(np.isnan(out[0,1:]).all())
 def test_invalid_encoding(self):
  with self.assertRaises(ValueError):depth_metres(np.zeros((2,2)),'mono8')
 def test_rectification_identity(self):
  K=np.array([[100.,0,1],[0,100,1],[0,0,1]]);rgb=np.zeros((3,3,3),np.uint8);z=np.arange(9,dtype=np.float32).reshape(3,3);z[0,0]=np.nan
  color,out=rectify(rgb,z,K,np.zeros(8));np.testing.assert_array_equal(color,rgb);np.testing.assert_allclose(out,z,equal_nan=True)
if __name__=='__main__':unittest.main()
