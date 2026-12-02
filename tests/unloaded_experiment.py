import sys,unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'real_robot/scripts'))
from unloaded_experiment import small_target
class Tests(unittest.TestCase):
 def setUp(self):self.limits=np.array([[-2,2,1]]*6,dtype=float)
 def test_only_joint6_changes(self):
  q=np.array([.1]*6);t=small_target(q,self.limits,3)
  np.testing.assert_array_equal(q,[.1]*6);np.testing.assert_array_equal(t[:5],q[:5]);self.assertAlmostEqual(t[5]-.1,np.deg2rad(3))
 def test_negative_move(self):self.assertAlmostEqual(small_target([0.]*6,self.limits,-3)[5],-np.deg2rad(3))
 def test_reject_limit(self):
  with self.assertRaises(ValueError):small_target([0.]*5+[1.99],self.limits,3)
 def test_reject_large_and_invalid(self):
  for d in [4,0,float('nan')]:
   with self.assertRaises(ValueError):small_target([0.]*6,self.limits,d)
 def test_reject_invalid_feedback(self):
  with self.assertRaises(ValueError):small_target([0.]*5+[float('nan')],self.limits,3)
if __name__=='__main__':unittest.main()
