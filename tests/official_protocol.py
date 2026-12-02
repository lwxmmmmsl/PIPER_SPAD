import sys,unittest
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'ros2/src'))
from piper_spad_ros.official_protocol import *
class Tests(unittest.TestCase):
 def test_total_gap_to_opposite_fingers(self):
  self.assertEqual(normalize_feedback(ARM+['gripper'],[.1]*6+[.07]),[.1]*6+[.035,-.035])
 def test_command_preserves_arm_and_units(self):
  p,v,e=command_values([.2]*6,.035,10,1)
  self.assertEqual(p,[.2]*6+[.07]);self.assertEqual(v,[0.]*6+[10.]);self.assertEqual(e,[0.]*6+[1.])
 def test_bad_feedback(self):
  for q in ([0.]*6+[float('nan')],[0.]*6+[.09]):
   with self.assertRaises(ValueError):normalize_feedback(ARM+['gripper'],q)
 def test_invalid_command(self):
  with self.assertRaises(ValueError):command_values([0.]*5,.01,10,1)
  with self.assertRaises(ValueError):command_values([0.]*6,.05,10,1)
 def point(self,t,q):return S(positions=q,time_from_start=S(sec=int(t),nanosec=round((t-int(t))*1e9)))
 def test_reorder_interpolation(self):
  limits=np.asarray([[-2,2,1]]*6);q=[.1,.2,.3,.4,.5,.6]
  ts,qs=trajectory_samples(ARM[::-1],[self.point(0,[0.]*6),self.point(3,q[::-1])],[0.]*6,limits)
  np.testing.assert_allclose(interpolate(ts,qs,1.5),np.array(q)/2)
 def test_bad_trajectory(self):
  limits=np.asarray([[-2,2,1]]*6)
  for pts in ([self.point(0,[1.]*6),self.point(2,[1.]*6)], [self.point(0,[0.]*6),self.point(1,[1.]*6)], [self.point(0,[0.]*6),self.point(0,[0.]*6)]):
   with self.assertRaises(ValueError):trajectory_samples(ARM,pts,[0.]*6,limits)
if __name__=='__main__':unittest.main()
