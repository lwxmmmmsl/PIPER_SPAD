import sys,json,unittest,tempfile
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace
from concurrent.futures import Future
ROOT=Path(__file__).resolve().parents[1]
for sub in ('common/src','ros2/src'):sys.path.insert(0,str(ROOT/sub))
from piper_spad_ros.real_backend import RealRun,RealGripper,validate_deployment
class Tests(unittest.TestCase):
 def test_unverified_deployment_does_not_start_ros_or_create_output(self):
  cfg=json.loads((ROOT/'config/real_robot/measurement.json').read_text())
  with tempfile.TemporaryDirectory() as folder,patch('piper_spad_ros.real_backend.rclpy.init') as init:
   output=Path(folder)/'run'
   with self.assertRaisesRegex(ValueError,'not verified'):RealRun(cfg,output)
   init.assert_not_called();self.assertFalse(output.exists())
 def test_real_backend_rejects_sim_collision_bypass(self):
  cfg=json.loads((ROOT/'config/real_robot/measurement.json').read_text())
  for key in ('execution_enabled','tool_calibrated','controller_verified','planning_scene_verified','camera_calibrated','gripper_verified'):cfg[key]=True
  cfg['ignore_plant_collisions']=True
  with self.assertRaisesRegex(ValueError,'bypass'):validate_deployment(cfg)
 def test_closed_goal_rejection_is_not_silently_held(self):
  head=RealGripper.__new__(RealGripper);head.sent=Future();head.handle=None
  head.sent.set_result(SimpleNamespace(accepted=False))
  with self.assertRaisesRegex(RuntimeError,'rejected'):head.check_press()
 def test_closed_action_abort_is_reported(self):
  head=RealGripper.__new__(RealGripper);head.sent=Future();head.handle=object();head.result=Future()
  head.sent.set_result(head.handle);head.result.set_result(SimpleNamespace(status=6))
  with self.assertRaisesRegex(RuntimeError,'failed'):head.check_press()
if __name__=='__main__':unittest.main()
