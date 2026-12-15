"""Integration contracts for the ROS measurement controller; no robot commands."""
import sys,time,unittest,json,xml.etree.ElementTree as E
from pathlib import Path
from unittest.mock import Mock,patch
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'mujoco/scripts'))
def model_dir():
 data=json.loads((ROOT/'config/robot_installation.json').read_text())
 return ROOT/'mujoco/models/measurement'/data.get('active_variant','left')
from run_measurement import Run,collision_entries,leaf_face_mask,allow_leaf_contacts,allow_plant_contacts
from tool_geometry import orientation_from_normal,normal_preserving_rotations,wrist_rotated_tool_orientation
class Tests(unittest.TestCase):
 def setUp(self):
  self.r=object.__new__(Run);self.r.joints=E.parse(model_dir()/'robot.urdf').getroot().findall('joint');self.r.states={f'joint{i}':0. for i in range(1,9)};self.r.states.update(joint7=.035,joint8=-.035)
 def test_checked_matrix_blocks_world_and_nonadjacent_links(self):
  names=['link1','link2','spad_body','plant_obstacle','ground']
  entries=collision_entries(names,{frozenset(['link1','link2'])})
  self.assertTrue(entries[0].enabled[1]);self.assertFalse(entries[0].enabled[2]);self.assertFalse(entries[2].enabled[3]);self.assertFalse(entries[2].enabled[4])
 def test_debug_matrix_allows_self_and_environment_then_restores(self):
  names=['link1','spad_body','plant_obstacle','ground']
  self.assertTrue(all(all(row.enabled) for row in collision_entries(names,set(),True)))
  self.assertFalse(collision_entries(names,set(),False)[0].enabled[1])
 def test_debug_requires_owned_simulation_before_any_launch(self):
  from types import SimpleNamespace
  with self.assertRaisesRegex(ValueError,'--launch-sim'):Run(SimpleNamespace(ignore_collisions=True,launch_sim=False))
 def test_rotations_preserve_normal_and_are_distinct(self):
  matrices=list(normal_preserving_rotations([.6,0,.8],[0,30,-30,180]))
  for angle,R in matrices:
   np.testing.assert_allclose(R[:,1],[.6,0,.8],atol=1e-12)
   np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-12)
  self.assertFalse(np.allclose(matrices[0][1],matrices[1][1]))
 def test_orientation_search_checks_both_endpoints_and_restores_debug(self):
  r=self.r;r.ignore_collisions=True;r.cfg={'position_tolerance_m':.005,'orientation_tolerance_rad':.05};r.move_cfg={'group':'arm'}
  r.environment=Mock();r.event=Mock();r.fresh=lambda:True;r.ik=Mock();r.valid=Mock();r.node=Mock()
  r.fk=lambda *args:{'link6':np.eye(4),'spad_measurement_tip':np.eye(4)}
  response=Mock();response.error_code.val=1;response.solution.joint_state.name=list(r.states);response.solution.joint_state.position=list(r.states.values())
  rejected=Mock();rejected.error_code.val=-31
  r.diagnose_ik_failure=Mock()
  r.wait=Mock(side_effect=[rejected,response,response])
  r.log_state_validity=Mock(return_value=Mock(valid=True,contacts=[],constraint_result=[]))
  with patch('piper_spad_ros.motion_runtime.normal_preserving_rotations',return_value=[(0,np.eye(3)),(30,np.eye(3))]),patch('piper_spad_ros.motion_runtime.to_msg') as msg:
   from geometry_msgs.msg import PoseStamped
   msg.return_value=PoseStamped()
   r.select_orientation(np.zeros(3),np.zeros(3),[0,0,1])
  self.assertTrue(r.ignore_collisions);self.assertEqual(r.ik.call_async.call_count,3);self.assertEqual(r.valid.call_async.call_count,0)
  for call in r.ik.call_async.call_args_list:self.assertTrue(call.args[0].ik_request.avoid_collisions)
  self.assertEqual(r.event.call_args.args[0],'ORIENTATION_SELECTED');self.assertEqual(r.event.call_args.kwargs['angle_deg'],30)
 def test_no_orientation_does_not_send_motion(self):
  r=self.r;r.ignore_collisions=False;r.cfg={'normal_rotation_angles_deg':[0]};r.move_cfg={'group':'arm'};r.environment=Mock();r.event=Mock();r.fresh=lambda:True;r.ik=Mock();r.node=Mock();r.motion=Mock()
  response=Mock();response.error_code.val=-31;r.wait=lambda *a:response
  with patch('piper_spad_ros.motion_runtime.to_msg') as msg:
   from geometry_msgs.msg import PoseStamped
   msg.return_value=PoseStamped()
   with self.assertRaisesRegex(RuntimeError,'No orientation'):r.select_orientation(np.zeros(3),np.zeros(3),[0,0,1])
  r.motion.start.assert_not_called()
 def test_ignore_entire_plant_preserves_self_and_ground(self):
  names=['arm','spad_body','plant_leaves','target_leaf_patch','plant_obstacle','ground']
  rows=collision_entries(names,allow_plant_contacts(set(),names[:2],True))
  for i in [0,1]:
   for j in [2,3,4]:self.assertTrue(rows[i].enabled[j]);self.assertTrue(rows[j].enabled[i])
   self.assertFalse(rows[i].enabled[5])
  self.assertFalse(rows[0].enabled[1])
  self.assertFalse(collision_entries(names,allow_plant_contacts(set(),names[:2],False))[0].enabled[4])
 def test_leaf_contact_preserves_solid_and_self_collisions(self):
  names=['arm','spad_body','plant_leaves','target_leaf_patch','plant_obstacle','ground']
  allowed=allow_leaf_contacts(set(),names[:2],True);rows=collision_entries(names,allowed)
  self.assertTrue(rows[0].enabled[2]);self.assertTrue(rows[1].enabled[3])
  self.assertFalse(rows[0].enabled[1]);self.assertFalse(rows[0].enabled[4]);self.assertFalse(rows[1].enabled[5])
  self.assertFalse(collision_entries(names,allow_leaf_contacts(set(),names[:2],False))[0].enabled[2])
 def test_leaf_partition_excludes_soil_and_pot(self):
  m={'parts':[{'node':'soil','triangles':2},{'node':'leaves','triangles':3},{'node':'pot','triangles':1}]}
  np.testing.assert_array_equal(leaf_face_mask(m,6,['leaves']),[False,False,True,True,True,False])
  with self.assertRaises(ValueError):leaf_face_mask(m,7,['leaves'])
  with self.assertRaises(ValueError):leaf_face_mask(m,6,['unknown'])
 def test_wrist_rotation_matches_actual_joint6_fk(self):
  r=self.r;r.states.update(joint1=.3,joint2=1.,joint3=-1.,joint4=.2,joint5=.6,joint6=-.5)
  before=r.fk();offset=np.linalg.inv(before['link6'])@before['spad_measurement_tip']
  joint=next(j for j in r.joints if j.get('name')=='joint6');axis=np.fromstring(joint.find('axis').get('xyz'),sep=' ')
  expected=wrist_rotated_tool_orientation(before['spad_measurement_tip'][:3,:3],offset[:3,:3],axis,180)
  r.states['joint6']+=np.pi;after=r.fk()
  np.testing.assert_allclose(expected,after['spad_measurement_tip'][:3,:3],atol=1e-10)
 def test_empirical_offset_is_base_frame_translation(self):
  self.r.cfg={'flange_offset_base_m':[.01,-.02,.03]}
  desired=np.eye(4);desired[:3,:3]=orientation_from_normal([1,0,0]);offset=np.eye(4);offset[:3,3]=[.1,.2,.3]
  expected=desired@np.linalg.inv(offset)
  actual=self.r.flange_target(desired,offset)
  np.testing.assert_allclose(actual[:3,3],expected[:3,3]+[.01,-.02,.03])
  np.testing.assert_allclose(actual[:3,:3],expected[:3,:3])
  np.testing.assert_allclose(self.r.flange_target(desired,offset,False),expected)
 def exercise_flange_arrival(self,converge,position_error=.01,orientation_error=0.):
  r=self.r;r.cfg={'position_tolerance_m':.005,'orientation_tolerance_rad':.05,'flange_correction':{'max_attempts':2,'max_translation_step_m':.003,'settle_timeout_s':.05}};r.move_cfg={'settle_samples':1};r.stamp=0;r.event=Mock();r.fresh=lambda:True;r.run_operation=Mock();commands=[]
  r.motion=Mock();r.motion.start.side_effect=lambda p:commands.append(p) or str(len(commands))
  def fk():
   from scipy.spatial.transform import Rotation
   f=np.eye(4)
   if commands and not (converge and len(commands)>1):
    f[0,3]=-position_error;f[:3,:3]=Rotation.from_rotvec([0,0,orientation_error]).as_matrix()
   tip=f.copy();tip[1,3]=.1
   return {'link6':f,'spad_measurement_tip':tip}
  r.fk=fk
  def spin():r.stamp+=1
  r.spin=spin
  clock=[0.]
  def now():clock[0]+=.01;return clock[0]
  with patch('piper_spad_ros.motion_runtime.time.monotonic',side_effect=now):
   if converge:r.move_tip([0,.1,0],np.eye(3),'INSERT')
   else:
    with self.assertRaisesRegex(RuntimeError,'Flange outside'):r.move_tip([0,.1,0],np.eye(3),'INSERT')
  return commands,r.event
 def test_flange_correction_is_bounded_and_reached_after_feedback(self):
  commands,event=self.exercise_flange_arrival(True)
  self.assertEqual(len(commands),2);self.assertAlmostEqual(commands[1].position[0],.003)
  self.assertEqual(event.call_args.args[0],'INSERT_REACHED')
 def test_flange_correction_exhaustion_never_reports_reached(self):
  commands,event=self.exercise_flange_arrival(False)
  self.assertEqual(len(commands),3)
  self.assertAlmostEqual(commands[-1].position[0],.006)
  self.assertFalse(any(c.args[0]=='INSERT_REACHED' for c in event.call_args_list))
 def test_position_only_correction_preserves_valid_orientation(self):
  commands,event=self.exercise_flange_arrival(True,position_error=.01,orientation_error=.04)
  self.assertEqual(len(commands),2)
  np.testing.assert_allclose(commands[1].quaternion,commands[0].quaternion)
  correction=next(c.kwargs for c in event.call_args_list if c.args[0]=='INSERT_CORRECTION')
  np.testing.assert_array_equal(correction['rotation_step_rad'],[0,0,0])
  self.assertAlmostEqual(np.linalg.norm(correction['translation_step_m']),.003)
 def test_orientation_only_correction_preserves_valid_position(self):
  commands,event=self.exercise_flange_arrival(True,position_error=.004,orientation_error=.08)
  self.assertEqual(len(commands),2)
  np.testing.assert_allclose(commands[1].position,commands[0].position)
  correction=next(c.kwargs for c in event.call_args_list if c.args[0]=='INSERT_CORRECTION')
  np.testing.assert_array_equal(correction['translation_step_m'],[0,0,0])
  self.assertAlmostEqual(np.linalg.norm(correction['rotation_step_rad']),np.deg2rad(1.))
 def test_spad_pressing_contacts_preserve_ground_and_other_links(self):
  pairs={frozenset([p.get('link1'),p.get('link2')]) for p in E.parse(model_dir()/'robot.srdf').findall('disable_collisions')}
  names=['link7','spad_upper_jaw','spad_body','ground','link3']
  rows=collision_entries(names,pairs)
  self.assertTrue(rows[0].enabled[1]);self.assertTrue(rows[1].enabled[0])
  self.assertTrue(rows[0].enabled[2]);self.assertTrue(rows[2].enabled[0])
  self.assertFalse(rows[0].enabled[3]);self.assertFalse(rows[4].enabled[2])
 def test_timed_press_releases_after_three_seconds_without_closed_arrival(self):
  r=self.r;r.cfg={'hold_s':3.};r.check_gripper_sweep=Mock();r.head=Mock();r.head.start.side_effect=['close','open'];r.event=Mock();r.run_operation=Mock();r.fresh=lambda:True;r.head.fresh.return_value=True
  clock=[0.]
  def spin():clock[0]+=.1
  r.spin=spin
  with patch('piper_spad_ros.motion_runtime.time.monotonic',side_effect=lambda:clock[0]):r.timed_gripper_press()
  self.assertEqual([c.args[0] for c in r.head.start.call_args_list],[True,False])
  self.assertGreaterEqual(clock[0],3.);self.assertLess(clock[0],3.11)
  r.run_operation.assert_called_once_with(r.head,'open');r.head.poll.assert_not_called()
 def test_timed_press_attempts_release_on_feedback_loss(self):
  r=self.r;r.cfg={'hold_s':3.};r.check_gripper_sweep=Mock();r.head=Mock();r.head.start.side_effect=['close','open'];r.event=Mock();r.run_operation=Mock();r.fresh=lambda:False;r.spin=lambda:None
  with self.assertRaisesRegex(RuntimeError,'Feedback lost'):r.timed_gripper_press()
  self.assertEqual([c.args[0] for c in r.head.start.call_args_list],[True,False])
 def test_collision_blocks_timed_press(self):
  r=self.r;r.check_gripper_sweep=Mock(side_effect=RuntimeError('collision'));r.head=Mock()
  with self.assertRaisesRegex(RuntimeError,'collision'):r.timed_gripper_press()
  r.head.start.assert_not_called()
 def test_gripper_has_one_active_position_control_path(self):
  scene=E.parse(model_dir()/'scene.xml')
  robot=E.parse(model_dir()/'robot.urdf')
  for name in ['joint7','joint8']:
   a=scene.find(f"actuator/position[@joint='{name}']")
   self.assertEqual(float(a.get('kp')),0.);self.assertEqual(float(a.get('kv')),0.)
   joint=robot.find(f"ros2_control/joint[@name='{name}']")
   self.assertIsNotNone(joint.find("command_interface[@name='position_pid']"))
   self.assertGreater(float(joint.find("param[@name='position_kp']").text),0.)
 def test_normal_orientation_is_right_handed(self):
  for normal in ([.6,0,.8],[-1,0,0],[0,0,-1]):
   R=orientation_from_normal(normal);np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-12);self.assertAlmostEqual(np.linalg.det(R),1.)
   np.testing.assert_allclose(R[:,1],normal)
 def test_wrong_normal_frame_projection_is_rejected(self):
  R=orientation_from_normal([0,1,0]);np.testing.assert_allclose(R[:,1],[0,1,0])
 def test_right_finger_tcp_is_dynamic(self):
  opened=self.r.fk();self.r.states['joint8']=0;closed=self.r.fk()
  self.assertTrue(np.allclose(opened['link6'],closed['link6']))
  self.assertAlmostEqual(np.linalg.norm(opened['spad_measurement_tip'][:3,3]-closed['spad_measurement_tip'][:3,3]),.035,places=7)
 def test_tool_goal_conversion_reaches_tip(self):
  tf=self.r.fk();offset=np.linalg.inv(tf['link6'])@tf['spad_measurement_tip'];desired=tf['spad_measurement_tip'].copy();desired[:3,3]+=[.03,.02,.01]
  flange=desired@np.linalg.inv(offset);np.testing.assert_allclose(flange@offset,desired,atol=1e-12)
 def test_stale_feedback_cancels_operation(self):
  self.r.cfg={'operation_timeout_s':1};self.r.spin=lambda:None;self.r.fresh=lambda:False
  port=Mock();port.poll.return_value='canceled'
  with self.assertRaisesRegex(RuntimeError,'stale'):self.r.run_operation(port,'1')
  port.cancel.assert_called_once_with('1')
 def test_collision_prevents_gripper_command(self):
  self.r.event=Mock();self.r.valid=Mock();self.r.wait=lambda f:Mock(valid=False,contacts=[]);self.r.head=Mock()
  with self.assertRaisesRegex(RuntimeError,'collision'):self.r.gripper(True)
  self.r.head.start.assert_not_called()
 def test_stale_or_nonfinite_joint_samples_rejected(self):
  from sensor_msgs.msg import JointState
  self.r.stamp=100;self.r.received=0
  msg=JointState(name=list(self.r.states),position=list(self.r.states.values()));msg.header.stamp.nanosec=100
  self.r.feedback(msg);self.assertEqual(self.r.received,0)
  msg.header.stamp.nanosec=101;msg.position[0]=float('nan');self.r.feedback(msg);self.assertEqual(self.r.received,0)
if __name__=='__main__':unittest.main()
