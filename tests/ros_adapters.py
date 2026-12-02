"""System ROS message and adapter contract tests; no DDS node or hardware."""
import json,sys,time,unittest
from pathlib import Path
from unittest.mock import Mock,patch
ROOT=Path(__file__).resolve().parents[1]
for sub in ('common/src','ros2/src'):sys.path.insert(0,str(ROOT/sub))
from builtin_interfaces.msg import Time
from sensor_msgs.msg import JointState
from piper_spad_core.contracts import Pose
from piper_spad_ros.adapters import to_msg,from_msg,pose_close,CartesianTopicMotion,GripperTopicHead
from piper_spad_ros.moveit import MoveItMotion,make_goal
class Tests(unittest.TestCase):
    def setUp(self):
        self.node=Mock();self.node.get_clock().now().to_msg.return_value=Time(sec=1)
        self.node.get_clock().now().nanoseconds=10**9
        self.cfg=json.loads((ROOT/'mujoco/config/control.json').read_text())
        self.pose=Pose((.2,0,.3),(1,0,0,0),'base_link')
    def test_planning_precision_separate_from_arrival(self):
        cfg=json.loads((ROOT/'config/real_robot/moveit.json').read_text())
        original=dict(cfg)
        cfg.update(planning_position_tolerance_m=.001,planning_orientation_tolerance_rad=.005)
        goal=make_goal(self.node,self.pose,cfg)
        c=goal.request.goal_constraints[0]
        self.assertEqual(c.position_constraints[0].constraint_region.primitives[0].dimensions[0],.001)
        self.assertEqual(c.orientation_constraints[0].absolute_x_axis_tolerance,.005)
        self.assertEqual(cfg['position_tolerance_m'],original['position_tolerance_m'])
        self.assertEqual(cfg['orientation_tolerance_rad'],original['orientation_tolerance_rad'])
        default=make_goal(self.node,self.pose,original).request.goal_constraints[0]
        self.assertEqual(default.orientation_constraints[0].absolute_x_axis_tolerance,original['orientation_tolerance_rad'])
    def test_quaternion_roundtrip(self):self.assertEqual(from_msg(to_msg(self.pose,self.node,'base_link')),self.pose)
    def test_frame_not_relabelled(self):
        with self.assertRaises(ValueError):to_msg(self.pose,self.node,'robot_base')
    def test_quaternion_sign(self):self.assertTrue(pose_close(self.pose,Pose(self.pose.position,(-1,0,0,0),'base_link'),.001,.01))
    def test_real_cannot_use_sim_topic(self):
        self.cfg['backend']='real'
        with self.assertRaises(ValueError):CartesianTopicMotion(self.node,self.cfg)
        with self.assertRaises(ValueError):GripperTopicHead(self.node,self.cfg)
    def test_pose_stale_and_repeated_stamp(self):
        port=CartesianTopicMotion(self.node,self.cfg);msg=to_msg(self.pose,self.node,'base_link')
        port._feedback(msg);port._feedback(msg);self.assertEqual(port.sequence,1)
        port.received=time.monotonic()-1;self.assertFalse(port.fresh())
    def test_joint_order_and_repeated_feedback(self):
        port=GripperTopicHead(self.node,self.cfg)
        msg=JointState(name=['joint8','joint1','joint7'],position=[-.02,1.,.02]);msg.header.stamp=Time(sec=1)
        port._feedback(msg);self.assertEqual(port.latest,[.02,-.02]);port._feedback(msg);self.assertEqual(port.sequence,1)
    def test_real_execution_gates(self):
        cfg=json.loads((ROOT/'config/real_robot/moveit.json').read_text())
        with patch('piper_spad_ros.moveit.ActionClient'):
            adapter=MoveItMotion(self.node,cfg)
            with self.assertRaises(RuntimeError):adapter.start(self.pose)
            adapter.client.send_goal_async.assert_not_called()
    def test_plan_success_is_not_arrival(self):
        from action_msgs.msg import GoalStatus
        cfg=json.loads((ROOT/'config/real_robot/moveit.json').read_text())
        with patch('piper_spad_ros.moveit.ActionClient'):
            adapter=MoveItMotion(self.node,cfg)
            key=adapter.plan(self.pose)
            response=Mock();response.status=GoalStatus.STATUS_SUCCEEDED;response.result.error_code.val=1
            adapter.sent.done.return_value=True
            handle=adapter.sent.result.return_value;handle.accepted=True
            handle.get_result_async.return_value.done.return_value=True
            handle.get_result_async.return_value.result.return_value=response
            self.assertEqual(adapter.poll(key),'planned')
    def test_repeated_feedback_cannot_settle(self):
        port=CartesianTopicMotion(self.node,self.cfg)
        msg=to_msg(self.pose,self.node,'base_link');port._feedback(msg)
        key=port.start(self.pose)
        for _ in range(20):
            port._feedback(msg);self.assertEqual(port.poll(key),'executing')
    def test_plan_only_goal(self):
        cfg=json.loads((ROOT/'config/real_robot/moveit.json').read_text())
        goal=make_goal(self.node,self.pose,cfg)
        self.assertTrue(goal.planning_options.plan_only)
        self.assertEqual(goal.request.goal_constraints[0].position_constraints[0].link_name,'link6')
if __name__=='__main__':unittest.main()
