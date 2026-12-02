"""Real ROS transport contract test with an in-process fake driver; NEVER CAN."""
import sys,json,time,threading,tempfile
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'ros2/src'))
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory,GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from piper_spad_ros.official_bridge import OfficialBridge
from piper_spad_ros.official_protocol import ARM

def wait(future,timeout=15):
 end=time.monotonic()+timeout
 while not future.done():
  if time.monotonic()>end:raise TimeoutError('Test future')
  time.sleep(.01)
 return future.result()

def main():
 cfg=json.loads((ROOT/'config/real_robot/official_bridge.json').read_text());cfg['execution_enabled']=True
 # Fixture only: no robot model/driver or official launch is started.
 with tempfile.TemporaryDirectory() as tmp:
  p=Path(tmp)/'test.urdf';p.write_text('<robot name="fixture">'+''.join(f'<joint name="{n}"><limit lower="-2" upper="2" velocity="1"/></joint>' for n in ARM)+'<joint name="joint7"><limit upper="0.035"/></joint><joint name="joint8"><limit lower="-0.035"/></joint></robot>');cfg['robot_urdf']=str(p)
  for key in ('feedback_topic','command_topic','state_topic','arm_action','gripper_action'):cfg[key]='/spad_bridge_test'+cfg[key]
  rclpy.init();bridge=OfficialBridge(cfg);driver=Node('spad_fake_driver_test');state=[0.]*6+[.07];commands=[];stream=[True];closing_blocked=[False]
  pub=driver.create_publisher(JointState,cfg['feedback_topic'],10)
  def feedback():
   if not stream[0]:return
   m=JointState();m.header.stamp=driver.get_clock().now().to_msg();m.name=ARM+['gripper'];m.position=state.copy();pub.publish(m)
  def command(m):
   commands.append(list(m.position));state[:6]=m.position[:6]
   if not closing_blocked[0] or m.position[6]>.01:state[6]=m.position[6]
  driver.create_subscription(JointState,cfg['command_topic'],command,10);driver.create_timer(.02,feedback)
  executor=MultiThreadedExecutor(num_threads=6);executor.add_node(bridge);executor.add_node(driver);thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
  arm=ActionClient(driver,FollowJointTrajectory,cfg['arm_action']);grip=ActionClient(driver,GripperCommand,cfg['gripper_action']);checks=[]
  try:
   assert arm.wait_for_server(timeout_sec=5) and grip.wait_for_server(timeout_sec=5)
   end=time.monotonic()+5
   while (not bridge.fresh() or bridge.pub.get_subscription_count()!=1) and time.monotonic()<end:time.sleep(.02)
   assert bridge.fresh();np.testing.assert_allclose(bridge.actual[6:],[.035,-.035]);assert not commands;checks.append('actual feedback normalized without unsolicited commands')
   g=FollowJointTrajectory.Goal();g.trajectory.joint_names=ARM
   for sec,q in [(0,0.),(1,.1)]:
    pt=JointTrajectoryPoint();pt.positions=[q]*6;pt.time_from_start.sec=sec;g.trajectory.points.append(pt)
   h=wait(arm.send_goal_async(g));assert h.accepted;res=wait(h.get_result_async());assert res.status==4,res;checks.append('trajectory succeeds on actual feedback')
   closing_blocked[0]=True
   def grip_goal(q):
    g=GripperCommand.Goal();g.command.position=q;g.command.max_effort=1.;return wait(grip.send_goal_async(g))
   close=grip_goal(0.);assert close.accepted;time.sleep(.25)
   opened=grip_goal(.035);assert opened.accepted;assert wait(opened.get_result_async()).status==4;assert wait(close.get_result_async()).status==6;assert all(np.allclose(q[:6],[.1]*6) for q in commands[-10:]);checks.append('open preempts blocked close and preserves all six arm targets')
   g.trajectory.points[0].positions=[.1]*6;g.trajectory.points[-1].positions=[.2]*6
   h=wait(arm.send_goal_async(g));assert h.accepted;time.sleep(.12);wait(h.cancel_goal_async());assert wait(h.get_result_async()).status==5;checks.append('arm cancellation requests actual hold')
   time.sleep(.1);start=list(state[:6]);g.trajectory.points[0].positions=start;g.trajectory.points[-1].positions=[q+.1 for q in start]
   h=wait(arm.send_goal_async(g));assert h.accepted;stream[0]=False;res=wait(h.get_result_async());assert res.status==6;checks.append('feedback loss aborts execution')
   print(json.dumps({'state':'PASS','hardware_started':False,'checks':checks},indent=2))
  finally:
   executor.shutdown(timeout_sec=5);thread.join(5);bridge.destroy_node();driver.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
