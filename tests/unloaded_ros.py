"""Unloaded experiment through real ROS actions, exclusively fake driver topics."""
import sys,json,time,tempfile,threading
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
for s in ('real_robot/scripts','ros2/src'):sys.path.insert(0,str(ROOT/s))
from unloaded_experiment import Experiment,small_target
from piper_spad_ros.official_bridge import OfficialBridge
from piper_spad_ros.official_protocol import ARM,arm_limits
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState

def main():
 cfg=json.loads((ROOT/'config/real_robot/unloaded_bridge.json').read_text());cfg['robot_urdf']=str((ROOT/cfg['robot_urdf']).resolve())
 for k in ('feedback_topic','command_topic','state_topic','arm_action','gripper_action'):cfg[k]='/spad_unloaded_test'+cfg[k]
 rclpy.init();bridge=OfficialBridge(cfg);driver=Node('unloaded_fake_driver');state=[0.]*6+[.04];commands=[]
 pub=driver.create_publisher(JointState,cfg['feedback_topic'],10)
 def feedback():
  m=JointState();m.header.stamp=driver.get_clock().now().to_msg();m.name=ARM+['gripper'];m.position=state.copy();pub.publish(m)
 def command(m):commands.append(list(m.position));state[:]=m.position
 driver.create_subscription(JointState,cfg['command_topic'],command,10);driver.create_timer(.02,feedback)
 with tempfile.TemporaryDirectory() as tmp:
  exp=Experiment(cfg,Path(tmp));ex=MultiThreadedExecutor(num_threads=6)
  for n in (bridge,driver,exp):ex.add_node(n)
  thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
  try:
   assert exp.arm.wait_for_server(timeout_sec=5) and exp.grip.wait_for_server(timeout_sec=5)
   end=time.monotonic()+5
   while (exp.q is None or bridge.pub.get_subscription_count()!=1) and time.monotonic()<end:time.sleep(.05)
   initial=exp.actual();target=small_target(initial[:6],arm_limits(cfg['robot_urdf']),3);assert not commands
   exp.move(target,'OUTBOUND');exp.move(initial[:6],'RETURN');exp.press()
   np.testing.assert_allclose(exp.actual()[:6],initial[:6],atol=.005);assert abs(exp.actual()[6]-.025)<.002
   assert all(np.max(np.abs(q[:5]))<1e-8 for q in commands)
   report={'state':'PASS','physical_hardware_used':False,'checks':['preview sends no commands','joint6 +3deg and return','other five arm joints held','close 3 seconds then verified open'],'commands_received_by_fake_driver':len(commands)}
   (ROOT/'reports/unloaded_experiment_validation.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
  finally:
   ex.shutdown(timeout_sec=5);thread.join(5)
   for n in (exp,bridge,driver):n.destroy_node()
   rclpy.shutdown()
if __name__=='__main__':main()
