#!/usr/bin/env python3
"""Unloaded arm commissioning. Preview by default; explicit onsite confirmation.
Uses the same FollowJointTrajectory / GripperCommand bridge as measurement.
No enable service calls, camera targets, MoveIt or automatic collision checking.
"""
import argparse,json,sys,time,threading
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2/src'))
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory,GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from rcl_interfaces.srv import GetParameters
from piper_spad_ros.official_protocol import ARM,MODEL,arm_limits

def small_target(actual,limits,delta_deg):
    q=np.asarray(actual,dtype=float)
    if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('Invalid actual joints')
    if not np.isfinite(delta_deg) or not .5<=abs(delta_deg)<=3:raise ValueError('Joint6 delta must be 0.5..3 degrees (signed)')
    if np.any(q<limits[:,0]) or np.any(q>limits[:,1]):raise ValueError('Actual joints outside URDF limits')
    target=q.copy();target[5]+=np.deg2rad(delta_deg)
    if np.any(target<limits[:,0]) or np.any(target>limits[:,1]):raise ValueError('Target exceeds URDF limits; choose opposite delta sign')
    return target

class Experiment(Node):
    def __init__(self,cfg,path):
        super().__init__('piper_spad_unloaded_experiment');self.cfg=cfg;self.path=path;self.q=None;self.stamp=-1;self.received=0.;self.lock=threading.Lock();self.active=[];self.stopping=False
        self.create_subscription(JointState,cfg['state_topic'],self.feedback,qos_profile_sensor_data)
        self.arm=ActionClient(self,FollowJointTrajectory,cfg['arm_action']);self.grip=ActionClient(self,GripperCommand,cfg['gripper_action'])
    def feedback(self,m):
        if len(m.name)!=len(m.position) or len(set(m.name))!=len(m.name):return
        values=dict(zip(m.name,m.position));stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if not all(n in values and np.isfinite(values[n]) for n in MODEL):return
        if abs(self.get_clock().now().nanoseconds-stamp)>5e8:return
        with self.lock:
            if stamp<=self.stamp:return
            self.q=np.array([values[n] for n in MODEL]);self.stamp=stamp;self.received=time.monotonic()
    def actual(self):
        with self.lock:
            if self.q is None or time.monotonic()-self.received>.5:raise RuntimeError('No fresh actual feedback')
            return self.q.copy()
    def event(self,stage,**data):
        out={'stage':stage,'wall_time':time.time(),**data}
        try:out['joints']=self.actual().tolist()
        except RuntimeError:pass
        with (self.path/'events.jsonl').open('a') as f:f.write(json.dumps(out)+'\n')
        print(stage,data,flush=True)
    def wait(self,f,seconds=10,feedback=True):
        end=time.monotonic()+seconds
        while not f.done():
            if feedback:self.actual()
            if time.monotonic()>end:raise TimeoutError('Action/service timeout')
            time.sleep(.01)
        return f.result()
    def send(self,client,goal):
        if not client.server_is_ready():raise RuntimeError('Action server missing')
        future=client.send_goal_async(goal)
        # Register accepted goals even if interrupted while awaiting acceptance.
        def accepted(f):
            h=f.result()
            if h is not None and h.accepted:
                self.active.append(h)
                if self.stopping:h.cancel_goal_async()
        future.add_done_callback(accepted)
        h=self.wait(future)
        if not h.accepted:raise RuntimeError('Goal rejected')
        return h
    def reached(self,h,timeout=12):
        r=self.wait(h.get_result_async(),timeout)
        if r.status!=4:raise RuntimeError(f'Action failed, status={r.status}, result={r.result}')
        if h in self.active:self.active.remove(h)
        return r
    def driver_check(self):
        c=self.create_client(GetParameters,'/piper_ctrl_single_node/get_parameters')
        if not c.wait_for_service(timeout_sec=3):raise RuntimeError('Expected project official driver not found')
        req=GetParameters.Request();req.names=['gripper_val_mutiple','gripper_exist']
        response=self.wait(c.call_async(req),3)
        if len(response.values)!=2 or response.values[0].integer_value!=1 or not response.values[1].bool_value:raise RuntimeError('Driver must use gripper_exist=true and multiplier=1')
        self.destroy_client(c)
    def move(self,target,stage):
        initial=self.actual()[:6];goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=ARM
        for seconds,q in [(0,initial),(4,target)]:
            p=JointTrajectoryPoint();p.positions=list(map(float,q));p.time_from_start.sec=seconds;goal.trajectory.points.append(p)
        self.event(stage,target_rad=np.asarray(target).tolist());self.reached(self.send(self.arm,goal));self.event(stage+'_REACHED')
    def gripper(self,position):
        g=GripperCommand.Goal();g.command.position=float(position);g.command.max_effort=.5
        return self.send(self.grip,g)
    def press(self):
        self.event('OPEN');self.reached(self.gripper(.025))
        self.event('CLOSE_3_SECONDS');close=self.gripper(0.);result=close.get_result_async();start=time.monotonic()
        try:
            while time.monotonic()-start<3:
                self.actual()
                if result.done() and result.result().status!=4:raise RuntimeError('Closing action failed')
                time.sleep(.01)
        finally:
            self.event('RELEASE',elapsed_s=time.monotonic()-start)
            self.reached(self.gripper(.025));self.event('OPEN_REACHED')
        if close in self.active:self.active.remove(close)
    def cancel_all(self):
        self.stopping=True
        for h in list(self.active):
            try:self.wait(h.cancel_goal_async(),2,feedback=False)
            except Exception:pass
        self.event('CANCEL_REQUESTED')

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--execute',action='store_true');p.add_argument('--stage',choices=['arm','gripper','both'],default='arm');p.add_argument('--delta-deg',type=float,default=3.);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    cfg=json.loads((ROOT/'config/real_robot/unloaded_bridge.json').read_text());limits=arm_limits(ROOT/cfg['robot_urdf'])
    a.output.mkdir(parents=True,exist_ok=False);rclpy.init();node=Experiment(cfg,a.output)
    def spin():
        try:rclpy.spin(node)
        except rclpy.executors.ExternalShutdownException:pass
    thread=threading.Thread(target=spin,daemon=True);thread.start();report={'state':'FAILED','execute_requested':a.execute,'stage':a.stage}
    try:
        end=time.monotonic()+10
        while node.q is None and time.monotonic()<end:time.sleep(.05)
        initial=node.actual();target=small_target(initial[:6],limits,a.delta_deg);node.driver_check()
        plan={'stage':a.stage,'joint6_delta_deg':a.delta_deg,'outbound_seconds':4,'return_seconds':4,'driver_speed_percent':5,'initial_rad':initial[:6].tolist(),'target_rad':target.tolist(),'gripper_total_open_m':.05,'gripper_total_closed_m':0,'press_seconds':3,'collision_checked':False}
        (a.output/'plan.json').write_text(json.dumps(plan,indent=2)+'\n');print(json.dumps(plan,indent=2))
        if a.execute:
            answer=input('确认空载、周围无障碍、急停可用且已完成使能（使能本身可能闭爪）。输入 EXECUTE 执行以上选定阶段：')
            if answer!='EXECUTE':raise RuntimeError('Execution not confirmed')
            if np.max(np.abs(node.actual()[:6]-initial[:6]))>.005:raise RuntimeError('Arm moved since preview; rerun')
            node.driver_check()
            if a.stage in ('arm','both'):
                node.move(target,'OUTBOUND');node.move(initial[:6],'RETURN')
            if a.stage in ('gripper','both'):node.press()
            report['state']='COMPLETED'
        else:report['state']='PREVIEW_ONLY'
    except (Exception,KeyboardInterrupt) as exc:
        report['error']=str(exc) or 'Interrupted';node.cancel_all()
    finally:
        (a.output/'summary.json').write_text(json.dumps(report,indent=2)+'\n');rclpy.shutdown();thread.join(3);node.destroy_node()
    print(json.dumps(report,indent=2));return 0 if report['state']!='FAILED' else 1
if __name__=='__main__':raise SystemExit(main())
