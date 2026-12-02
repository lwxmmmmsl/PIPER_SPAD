"""Action-to-official-topic bridge. No CAN access, motor enable or mock feedback."""
import json
import threading
import time
import numpy as np
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory, GripperCommand
from .official_protocol import ARM, MODEL, normalize_feedback, command_values, arm_limits, trajectory_samples, interpolate

class OfficialBridge(Node):
    def __init__(self,cfg):
        super().__init__('piper_spad_official_bridge')
        if cfg.get('execution_enabled') is not True: raise ValueError('Bridge execution disabled')
        if cfg['driver_gripper_multiplier'] != 1: raise ValueError('Driver gripper_val_mutiple must be 1')
        self.cfg=cfg;self.limits=arm_limits(cfg['robot_urdf'])
        model=ET.parse(cfg['robot_urdf'])
        self.finger_max=min(float(model.find("joint[@name='joint7']/limit").get('upper')), -float(model.find("joint[@name='joint8']/limit").get('lower')), .04)
        if not 0<self.finger_max<=.04:raise ValueError('Invalid model finger limits')
        for key in ('rate_hz','feedback_timeout_s','max_joint_speed_rad_s','path_tolerance_rad','goal_tolerance_rad','settle_timeout_s','gripper_tolerance_m'):
            if not np.isfinite(cfg[key]) or cfg[key]<=0:raise ValueError('Invalid '+key)
        if not 10<=cfg['rate_hz']<=100:raise ValueError('rate_hz outside 10..100')
        command_values([0.]*6,0.,cfg['speed_percent'],cfg['gripper_effort'])
        if len({cfg[k] for k in ('feedback_topic','command_topic','state_topic')})!=3:raise ValueError('Command and feedback topics must differ')
        self.lock=threading.RLock();self.actual=None;self.received=0.;self.stamp=-1
        self.arm_busy=False;self.grip_busy=False;self.generation=0;self.tokens={}
        self.arm_target=None;self.finger_target=None;self.effort=cfg['gripper_effort']
        self.pub=self.create_publisher(JointState,cfg['command_topic'],10)
        self.states=self.create_publisher(JointState,cfg['state_topic'],10)
        group=ReentrantCallbackGroup()
        self.create_subscription(JointState,cfg['feedback_topic'],self.feedback,qos_profile_sensor_data,callback_group=group)
        self.arm=ActionServer(self,FollowJointTrajectory,cfg['arm_action'],self.execute_arm,goal_callback=self.arm_goal,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
        self.grip=ActionServer(self,GripperCommand,cfg['gripper_action'],self.execute_grip,goal_callback=self.grip_goal,handle_accepted_callback=self.grip_accepted,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
    def fresh(self):return self.actual is not None and time.monotonic()-self.received<self.cfg['feedback_timeout_s']
    def feedback(self,msg):
        try:q=normalize_feedback(msg.name,msg.position)
        except (ValueError,KeyError):return
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        with self.lock:
            if stamp<=self.stamp or abs(self.get_clock().now().nanoseconds-stamp)>self.cfg['feedback_timeout_s']*1e9:return
            self.actual=np.asarray(q);self.received=time.monotonic();self.stamp=stamp
            if self.arm_target is None:self.arm_target=self.actual[:6].copy();self.finger_target=q[6]
            out=JointState();out.header=msg.header;out.name=MODEL;out.position=q;self.states.publish(out)
    def publish(self):
        # Called with lock. Each command carries both targets: never zero absent arm joints.
        if not self.fresh() or self.pub.get_subscription_count()!=1 or self.count_publishers(self.cfg['command_topic'])!=1 or self.count_publishers(self.cfg['feedback_topic'])!=1:raise RuntimeError('Missing fresh feedback or nonexclusive command/feedback endpoints')
        p,v,e=command_values(self.arm_target,self.finger_target,self.cfg['speed_percent'],self.effort)
        msg=JointState();msg.header.stamp=self.get_clock().now().to_msg();msg.name=ARM+['gripper'];msg.position=p;msg.velocity=v;msg.effort=e;self.pub.publish(msg)
    def hold(self):
        if self.fresh():
            self.arm_target=self.actual[:6].copy();self.finger_target=float(self.actual[6]);self.publish()
    def arm_goal(self,goal):
        with self.lock:
            if not self.fresh():
                self.get_logger().warning('拒绝机械臂轨迹：没有新鲜的 /joint_states_single 反馈')
                return GoalResponse.REJECT
            if self.arm_busy or self.grip_busy:
                self.get_logger().warning('拒绝机械臂轨迹：桥接器仍在执行上一条动作')
                return GoalResponse.REJECT
            # MoveIt 的 FollowJointTrajectory 通常会携带 header.stamp、路径/目标
            # 容差和 goal_time_tolerance。桥接器采用自己的实时反馈阈值，不能因为
            # 这些标准元数据存在就拒绝整个目标；真正不支持的多自由度轨迹仍拒绝。
            if goal.multi_dof_trajectory.points:
                self.get_logger().warning('拒绝机械臂轨迹：不支持 multi_dof_trajectory')
                return GoalResponse.REJECT
            try:trajectory_samples(goal.trajectory.joint_names,goal.trajectory.points,self.actual[:6],self.limits,self.cfg['max_joint_speed_rad_s'],start_tolerance=max(0.05, self.cfg['path_tolerance_rad']),retime=True)
            except ValueError as exc:
                self.get_logger().warning(f'拒绝机械臂轨迹: {exc}')
                return GoalResponse.REJECT
            self.arm_busy=True;return GoalResponse.ACCEPT
    def execute_arm(self,handle):
        result=FollowJointTrajectory.Result();success=False
        try:
            with self.lock:
                # MoveIt 读取状态与桥接器收到反馈存在一个 ROS 调度周期的延迟。
                # 使用与跟踪误差相同的容差，避免合法轨迹因 0.05 rad 起点差被拒绝。
                ts,qs=trajectory_samples(handle.request.trajectory.joint_names,handle.request.trajectory.points,self.actual[:6],self.limits,self.cfg['max_joint_speed_rad_s'],start_tolerance=max(0.05, self.cfg['path_tolerance_rad']),retime=True)
                self.finger_target=float(self.actual[6])
            start=time.monotonic();stable=0;seen=-1
            while True:
                with self.lock:
                    if handle.is_cancel_requested:handle.canceled();result.error_string='Canceled; measured hold requested';break
                    if not self.fresh():raise RuntimeError('Actual driver feedback stale')
                    elapsed=time.monotonic()-start;target=interpolate(ts,qs,elapsed)
                    error=float(np.max(np.abs(target-self.actual[:6])))
                    if error>self.cfg['path_tolerance_rad']:raise RuntimeError('Actual trajectory tracking error')
                    self.arm_target=target;self.publish()
                    if self.stamp!=seen:
                        seen=self.stamp;stable=stable+1 if elapsed>=ts[-1] and error<=self.cfg['goal_tolerance_rad'] else 0
                    fb=FollowJointTrajectory.Feedback();fb.joint_names=ARM;fb.actual.positions=self.actual[:6].tolist();fb.desired.positions=target.tolist();fb.error.positions=(target-self.actual[:6]).tolist();handle.publish_feedback(fb)
                    if stable>=5:handle.succeed();success=True;break
                    if elapsed>ts[-1]+self.cfg['settle_timeout_s']:raise RuntimeError('Actual final joint tolerance not reached')
                time.sleep(1/self.cfg['rate_hz'])
        except Exception as exc:
            result.error_code=result.PATH_TOLERANCE_VIOLATED;result.error_string=str(exc)
            if handle.is_active:handle.abort()
        finally:
            with self.lock:
                if not success:
                    try:self.hold()
                    except RuntimeError:pass
                self.arm_busy=False
        return result
    def grip_goal(self,goal):
        with self.lock:
            if self.arm_busy or not self.fresh():return GoalResponse.REJECT
            try:
                if not 0<=goal.command.position<=self.finger_max:raise ValueError('Finger model limit exceeded')
                command_values(self.actual[:6],goal.command.position,self.cfg['speed_percent'],goal.command.max_effort)
            except ValueError:return GoalResponse.REJECT
            self.grip_busy=True;return GoalResponse.ACCEPT
    def grip_accepted(self,handle):
        with self.lock:
            self.generation+=1;self.tokens[id(handle)]=self.generation
        handle.execute()
    def execute_grip(self,handle):
        result=GripperCommand.Result();start=time.monotonic();stable=0;seen=-1
        token=self.tokens[id(handle)]
        try:
            with self.lock:
                if token==self.generation:self.arm_target=self.actual[:6].copy()
            while True:
                with self.lock:
                    if token!=self.generation:handle.abort();break  # newer open goal owns output
                    if handle.is_cancel_requested:self.hold();handle.canceled();break
                    if not self.fresh():raise RuntimeError('Actual gripper feedback stale')
                    self.finger_target=handle.request.command.position;self.effort=handle.request.command.max_effort;self.publish()
                    result.position=float(self.actual[6]);result.effort=0.  # actual effort not mapped/validated
                    if self.stamp!=seen:
                        seen=self.stamp;stable=stable+1 if abs(result.position-self.finger_target)<=self.cfg['gripper_tolerance_m'] else 0
                    if stable>=5:result.reached_goal=True;handle.succeed();break
                    if time.monotonic()-start>10:raise RuntimeError('Gripper actual arrival timeout')
                time.sleep(1/self.cfg['rate_hz'])
        except Exception as exc:
            self.get_logger().error(str(exc))
            if handle.is_active:handle.abort()
        finally:
            with self.lock:
                self.tokens.pop(id(handle),None)
                if token==self.generation:
                    self.grip_busy=False
                    if not result.reached_goal:
                        try:self.hold()
                        except RuntimeError:pass
        return result

def main(config):
    cfg=json.loads(open(config).read())
    if cfg.get('execution_enabled') is not True:raise ValueError('Bridge execution disabled; no ROS/CAN initialized')
    rclpy.init();node=OfficialBridge(cfg);executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    finally:executor.shutdown();node.destroy_node();rclpy.shutdown()
