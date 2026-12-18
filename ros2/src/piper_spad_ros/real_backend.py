"""ROS hardware ports for the same measurement and arrival code as MuJoCo.

Requires a calibrated URDF and verified external MoveGroup/GripperCommand servers.
Does not start CAN, enable motors, or reuse the simulation collision exclusions.
"""
import json
import subprocess
import time
import xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from piper_msgs.msg import PosCmd
from piper_msgs.srv import Enable
from control_msgs.action import GripperCommand
from action_msgs.msg import GoalStatus
from moveit_msgs.srv import GetPositionIK, GetStateValidity, GetPlanningScene
from .motion_runtime import RosMotionMixin
from .moveit import MoveItMotion
from .adapters import from_msg, pose_close
from piper_spad_core.contracts import Pose
from piper_spad_core.measurement import run_measurements

ROOT = Path(__file__).resolve().parents[3]


def validate_deployment(cfg):
    required = ('execution_enabled', 'tool_calibrated', 'controller_verified',
                'planning_scene_verified', 'camera_calibrated', 'gripper_verified')
    missing = [key for key in required if cfg.get(key) is not True]
    if missing:
        raise ValueError('Real deployment not verified: ' + ', '.join(missing))
    if cfg.get('ignore_plant_collisions') or cfg.get('allow_leaf_contact'):
        raise ValueError('Simulation plant collision bypass is not a real deployment setting')
    for key in ('capture_command',):
        if not isinstance(cfg.get(key), list) or not cfg[key] or not all(isinstance(x,str) for x in cfg[key]):
            raise ValueError(key + ' must be a nonempty argument list')
    for name in (() if cfg.get('named_joint_targets') else ('sleep_pose', 'readout_pose')):
        T=np.asarray(cfg.get(name),dtype=float)
        if T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1]) or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-5) or not np.isclose(np.linalg.det(T[:3,:3]),1):
            raise ValueError(name+' must be a calibrated rigid 4x4 transform')
    for key in ('hold_s','position_tolerance_m','orientation_tolerance_rad','operation_timeout_s'):
        if type(cfg.get(key)) not in (int,float) or not np.isfinite(cfg[key]) or cfg[key]<=0:raise ValueError('Invalid '+key)
    if cfg['hold_s']>30:raise ValueError('hold_s must not exceed 30')
    correction=cfg.get('flange_correction',{})
    if type(correction.get('max_attempts',2)) is not int or not 0<=correction.get('max_attempts',2)<=5:raise ValueError('Invalid correction count')
    for key,default,cap in [('max_translation_step_m',.003,.01),('max_rotation_step_deg',1.,5.),('settle_timeout_s',2.,10.)]:
        v=correction.get(key,default)
        if type(v) not in (int,float) or not np.isfinite(v) or not 0<v<=cap:raise ValueError('Invalid correction '+key)
    for key,arrival in [('planning_position_tolerance_m','position_tolerance_m'),('planning_orientation_tolerance_rad','orientation_tolerance_rad')]:
        v=cfg.get(key)
        if type(v) not in (int,float) or not np.isfinite(v) or not 0<v<cfg[arrival]:raise ValueError('Invalid '+key)
    bias=np.asarray(cfg.get('flange_offset_base_m',[0,0,0]),dtype=float)
    if bias.shape!=(3,) or not np.isfinite(bias).all():raise ValueError('Invalid flange_offset_base_m')
    gripper=cfg['gripper']
    for key in ('open_position','closed_position','max_effort','tolerance'):
        if type(gripper.get(key)) not in (int,float) or not np.isfinite(gripper[key]):raise ValueError('Invalid gripper '+key)
    if gripper['max_effort']<=0 or gripper['tolerance']<=0:raise ValueError('Gripper effort/tolerance must be positive')
    path=Path(cfg['robot_urdf']).expanduser()
    if not path.is_file():raise ValueError('Missing calibrated robot_urdf')
    model=E.parse(path)
    links={x.get('name') for x in model.findall('link')}
    if not {'base_link','link6','spad_measurement_tip'}<=links:raise ValueError('Calibrated URDF frame names missing')
    joints={x.get('name') for x in model.findall('joint')}
    if not {f'joint{i}' for i in range(1,9)}<=joints:raise ValueError('Calibrated URDF joint names missing')
    if cfg.get('named_joint_targets'):
        tol=cfg.get('named_joint_tolerance_rad',.01)
        if not np.isfinite(tol) or not 0<tol<=.05:raise ValueError('Invalid named joint tolerance')
        for name in ('sleep','readout'):
            target=cfg['named_joint_targets'][name]
            if set(target)!={f'joint{i}' for i in range(1,9)}:raise ValueError('Named pose requires joint1..8')
            for joint,value in target.items():
                lim=model.find(f"joint[@name='{joint}']/limit")
                if not np.isfinite(value) or not float(lim.get('lower'))<=value<=float(lim.get('upper')):raise ValueError('Named pose outside model limit: '+name+'/'+joint)
            if not any(all(abs(target[j]-v)<1e-9 for j,v in cfg['gripper'][key].items()) for key in ('closed_joints','open_joints')):
                raise ValueError('Named finger pose must match configured open or closed targets')
    joint6_turn=float(cfg.get('startup_joint6_rotation_deg',90.0))
    if not np.isfinite(joint6_turn) or abs(joint6_turn)>180: raise ValueError('Invalid startup_joint6_rotation_deg')
    return path


class RealGripper:
    def __init__(self, node, cfg):
        self.node=node;self.cfg=cfg;self.client=ActionClient(node,GripperCommand,cfg['action']);self.count=0
        self.last_position=None;self.last_received=0.
        topics=[]
        for topic in (cfg['joint_states_topic'],cfg.get('raw_joint_states_topic','/joint_states_single'),'/piper/feedback_raw','/joint_states','/joint_states_feedback'):
            if topic not in topics:topics.append(topic)
        for topic in topics:
            node.create_subscription(JointState,topic,self.feedback,qos_profile_sensor_data)
    def feedback(self,msg):
        values=dict(zip(msg.name,msg.position));v=values.get(self.cfg['feedback_joint'])
        if v is None and 'gripper' in values:v=float(values['gripper'])/2.0
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if v is not None and np.isfinite(v) and (stamp==0 or abs(self.node.get_clock().now().nanoseconds/1e9-stamp)<.5):
            self.last_position=v;self.last_received=time.monotonic()
    def fresh(self):return self.last_position is not None and time.monotonic()-self.last_received<.5
    def start(self,closed):
        if not self.fresh():raise RuntimeError('Real gripper feedback stale')
        if not self.client.server_is_ready():raise RuntimeError('Real GripperCommand server unavailable')
        goal=GripperCommand.Goal();goal.command.position=float(self.cfg['closed_position'] if closed else self.cfg['open_position']);goal.command.max_effort=float(self.cfg['max_effort'])
        self.goal=goal.command.position;self.count+=1;self.handle=None;self.result=None;self.started=time.monotonic()
        # A new goal replaces the three-second pressing goal; controller preemption must be verified.
        self.sent=self.client.send_goal_async(goal);return str(self.count)
    def check_press(self):
        if self.sent.done():
            if self.handle is None:
                self.handle=self.sent.result()
                if not self.handle.accepted:raise RuntimeError("Gripper close goal rejected")
                self.result=self.handle.get_result_async()
            if self.result.done() and self.result.result().status!=GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError("Gripper close action failed")

    def poll(self,key):
        if key!=str(self.count):raise ValueError('Stale gripper handle')
        if not self.fresh() or time.monotonic()-self.started>self.cfg.get('timeout_s',10):return 'failed'
        if not self.sent.done():return 'executing'
        if self.handle is None:
            self.handle=self.sent.result()
            if not self.handle.accepted:return 'failed'
            self.result=self.handle.get_result_async()
        if not self.result.done():return 'executing'
        result=self.result.result()
        if result.status!=GoalStatus.STATUS_SUCCEEDED:return 'failed'
        return 'reached' if abs(self.last_position-self.goal)<=self.cfg['tolerance'] else 'executing'
    def cancel(self,key):
        if self.handle:self.handle.cancel_goal_async()


class DirectRealArm:
    """Official Piper end-pose command, without MoveIt or a planning scene."""
    def __init__(self,node,cfg,owner=None):
        self.node=node;self.cfg=cfg;self.owner=owner;self.pub=node.create_publisher(PosCmd,cfg.get('pos_cmd_topic','/pos_cmd'),10)
        self.latest=None;self.received=0.;self.sequence=0;self.count=0
        node.create_subscription(PoseStamped,cfg.get('end_pose_topic','/end_pose_stamped'),self.feedback,qos_profile_sensor_data)
    def feedback(self,msg):
        try:pose=from_msg(msg)
        except Exception:return
        if pose.frame not in ('','base_link'):return
        self.latest=Pose(pose.position,pose.quaternion,'base_link');self.received=time.monotonic();self.sequence+=1
    def current(self):
        if self.latest is not None and time.monotonic()-self.received<.5:return self.latest
        if self.owner is not None and self.owner.fresh():
            return self.owner.pose(self.owner.fk(self.owner.states)['link6'])
        return None
    def fresh(self):return self.current() is not None
    def start(self,goal):
        if not self.fresh():raise RuntimeError('Real end-pose/joint feedback stale')
        if self.pub.get_subscription_count()==0:raise RuntimeError('Official /pos_cmd subscriber unavailable')
        q=Rotation.from_quat([goal.quaternion[1],goal.quaternion[2],goal.quaternion[3],goal.quaternion[0]])
        rpy=q.as_euler('xyz')
        msg=PosCmd();msg.x=float(goal.position[0]);msg.y=float(goal.position[1]);msg.z=float(goal.position[2])
        msg.roll=float(rpy[0]);msg.pitch=float(rpy[1]);msg.yaw=float(rpy[2]);msg.gripper=0.;msg.mode1=0;msg.mode2=0
        self.count+=1;self.goal=goal;self.stable=0;self.seen=self.sequence;self.started=time.monotonic();self.failure_logged=False;self.pub.publish(msg);return str(self.count)
    def poll(self,key):
        if key!=str(self.count):raise ValueError('Stale direct arm handle')
        actual=self.current()
        if actual is None or time.monotonic()-self.started>self.cfg.get('operation_timeout_s',60):
            if not self.failure_logged and self.owner is not None:
                self.failure_logged=True
                p=list(actual.position) if actual is not None else None
                self.owner.event('DIRECT_POSITION_TIMEOUT',target_position=list(self.goal.position),actual_position=p,
                                 position_error_m=(float(np.linalg.norm(np.asarray(self.goal.position)-np.asarray(actual.position))) if actual is not None else None),
                                 feedback_source=('end_pose_stamped' if self.latest is not None and time.monotonic()-self.received<.5 else 'joint_feedback_fk'),
                                 joint_positions=dict(self.owner.states),
                                 hint='check official arm enable, /pos_cmd subscriber and target reachability')
            return 'failed'
        source_seq=self.owner.stamp if self.owner is not None and self.owner.fresh() else self.sequence
        if self.seen==source_seq:return 'executing'
        self.seen=source_seq
        self.stable=self.stable+1 if pose_close(actual,self.goal,self.cfg['position_tolerance_m'],self.cfg['orientation_tolerance_rad']) else 0
        return 'reached' if self.stable>=self.cfg.get('settle_samples',10) else 'executing'
    def cancel(self,key):
        if key!=str(self.count) or not self.fresh():return
        self.goal=self.current();self.stable=0;self.seen=self.sequence


class DirectRealGripper:
    """Official Piper joint_ctrl_single gripper command, no action bridge."""
    def __init__(self,node,cfg,arm):
        self.node=node;self.cfg=cfg;self.arm=arm;self.pub=node.create_publisher(JointState,cfg.get('joint_command_topic','/joint_ctrl_single'),10)
        self.last_position=None;self.last_received=0.;self.count=0
        node.create_subscription(JointState,cfg.get('raw_joint_states_topic','/joint_states_single'),self.feedback,qos_profile_sensor_data)
    def feedback(self,msg):
        values=dict(zip(msg.name,msg.position));v=values.get('gripper')
        if v is not None and np.isfinite(v):self.last_position=float(v);self.last_received=time.monotonic()
    def fresh(self):return self.last_position is not None and time.monotonic()-self.last_received<.5
    def start(self,closed):
        if not self.fresh():raise RuntimeError('Official gripper feedback stale')
        if self.pub.get_subscription_count()==0:raise RuntimeError('Official /joint_ctrl_single subscriber unavailable')
        target=0. if closed else 2.*float(self.cfg['open_position']);self.goal=target;self.count+=1;self.started=time.monotonic()
        msg=JointState();msg.name=['joint1','joint2','joint3','joint4','joint5','joint6','gripper'];msg.position=[self.arm.states[f'joint{i}'] for i in range(1,7)]+[target];msg.velocity=[0.]*7;msg.effort=[1.]*7
        self.pub.publish(msg);return str(self.count)
    def check_press(self):return
    def poll(self,key):
        if key!=str(self.count):raise ValueError('Stale direct gripper handle')
        if not self.fresh() or time.monotonic()-self.started>self.cfg.get('timeout_s',10):return 'failed'
        return 'reached' if abs(self.last_position-self.goal)<=self.cfg['tolerance']*2 else 'executing'
    def cancel(self,key):return


class RealRun(RosMotionMixin):
    def __init__(self,cfg,path,direct_position=False):
        robot=validate_deployment(cfg)  # Must happen before ROS initialization or output creation.
        self.cfg=cfg;self.direct_position=bool(direct_position);self.path=Path(path);self.path.mkdir(parents=True,exist_ok=False)
        self.rows=[];self.events=[];self.states={};self.stamp=0;self.received=0.;self.ignore_collisions=False
        self.joints=E.parse(robot).findall('joint')
        rclpy.init();self.node=rclpy.create_node('piper_spad_real_measurement')
        if self.direct_position:
            self.enable_pub=self.node.create_publisher(Bool,'/enable_flag',10)
            self.enable_client=self.node.create_client(Enable,'/enable_srv')
            self.node.create_subscription(JointState,cfg.get('raw_joint_states_topic','/joint_states_single'),self.direct_feedback,qos_profile_sensor_data)
        else:
            topics=[]
            for topic in (cfg['joint_states_topic'],cfg.get('raw_joint_states_topic','/joint_states_single'),'/piper/feedback_raw','/joint_states','/joint_states_feedback'):
                if topic not in topics:topics.append(topic)
            for topic in topics:
                self.node.create_subscription(JointState,topic,self.feedback_any,qos_profile_sensor_data)
        # Normalize the robot through the official low-level joint topic before
        # any MoveIt planning-scene or collision checks.
        self.startup_joint_pub=self.node.create_publisher(JointState,cfg.get('joint_command_topic','/joint_ctrl_single'),10)
        # 真机 MoveIt 始终从独立配置读取；测量配置不再携带重复的 moveit 节点。
        moveit_file=ROOT/'config/real_robot/moveit.json'
        self.move_cfg=json.loads(moveit_file.read_text())
        # 这些阈值由真机 MoveIt 配置统一提供，兼容直接构造 RealRun 的调用方。
        for key in ('operation_timeout_s','position_tolerance_m','orientation_tolerance_rad',
                    'planning_position_tolerance_m','planning_orientation_tolerance_rad'):
            cfg.setdefault(key,self.move_cfg[key])
        self.move_cfg.update(backend='real_moveit',tool_frame='link6',execution_enabled=True,tool_calibrated=True,controller_verified=True,planning_scene_verified=True)
        self.move_cfg['external_arrival_check']=True
        self.motion=DirectRealArm(self.node,dict(cfg,**{'position_tolerance_m':cfg['position_tolerance_m'],'orientation_tolerance_rad':cfg['orientation_tolerance_rad'],'settle_samples':10}),owner=self) if self.direct_position else MoveItMotion(self.node,self.move_cfg,feedback=self.flange_feedback)
        self.head=DirectRealGripper(self.node,cfg['gripper'],self) if self.direct_position else RealGripper(self.node,cfg['gripper'])
        self.ik=None if self.direct_position else self.node.create_client(GetPositionIK,'/compute_ik');self.valid=None if self.direct_position else self.node.create_client(GetStateValidity,'/check_state_validity')
        self.scene=None if self.direct_position else self.node.create_client(GetPlanningScene,'/get_planning_scene')

    def startup_sleep_direct(self,target,stage='STARTUP_SLEEP_DIRECT_JOINT'):
        """Bootstrap one named joint pose through the official low-level topic."""
        if not target:
            raise RuntimeError('Direct startup sleep requires named_joint_targets.sleep')
        discovery_deadline=time.monotonic()+10
        while self.startup_joint_pub.get_subscription_count()==0 and time.monotonic()<discovery_deadline:
            self.spin();time.sleep(.05)
        if self.startup_joint_pub.get_subscription_count()==0:
            raise RuntimeError('Official /joint_ctrl_single subscriber unavailable for startup sleep')
        msg=JointState();msg.name=[f'joint{i}' for i in range(1,7)]+['gripper']
        gap=abs(float(target['joint7']))+abs(float(target['joint8']))
        msg.position=[float(target[f'joint{i}']) for i in range(1,7)]+[gap]
        msg.velocity=[0.0]*7;msg.effort=[1.0]*7
        self.event(stage,target_joints=target,
                   gripper_gap_m=gap,control_topic='/joint_ctrl_single',moveit_used=False)
        deadline=time.monotonic()+self.cfg.get('operation_timeout_s',60)
        stable=0;last_stamp=None
        while time.monotonic()<deadline:
            self.startup_joint_pub.publish(msg);self.spin()
            if self.fresh():
                arm_error=max(abs(self.states[f'joint{i}']-target[f'joint{i}']) for i in range(1,7))
                finger_error=max(abs(self.states[n]-target[n]) for n in ('joint7','joint8'))
                if arm_error<=self.cfg.get('named_joint_tolerance_rad',.01) and finger_error<=self.cfg['gripper']['tolerance']:
                    if self.stamp!=last_stamp:
                        stable+=1;last_stamp=self.stamp
                    if stable>=self.move_cfg.get('settle_samples',10):
                        self.event(stage+'_REACHED',control_topic='/joint_ctrl_single',
                                   joint_error_rad=arm_error,finger_error_m=finger_error,moveit_used=False)
                        return
            time.sleep(.02)
        raise RuntimeError('Startup sleep joint target not reached')

    def startup_joint6_rotate_direct(self,sleep_target):
        """Rotate joint6 after sleep, still before MoveIt is made authoritative."""
        target=dict(sleep_target)
        target['joint6']=float(target['joint6'])+np.deg2rad(float(self.cfg.get('startup_joint6_rotation_deg',90.0)))
        joint=next(j for j in self.joints if j.get('name')=='joint6')
        lim=joint.find('limit')
        if not float(lim.get('lower'))<=target['joint6']<=float(lim.get('upper')):
            raise RuntimeError('Startup joint6 rotation exceeds URDF limit')
        self.startup_sleep_direct(target,'STARTUP_JOINT6_ROTATION_DIRECT')

    def release_startup_joint_publisher(self):
        """Release the bootstrap publisher before bridge-controlled actions."""
        pub=getattr(self,'startup_joint_pub',None)
        if pub is not None:
            self.node.destroy_publisher(pub)
            self.startup_joint_pub=None
            self.event('STARTUP_JOINT_PUBLISHER_RELEASED',control_topic='/joint_ctrl_single')
    def direct_feedback(self,msg):
        values=dict(zip(msg.name,msg.position))
        if not all(f'joint{i}' in values and np.isfinite(values[f'joint{i}']) for i in range(1,7)):return
        gap=float(values.get('gripper',0.0))
        if not np.isfinite(gap) or gap<0:return
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if stamp<=self.stamp:stamp=self.stamp+1
        self.states={f'joint{i}':float(values[f'joint{i}']) for i in range(1,7)}
        self.states.update(joint7=gap/2.,joint8=-gap/2.)
        self.stamp=stamp;self.received=time.monotonic()

    def feedback_any(self,msg):
        """Accept either the bridge's joint1..8 state or official 7-field raw state."""
        values=dict(zip(msg.name,msg.position))
        if not all(f'joint{i}' in values and np.isfinite(values[f'joint{i}']) for i in range(1,7)):
            return
        if all(f'joint{i}' in values for i in (7,8)):
            q={f'joint{i}':float(values[f'joint{i}']) for i in range(1,9)}
        elif 'gripper' in values and np.isfinite(values['gripper']):
            gap=max(0.0,float(values['gripper']));q={f'joint{i}':float(values[f'joint{i}']) for i in range(1,7)}
            q.update(joint7=gap/2.0,joint8=-gap/2.0)
        else:
            return
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if stamp<=self.stamp:stamp=self.stamp+1
        self.states=q;self.stamp=stamp;self.received=time.monotonic()
    def spin(self):
        control=getattr(self,'control_process',None)
        if control is not None and control.poll() is not None:
            raise RuntimeError('Owned MoveIt/bridge launch exited; see control.log')
        return super().spin()

    def event(self,stage,**details):
        e=dict(stage=stage,wall_time=time.time(),**details);self.events.append(e)
        with (self.path/'events.jsonl').open('a') as f:f.write(json.dumps(e)+'\n')
    def environment(self,target=None):
        if self.direct_position:
            self.event('COLLISION_CHECK_SKIPPED',context='planning_scene',mode='direct_position');return
        # Scene owned by deployment; no simulated floor/plant/allowed-collision matrix injection.
        # MoveIt 刚启动时 planning_scene 服务可能晚于 compute_ik 注册；真实流程
        # 不依赖场景中的相机/植物物体，因此读取失败只记录诊断，不阻断后续 IK。
        if not self.scene.wait_for_service(timeout_sec=15):
            self.event('MOVEIT_SCENE_UNAVAILABLE',reason='service_not_ready')
            return
        req=GetPlanningScene.Request()
        req.components.components=4|8|32|128
        try:
            scene=self.wait(self.scene.call_async(req),15).scene
        except TimeoutError as exc:
            self.event('MOVEIT_SCENE_UNAVAILABLE',reason=str(exc))
            return
        self.event('MOVEIT_SCENE',world_object_ids=[o.id for o in scene.world.collision_objects],
                   attached_object_ids=[o.object.id for o in scene.robot_state.attached_collision_objects],
                   octomap_data_bytes=len(scene.world.octomap.octomap.data),
                   detected_leaves_added_as_obstacles=False,
                   allowed_collision_names=list(scene.allowed_collision_matrix.entry_names),
                   allowed_collision_rows=[list(row.enabled) for row in scene.allowed_collision_matrix.entry_values])
    def check_gripper_sweep(self,closed):
        if self.direct_position:
            self.event('COLLISION_CHECK_SKIPPED',context='gripper_sweep',mode='direct_position');return
        start=self.states.copy();target=self.cfg['gripper']['closed_joints' if closed else 'open_joints']
        for fraction in np.linspace(0,1,12):
            q=start.copy()
            for name,value in target.items():q[name]=(1-fraction)*start[name]+fraction*value
            req=GetStateValidity.Request();req.robot_state.joint_state.name=list(q);req.robot_state.joint_state.position=list(q.values())
            result=self.log_state_validity(q,'gripper_sweep_'+str(float(fraction)))
            if not result.valid:raise RuntimeError('Real gripper sweep collision: '+str([(c.contact_body_1,c.contact_body_2) for c in result.contacts]))
    def gripper(self,closed):
        self.check_gripper_sweep(closed);self.event('CLOSE_HEAD' if closed else 'OPEN_HEAD');self.run_operation(self.head,self.head.start(closed))
    def select_orientation(self,point,retreat,normal,rear_direction=None,edge_point=None,target_label=None):
        if self.direct_position:
            from piper_spad_core.tool_geometry import normal_preserving_rotations,tcp_orientation_from_axis
            if self.cfg.get('fixed_tcp_axis_base') is not None:
                angle,rotation=0.0,tcp_orientation_from_axis(self.cfg['fixed_tcp_axis_base'],self.cfg.get('fixed_tcp_axis_local','x'))
            else:
                angle,gripper_rotation=next(normal_preserving_rotations(normal,self.cfg.get('normal_rotation_angles_deg',[0]),rear_direction,edge_point,point))
                rotation=self.gripper_to_spad_rotation(self.leaf_gripper_rotation(gripper_rotation))
            self.event('DIRECT_POSITION_ORIENTATION',angle_deg=angle,normal_base=list(map(float,normal)),collision_checked=False)
            return rotation
        return super().select_orientation(point,retreat,normal,rear_direction,edge_point,target_label)
    def move_tip(self,position,rotation,stage):
        if self.direct_position:
            desired=np.eye(4);desired[:3,:3]=rotation;desired[:3,3]=np.asarray(position,float)
            current=self.fk(self.states)
            gripper_target=self.target_gripper_pose(position,rotation,self.states)
            link6_target=self.gripper_to_link6(gripper_target,self.states)
            goal=self.pose(link6_target)
            self.event(stage,control='official_pos_cmd',target_position=list(map(float,position)),
                       tcp_target_matrix=desired.tolist(),gripper_target_matrix=gripper_target.tolist(),
                       link6_target_matrix=link6_target.tolist(),collision_checked=False)
            self.run_operation(self.motion,self.motion.start(goal));self.event(stage+'_REACHED',control='official_pos_cmd');return
        targets=self.cfg.get('named_joint_targets',{})
        if stage.lower() not in targets:
            return super().move_tip(position,rotation,stage)
        target=targets[stage.lower()]
        arm={f'joint{i}':target[f'joint{i}'] for i in range(1,7)}
        self.event(stage,control='joint_target',target_joints=target)
        self.run_operation(self.motion,self.motion.start_joints(arm),success_state='executed')
        deadline=time.monotonic()+5;stable=0;stamp=None
        while time.monotonic()<deadline:
            self.spin()
            if not self.fresh():raise RuntimeError('Feedback stale during named joint arrival')
            error=max(abs(self.states[n]-v) for n,v in arm.items())
            if self.stamp!=stamp:
                stamp=self.stamp;stable=stable+1 if error<=self.cfg.get('named_joint_tolerance_rad',.01) else 0
            if stable>=self.move_cfg['settle_samples']:break
        else:raise RuntimeError('Named arm joint target not reached')
        closed=all(abs(target[n]-v)<1e-9 for n,v in self.cfg['gripper']['closed_joints'].items())
        self.gripper(closed)
        if not self.fresh():raise RuntimeError('Feedback stale after named gripper move')
        arm_error=max(abs(self.states[n]-v) for n,v in arm.items())
        finger_error=max(abs(self.states[n]-target[n]) for n in ('joint7','joint8'))
        if arm_error>self.cfg.get('named_joint_tolerance_rad',.01) or finger_error>self.cfg['gripper']['tolerance']:
            raise RuntimeError('Named pose changed or fingers outside tolerance')
        self.event(stage+'_REACHED',control='joint_target',joint_error_rad=arm_error,finger_error_m=finger_error)

    def move_joint_offset_from_named(self, base_name, joint1_delta, stage):
        """以某个命名关节姿态为基准，只改变 joint1 后发送关节目标。"""
        targets = self.cfg.get('named_joint_targets', {})
        if base_name not in targets:
            raise RuntimeError(f'Missing named joint target: {base_name}')
        target = dict(targets[base_name])
        target['joint1'] = float(target['joint1']) + float(joint1_delta)
        # 复用现有 move_tip 的关节目标控制、到位检查和夹爪保持逻辑，
        # 不把这个临时过渡姿态永久写入配置。
        previous = targets.get(stage.lower())
        targets[stage.lower()] = target
        try:
            self.move_tip(None, None, stage)
        finally:
            if previous is None:
                targets.pop(stage.lower(), None)
            else:
                targets[stage.lower()] = previous

    def worker(self,command,log_path,timeout=90):
        with log_path.open('w') as log:
            p=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT);end=time.monotonic()+timeout
            try:
                while p.poll() is None:
                    self.spin()
                    if not self.fresh():raise RuntimeError('Robot feedback lost during worker')
                    if time.monotonic()>end:raise TimeoutError('Worker timeout')
                if p.returncode:raise RuntimeError('Worker failed: '+str(log_path))
            finally:
                if p.poll() is None:p.terminate();p.wait(timeout=5)
    def observe(self,index):
        self.event('OBSERVE');frame=self.path/'vision'/f'observation-{index:03d}';self.last_observation_frame=frame;frame.mkdir(parents=True)
        # Deployment command exports a NEW aligned RGB-D pair, camera K and base<-optical transform.
        self.worker([x.replace('{output}',str(frame)) for x in self.cfg['capture_command']],frame/'capture.log')
        meta=json.loads((frame/'camera.json').read_text())
        if meta.get('base_frame')!='base_link' or abs(time.time()-meta.get('capture_timestamp_unix_s',0))>self.cfg.get('camera_max_age_s',2):raise RuntimeError('Uncalibrated/stale RGB-D frame')
        if np.asarray(meta['K']).shape!=(3,3) or np.asarray(meta['T_robot_base_camera_optical']).shape!=(4,4):raise ValueError('Invalid camera calibration shapes')
        self.worker([str(ROOT/'environments/run.sh'),'perception','--','python',str(ROOT/'tools/detect_rgbd_leaves.py'),'--frame',str(frame),'--config',str(ROOT/'config/perception/vision.json')],frame/'inference.log')
        result=json.loads((frame/'leaves.json').read_text());self.event('DETECTED',detected=result['detected_count'],usable=len(result['candidates']));return result

    def render_target_axes(self, point, rotation, label=None):
        """把最终选中的 gripper_base 坐标轴投影到本次真实 RGB 图像。

        红、绿、蓝分别表示 +X、+Y、+Z。真机没有 MuJoCo 视窗，所以使用
        与仿真相同的目标矩阵，但在 RGB-D 采集图上保存可核对的示意图。
        """
        name = f"selected_{label}" if label else "selected"
        self.save_strict_ik_debug(point, rotation, name)
    def read_result(self):
        """在 readout 姿态保存 15 帧，并逐帧尝试 OCR/Qwen。"""
        frame_root=self.path/'readout';frame_root.mkdir(exist_ok=True)
        count=max(1,int(self.cfg.get('readout_frame_count',15)))
        frames=[]
        ocr_config=str((ROOT/'config/ocr.local.yaml').resolve())
        last_error=None
        for attempt in range(1,count+1):
            frame=frame_root/f'observation-{getattr(self,"current_cycle",1):03d}-{attempt:03d}';frame.mkdir()
            capture=[x.replace('{output}',str(frame)) for x in self.cfg['capture_command']]
            self.worker(capture,frame/'capture.log',timeout=30)
            frames.append(str(frame))
            self.event('READOUT_FRAME_CAPTURED',frame_index=attempt,frame=str(frame),total_frames=count)
            try:
                ocr_cmd=[str(ROOT/'environments/run.sh'),'perception','--','python',
                         str(ROOT/'perception/src/piper_spad_perception/ocr.py'),
                         '--image',str(frame/'rgb.png'),'--config',ocr_config]
                self.worker(ocr_cmd,frame/'ocr.log',timeout=90)
                lines=(frame/'ocr.log').read_text().splitlines()
                result=next(json.loads(line) for line in reversed(lines) if line.strip().startswith('{'))
                self.event('OCR_CONFIRMED',attempt=attempt,frame=str(frame),value=result['value'],
                           confidence=result.get('confidence'),text=result.get('text'),model=result.get('model'))
                self.event('READOUT_CAPTURED',frames=frames,total_frames=count,ocr_required=True)
                return dict(value=result['value'],unit='SPAD',source=result.get('model','ocr'),
                            valid_measurement=True)
            except Exception as exc:
                last_error=str(exc)
                self.event('OCR_RETRY',attempt=attempt,frame=str(frame),error=last_error)
        self.event('READOUT_CAPTURED',frames=frames,total_frames=count,ocr_required=True,ocr_success=False)
        if self.cfg.get('readout_ocr_required',False):
            raise TimeoutError(f'OCR failed for all {count} readout frames: {last_error}')
        return dict(value=None,unit='SPAD',source='readout_frames_only',valid_measurement=False)
    def execute(self,count):
        report={'state':'FAILED','backend':'real','valid_measurement_count':0,'control_mode':'official_pos_cmd_direct' if self.direct_position else 'moveit_bridge'}
        try:
            end=time.monotonic()+30
            enable_sent=0.;enable_started=time.monotonic()
            while (not self.fresh() or not self.head.fresh()) and time.monotonic()<end:self.spin()
            if self.direct_position:
                if self.enable_client.wait_for_service(timeout_sec=5):
                    req=Enable.Request();req.enable_request=True
                    self.event('ENABLE_REQUESTED',source='official_enable_srv')
                    response=self.wait(self.enable_client.call_async(req),8)
                    if not response.enable_response:raise RuntimeError('Official enable_srv did not confirm arm enable')
                else:
                    while time.monotonic()-enable_started<5 and self.enable_pub.get_subscription_count()==0:self.spin()
                    if self.enable_pub.get_subscription_count()==0:raise RuntimeError('Official enable service/topic unavailable')
                    for _ in range(3):
                        self.enable_pub.publish(Bool(data=True));self.event('ENABLE_REQUESTED',source='official_enable_flag');self.spin();time.sleep(.2)
                end=time.monotonic()+30
                while (not self.fresh() or not self.head.fresh()) and time.monotonic()<end:self.spin()
            if not self.fresh() or not self.head.fresh():
                topics=[name for name,_types in self.node.get_topic_names_and_types()]
                feedback_topics=[self.cfg.get('joint_states_topic'),self.cfg.get('raw_joint_states_topic','/joint_states_single'),'/piper/feedback_raw','/joint_states','/joint_states_feedback']
                self.event('FEEDBACK_DIAGNOSTIC',arm_feedback_fresh=self.fresh(),gripper_feedback_fresh=self.head.fresh(),
                           configured_joint_topic=self.cfg.get('joint_states_topic'),
                           configured_raw_topic=self.cfg.get('raw_joint_states_topic','/joint_states_single'),
                           visible_topics=topics,
                           publisher_counts={topic:self.node.count_publishers(topic) for topic in feedback_topics})
                raise RuntimeError('No fresh hardware feedback')
            if self.cfg.get('named_joint_targets'):
                # Matrices supply only the shared workflow's orientation fallback/arguments;
                # READOUT and SLEEP execute joint targets in move_tip above, never IK.
                poses=[self.fk(self.cfg['named_joint_targets'][name])['spad_measurement_tip'] for name in ('sleep','readout')]
            else:poses=[np.asarray(self.cfg[name]) for name in ('sleep_pose','readout_pose')]
            # Normalize the physical robot before any planning-scene or gripper
            # collision check. This prevents a stale arbitrary startup posture
            # from aborting the run before the configured sleep pose is reached.
            if self.cfg.get('named_joint_targets'):
                self.startup_sleep_direct(self.cfg['named_joint_targets']['sleep'])
                # 与仿真保持一致：sleep 到位后直接交给 MoveIt。
                # 只有显式配置非零 startup_joint6_rotation_deg 时才额外旋转。
                if abs(float(self.cfg.get('startup_joint6_rotation_deg',0.0)))>1e-9:
                    self.startup_joint6_rotate_direct(self.cfg['named_joint_targets']['sleep'])
                self.release_startup_joint_publisher()
            else:
                raise RuntimeError('Startup direct sleep requires named_joint_targets in real config')
            # Only after the robot is at sleep do we require MoveIt services and
            # perform the planning-scene checks for subsequent motions.
            if self.direct_position:
                deadline=time.monotonic()+30
                while (self.motion.pub.get_subscription_count()==0 or self.head.pub.get_subscription_count()==0) and time.monotonic()<deadline:self.spin()
                if self.motion.pub.get_subscription_count()==0:raise RuntimeError('Official /pos_cmd subscriber unavailable')
                if self.head.pub.get_subscription_count()==0:raise RuntimeError('Official /joint_ctrl_single subscriber unavailable')
            else:
                for c in (self.ik,self.valid,self.scene):
                    if not c.wait_for_service(timeout_sec=10):raise RuntimeError('MoveIt service unavailable')
                # MoveIt 和桥接器是本次脚本刚启动的进程，动作服务器可能比
                # service 晚几秒注册。不能只检查一次，否则会在启动阶段误报
                # Hardware action server unavailable 并立即杀掉刚启动的进程。
                action_deadline=time.monotonic()+30.0
                while time.monotonic()<action_deadline:
                    self.spin()
                    if self.motion.client.server_is_ready() and self.head.client.server_is_ready():
                        break
                    time.sleep(0.1)
                if not self.motion.client.server_is_ready() or not self.head.client.server_is_ready():
                    self.event('ACTION_SERVER_DIAGNOSTIC',move_action_ready=self.motion.client.server_is_ready(),gripper_action_ready=self.head.client.server_is_ready())
                    raise RuntimeError('Hardware action server unavailable after 30s')
                self.event('MOVEIT_READY',services=['compute_ik','check_state_validity','get_planning_scene'],actions=['move_action','gripper_command'])
            self.environment()
            run_measurements(self,count,*poses);report['state']='COMPLETED'
        except Exception as exc:report['error']=str(exc);self.event('FAILED',error=str(exc))
        finally:
            report.update(debug_completed_count=len(self.rows),events=self.events)
            (self.path/'summary.json').write_text(json.dumps(report,indent=2)+'\n');self.node.destroy_node();rclpy.shutdown()
        return 0 if report['state']=='COMPLETED' else 1
