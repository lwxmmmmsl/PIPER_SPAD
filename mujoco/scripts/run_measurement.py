#!/usr/bin/env python3
"""MuJoCo 叶片测量主程序。

流程固定为：
1. 等待 MuJoCo 关节反馈；
2. RGB-D 拍照并调用 perception 环境分割叶片；
3. 把叶片目标从相机坐标转换到机械臂基座标；
4. 按安装模式构造 gripper_base 姿态：left 使用 +Y/+X，right 使用 -Y/-X；
5. 普通模式交给 MoveIt 求解和规划，debug 模式直接发 Cartesian 目标；
6. 闭合夹爪、保持 hold_s 秒、打开夹爪，再回读数位姿并保存结果。

本文件只负责仿真适配，视觉和通用测量顺序位于项目的独立模块中。
"""
import argparse,csv,hashlib,json,os,signal,subprocess,sys,time,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from PIL import Image
ROOT=Path(__file__).resolve().parents[2]
for sub in ['common/src','ros2/src']:sys.path.insert(0,str(ROOT/sub))
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from moveit_msgs.srv import ApplyPlanningScene,GetStateValidity,GetPositionIK
from moveit_msgs.msg import CollisionObject,AllowedCollisionEntry
from shape_msgs.msg import Mesh,MeshTriangle,SolidPrimitive
from geometry_msgs.msg import Point,Pose as RosPose
from piper_spad_core.contracts import Pose
from piper_spad_ros.moveit import MoveItMotion
from piper_spad_ros.adapters import CartesianTopicMotion,GripperTopicHead,to_msg
from rgbd import capture
from measurement_config import load_config,DEFAULT,plant_points_world,apply_calibration
from piper_spad_core.tool_geometry import orientation_from_normal
from piper_spad_core.measurement import run_measurements
from piper_spad_ros.motion_runtime import RosMotionMixin

def collision_entries(names,allowed,ignore_collisions=False):
 # Only this simulation entrypoint uses the debug bypass. Joint limits still apply.
 return [AllowedCollisionEntry(enabled=[ignore_collisions or a==b or frozenset([a,b]) in allowed for b in names]) for a in names]

def leaf_face_mask(manifest,count,node_names):
 parts=manifest.get('parts',[])
 if sum(p['triangles'] for p in parts)!=count:raise ValueError('Plant part face counts do not match collision mesh')
 missing=set(node_names)-{p['node'] for p in parts}
 if missing:raise ValueError('Unknown leaf mesh nodes: '+str(sorted(missing)))
 return np.concatenate([np.full(p['triangles'],p['node'] in node_names,dtype=bool) for p in parts])

def allow_leaf_contacts(allowed,robot_names,enabled):
 if enabled:
  for name in robot_names:
   for leaf in ['plant_leaves','target_leaf_patch']:allowed.add(frozenset([name,leaf]))
 return allowed

def allow_plant_contacts(allowed,robot_names,enabled):
 if enabled:
  for name in robot_names:
   for plant in ['plant_obstacle','plant_leaves','target_leaf_patch']:
    allowed.add(frozenset([name,plant]))
 return allowed

class VisionDone(Exception):
 pass

class Run(RosMotionMixin):
 def __init__(self,args):
  self.args=args
  self.direct_position=bool(getattr(args,'debug_direct_position',False))
  if self.direct_position and not args.launch_sim:raise ValueError('--debug-direct-position requires --launch-sim')
  self.ignore_collisions=bool(getattr(args,'ignore_collisions',False))
  if self.ignore_collisions and not args.launch_sim:raise ValueError('--ignore-collisions requires --launch-sim (owned simulation session only)')
  self.cfg=apply_calibration(load_config(args.config),args.calib)
  # 左右安装模型已预生成在独立目录；运行时只选择当前变体，不重建基础模型。
  self.model_dir=ROOT/'mujoco/models/measurement'/self.cfg['installation_variant']
  if args.calib:
   subprocess.run(['/usr/bin/python3',str(ROOT/'mujoco/scripts/build_measurement_scene.py'),'--config',str(args.config),'--calib',str(args.calib)],check=True)
  built=self.model_dir/'resolved_config.json'
  if not built.exists() or json.loads(built.read_text())!=self.cfg:raise RuntimeError('Selected configuration differs from generated scene; rerun prepare_measurement.sh --config with the same file')
  manifest=self.model_dir/'build_manifest.json'
  if not manifest.exists():raise RuntimeError('Run mujoco/prepare_measurement.sh first')
  for name,digest in json.loads(manifest.read_text()).items():
   if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest:raise RuntimeError('Model/config changed; rerun prepare_measurement.sh: '+name)
  self.path=args.output.resolve();self.path.mkdir(parents=True,exist_ok=False)
  self.states={};self.received=0;self.stamp=0;self.events=[];self.rows=[];self.recorder=None;self.sim=None;self.cancel=False;self.scene_objects=set()
  self.report={'state':'FAILED','mode':'sim_debug','valid_measurement_count':0,'debug_completed_count':0,'instrument_trigger_verified':False,'output':str(self.path)}
  self.report.update(planning_mode='direct_cartesian_position' if self.direct_position else ('ignore_collisions_ik_ompl' if self.ignore_collisions else 'collision_checked_ik_ompl'),collision_checking_enabled=not (self.ignore_collisions or self.direct_position),debug_direct_position=self.direct_position)
  self.report['ignore_plant_collisions']=self.cfg.get('ignore_plant_collisions',False)
  self.report['allow_leaf_contact']=self.cfg.get('allow_leaf_contact',False)
  if args.launch_sim:
   # 每次自带仿真使用独立 ROS domain，避免上一次 MoveIt/控制器异常退出
   # 后仍残留 action server，造成同一个 /move_action 收到重复响应。
   # 如需固定 domain 调试，可显式设置 PIPER_SPAD_SIM_DOMAIN_ID。
   sim_domain=int(os.environ.get('PIPER_SPAD_SIM_DOMAIN_ID',100+(os.getpid()%100)))
   if not 0<=sim_domain<=232: raise ValueError('PIPER_SPAD_SIM_DOMAIN_ID must be 0..232')
   os.environ['ROS_DOMAIN_ID']=str(sim_domain)
   # start_spad.sh -> env.sh 会优先读取这个项目变量，必须同步设置，
   # 否则主程序和仿真会被分到两个不同的 domain。
   os.environ['PIPER_SPAD_ROS_DOMAIN_ID']=str(sim_domain)
   os.environ['ROS_LOCALHOST_ONLY']='1'
   self.report['ros_domain_id']=sim_domain
   self.simlog=(self.path/'simulation.log').open('w');env=os.environ.copy()
   if self.direct_position:env['PIPER_SPAD_DIRECT_POSITION']='1'
   else:env.pop('PIPER_SPAD_DIRECT_POSITION',None)
   env['PIPER_SPAD_SCENE']=f"measurement/{self.cfg['installation_variant']}"
   self.sim=subprocess.Popen([str(ROOT/'mujoco/start_spad.sh')],stdout=self.simlog,stderr=subprocess.STDOUT,env=env)
  rclpy.init();self.node=rclpy.create_node('spad_vision_measurement',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
  self.node.create_subscription(JointState,'/joint_states',self.feedback,qos_profile_sensor_data)
  self.joints=E.parse(self.model_dir/'robot.urdf').getroot().findall('joint')
  control=json.loads((ROOT/'mujoco/config/control.json').read_text());control['operation_timeout_s']=self.cfg['operation_timeout_s'];control['finger_tolerance_m']=.002
  self.head=GripperTopicHead(self.node,control)
  # 仿真和真机使用两份 MoveIt 参数，避免调快仿真时误改真机速度。
  # 仿真配置仍会在下面按当前测量配置覆盖超时和容差。
  self.move_cfg=json.loads((ROOT/'mujoco/config/moveit.json').read_text());self.move_cfg.update(backend='mujoco',tool_frame='link6',execution_enabled=True,tool_calibrated=True,controller_verified=True,planning_scene_verified=True,operation_timeout_s=self.cfg['operation_timeout_s'],position_tolerance_m=self.cfg['position_tolerance_m'],orientation_tolerance_rad=self.cfg['orientation_tolerance_rad'])
  self.move_cfg['planning_position_tolerance_m']=self.cfg.get('planning_position_tolerance_m',.001)
  self.move_cfg['planning_orientation_tolerance_rad']=self.cfg.get('planning_orientation_tolerance_rad',.005)
  self.move_cfg['external_arrival_check']=True
  self.motion=CartesianTopicMotion(self.node,control) if self.direct_position else MoveItMotion(self.node,self.move_cfg,feedback=self.flange_feedback)
  self.ik=None if self.direct_position else self.node.create_client(GetPositionIK,'/compute_ik')
  self.scene=None if self.direct_position else self.node.create_client(ApplyPlanningScene,'/apply_planning_scene')
  self.valid=None if self.direct_position else self.node.create_client(GetStateValidity,'/check_state_validity')
 def event(self,stage,**detail):
  e={'stage':stage,'wall_time':time.time(),'sim_time_s':self.stamp/1e9,**detail};self.events.append(e)
  with (self.path/'events.jsonl').open('a') as f:f.write(json.dumps(e)+'\n')
  print(stage,detail,flush=True)
 def check_gripper_sweep(self,closed):
  if getattr(self,'direct_position',False):
   self.event('COLLISION_CHECK_SKIPPED',context='gripper_sweep',mode='debug_direct_position');return
  start=self.states.copy();target=[0.,0.] if closed else [.035,-.035]
  # Check intermediate gripper configurations with the actual arm held fixed.
  for f in np.linspace(0,1,12):
   q=start.copy()
   for name,v in zip(['joint7','joint8'],target):q[name]=(1-f)*start[name]+f*v
   req=GetStateValidity.Request();req.robot_state.joint_state.name=list(q);req.robot_state.joint_state.position=list(q.values())
   response=self.wait(self.valid.call_async(req))
   if not response.valid:raise RuntimeError('Gripper sweep is in collision: '+str([(c.contact_body_1,c.contact_body_2) for c in response.contacts]))
 def gripper(self,closed):
  self.check_gripper_sweep(closed)
  self.event('CLOSE_HEAD' if closed else 'OPEN_HEAD')
  self.run_operation(self.head,self.head.start(closed))
 def environment(self,target=None):
  if getattr(self,'direct_position',False):
   self.event('COLLISION_CHECK_SKIPPED',context='planning_scene',mode='debug_direct_position');return
  # Entire alpha-clipped plant mesh, split only at the explicitly selected contact patch.
  verts=[];faces=[]
  for line in (ROOT/'mujoco/models/plant/plant.obj').read_text().splitlines():
   if line.startswith('v '):verts.append(list(map(float,line.split()[1:])))
   elif line.startswith('f '):faces.append([int(x.split('/')[0])-1 for x in line.split()[1:]])
  verts=plant_points_world(np.array(verts),self.cfg);faces=np.array(faces);centers=verts[faces].mean(1)
  manifest=json.loads((ROOT/'mujoco/models/plant/manifest.json').read_text())
  leaves=leaf_face_mask(manifest,len(faces),self.cfg.get('leaf_mesh_nodes',[])) if self.cfg.get('leaf_mesh_nodes') else np.zeros(len(faces),bool)
  contact=np.zeros(len(faces),bool) if target is None else np.linalg.norm(centers-target,axis=1)<self.cfg['target_exclusion_radius_m']
  if self.cfg.get('leaf_mesh_nodes'):contact &= leaves
  req=ApplyPlanningScene.Request();req.scene.is_diff=True
  for name,selection in [('plant_obstacle',~leaves & ~contact),('plant_leaves',leaves & ~contact),('target_leaf_patch',contact)]:
   obj=CollisionObject();obj.id=name;obj.header.frame_id='base_link'
   if selection.any():
    mesh=Mesh();selected=faces[selection];indices,inverse=np.unique(selected,return_inverse=True);mesh.vertices=[Point(x=float(v[0]),y=float(v[1]),z=float(v[2])) for v in verts[indices]];mesh.triangles=[MeshTriangle(vertex_indices=list(map(int,f))) for f in inverse.reshape(-1,3)]
    obj.meshes=[mesh];pose=RosPose();pose.orientation.w=1.;obj.mesh_poses=[pose];obj.operation=CollisionObject.ADD
   else:
    if name not in self.scene_objects:continue
    obj.operation=CollisionObject.REMOVE
   req.scene.world.collision_objects.append(obj)
   if selection.any():self.scene_objects.add(name)
   else:self.scene_objects.discard(name)
  ground=CollisionObject();ground.id='ground';ground.header.frame_id='base_link';ground.operation=CollisionObject.ADD;ground.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[2.,2.,.02])];pose=RosPose();pose.position.z=-.011;pose.orientation.w=1.;ground.primitive_poses=[pose];req.scene.world.collision_objects.append(ground)
  # Supply complete robot collision matrix from SRDF, plus only target-patch contact pairs.
  robot=E.parse(self.model_dir/'robot.urdf');names=[x.get('name') for x in robot.findall('link')]+['plant_obstacle','plant_leaves','target_leaf_patch','ground'];allowed=set()
  for pair in E.parse(self.model_dir/'robot.srdf').findall('disable_collisions'):allowed.add(frozenset([pair.get('link1'),pair.get('link2')]))
  if target is not None:
   for tool in ['spad_body','spad_upper_jaw']:allowed.add(frozenset([tool,'target_leaf_patch']))
  allow_leaf_contacts(allowed,[x.get('name') for x in robot.findall('link')],self.cfg.get('allow_leaf_contact',False))
  allow_plant_contacts(allowed,[x.get('name') for x in robot.findall('link')],self.cfg.get('ignore_plant_collisions',False))
  req.scene.allowed_collision_matrix.entry_names=names;req.scene.allowed_collision_matrix.entry_values=collision_entries(names,allowed,getattr(self,'ignore_collisions',False))
  if not self.wait(self.scene.call_async(req),60).success:raise RuntimeError('Planning scene update failed')
 def observe(self,index):
  self.event('OBSERVE');frame=self.path/'vision'/f'observation-{index:03d}';self.last_observation_frame=frame
  q=[self.states[f'joint{i}'] for i in range(1,9)];capture(frame,q,self.stamp,self.spin,scene=f"measurement/{self.cfg['installation_variant']}",camera_config=self.cfg['camera'])
  with (frame/'inference.log').open('w') as log:
   env={k:os.environ[k] for k in ('HOME','USER','LANG') if k in os.environ};env['PATH']='/usr/bin:/bin'
   proc=subprocess.Popen([str(ROOT/'environments/run.sh'),'perception','--','python',str(ROOT/'tools/detect_rgbd_leaves.py'),'--frame',str(frame)],stdout=log,stderr=subprocess.STDOUT,env=env);end=time.monotonic()+90
   while proc.poll() is None:
    self.spin()
    if time.monotonic()>end:proc.kill();proc.wait();raise TimeoutError('Perception timeout')
   if proc.returncode:raise RuntimeError('Perception failed: '+str(frame/'inference.log'))
  result=json.loads((frame/'leaves.json').read_text());self.event('DETECTED',frame=str(frame),detected=result['detected_count'],usable=len(result['candidates']));return result

 def render_target_axes(self,point,tcp_rotation,label=None):
  """把目标 gripper_base 坐标轴作为 MuJoCo 几何体渲染到相机视角。"""
  frame=getattr(self,'last_observation_frame',None)
  if frame is None:return
  try:
   tcp=np.eye(4);tcp[:3,:3]=tcp_rotation;tcp[:3,3]=np.asarray(point,float)
   gripper=self.target_gripper_pose(point,tcp_rotation,self.states);origin=gripper[:3,3];axes=gripper[:3,:3]
   scene=E.parse(self.model_dir/'scene.xml');world=scene.getroot().find('worldbody')
   body=E.SubElement(world,'body',name='debug_target_gripper_axes')
   colors=['1 0 0 1','0 1 0 1','0 0 1 1'];length=.06
   for i,(axis,color) in enumerate(zip(axes.T,colors)):
    end=origin+length*axis
    E.SubElement(body,'geom',name=f'debug_axis_{i}',type='capsule',fromto=' '.join(map(str,[*origin,*end])),size='.004',rgba=color,contype='0',conaffinity='0',group='1')
   E.SubElement(body,'geom',name='debug_axis_origin',type='sphere',pos=' '.join(map(str,origin)),size='.008',rgba='1 1 0 1',contype='0',conaffinity='0',group='1')
   E.indent(scene);debug_scene=frame/'debug_target_axes_scene.xml';scene.write(debug_scene,encoding='utf-8',xml_declaration=True)
   out=frame/'strict_ik_target_gripper_axes';out.mkdir(exist_ok=True);binary=ROOT/'mujoco/build/render_video';w=int(self.cfg['camera']['width']);h=int(self.cfg['camera']['height']);q=[self.states[f'joint{i}'] for i in range(1,9)]
   log=(frame/'debug_target_axes_render.log').open('w');proc=subprocess.Popen([str(binary),str(debug_scene),str(w),str(h),'capture',str(out),'0','0','0','0'],stdin=subprocess.PIPE,stdout=log,stderr=log);proc.communicate((' '.join(map(str,q))+'\n').encode(),timeout=60)
   if proc.returncode:raise RuntimeError('MuJoCo target-axis render failed')
   suffix='' if label is None else f'_leaf_{label}'
   image=np.fromfile(out/'rgb.raw',np.uint8).reshape(h,w,3);Image.fromarray(image).save(frame/f'strict_ik_target_gripper_axes{suffix}.png')
   for name in ('rgb.raw','depth.raw'):
    path=out/name
    if path.exists():path.unlink()
   self.event('TARGET_POSE_RENDER',path=str(frame/f'strict_ik_target_gripper_axes{suffix}.png'),camera_view=True,axis_colors={'x':'red','y':'green','z':'blue'},gripper_target_matrix=gripper.tolist(),target_label=label)
  except Exception as exc:self.event('TARGET_POSE_RENDER_FAILED',error=str(exc))
 def select_orientation(self,point,retreat,normal,rear_direction=None,edge_point=None,target_label=None):
  if not getattr(self,'direct_position',False):return super().select_orientation(point,retreat,normal,rear_direction,edge_point,target_label)
  from piper_spad_core.tool_geometry import normal_preserving_rotations,tcp_orientation_from_axis
  angles=self.cfg.get('normal_rotation_angles_deg',[0])
  if self.cfg.get('fixed_tcp_axis_base') is not None:
   angle,rotation=0.0,tcp_orientation_from_axis(self.cfg['fixed_tcp_axis_base'],self.cfg.get('fixed_tcp_axis_local','x'))
  else:
   angle,gripper_rotation=next(normal_preserving_rotations(normal,angles,rear_direction,edge_point,point))
   rotation=self.gripper_to_spad_rotation(self.leaf_gripper_rotation(gripper_rotation))
  self.event('DIRECT_POSITION_ORIENTATION',angle_deg=angle,normal_base=list(map(float,normal)),collision_checked=False)
  return rotation
 def move_tip(self,position,rotation,stage):
  if not getattr(self,'direct_position',False):return super().move_tip(position,rotation,stage)
  desired=np.eye(4);desired[:3,:3]=rotation;desired[:3,3]=np.asarray(position,dtype=float)
  # The controller's end_effector_link is the original Piper tcp on
  # gripper_base, while the requested point is spad_measurement_tip. Convert
  # through the fixed tcp->SPAD mount transform before publishing.
  current=self.fk(self.states)
  tcp=np.asarray(current['link6']).copy()
  tcp[:3,3]=current['link6'][:3,3]+np.asarray(self.cfg.get('controller_tcp_offset_m',[0.,0.,0.1358]))
  tcp_to_spad=np.linalg.inv(tcp)@current['spad_measurement_tip']
  if self.cfg.get('installation_variant')=='right':
   goal=self.pose(self.target_gripper_pose(position,rotation,current))
  else:
   goal=self.pose(desired@np.linalg.inv(tcp_to_spad))
  self.event(stage,control='direct_cartesian_position',target_position=list(map(float,position)),target_quaternion_wxyz=list(goal.quaternion),collision_checked=False)
  self.run_operation(self.motion,self.motion.start(goal),success_state='reached')
  self.event(stage+'_REACHED',control='direct_cartesian_position',collision_checked=False)

 def move_joint_offset_from_named(self,base_name,joint1_delta,stage):
  """仿真中的 readout→sleep 过渡：只改变 joint1，再执行关节目标。"""
  targets=self.cfg.get('named_joint_targets',{})
  if base_name not in targets:raise RuntimeError(f'Missing named joint target: {base_name}')
  target=dict(targets[base_name]);target['joint1']=float(target['joint1'])+float(joint1_delta)
  arm={f'joint{i}':target[f'joint{i}'] for i in range(1,7)}
  if self.direct_position:
   pose=self.fk(target)
   self.move_tip(pose['spad_measurement_tip'][:3,3],pose['spad_measurement_tip'][:3,:3],stage)
   return
  self.event(stage,control='joint_target',target_joints=target)
  self.run_operation(self.motion,self.motion.start_joints(arm),success_state='executed')
  self.event(stage+'_REACHED',control='joint_target')
 def read_result(self):
  return {'value':self.cfg['mock_reading'],'unit':'SPAD_debug','source':'fixed_debug_value','valid_measurement':False}
 def execute(self):
  try:
   end=time.monotonic()+60
   while not self.fresh() and time.monotonic()<end:self.spin()
   if not self.fresh():raise RuntimeError('No actual MuJoCo feedback')
   if self.direct_position:
    ready_deadline=time.monotonic()+30
    while (self.motion.pub.get_subscription_count()==0 or not self.motion.fresh()) and time.monotonic()<ready_deadline:
     self.spin()
    if self.motion.pub.get_subscription_count()==0:raise RuntimeError('MuJoCo Cartesian controller unavailable after 30s')
    if not self.motion.fresh():raise RuntimeError('No fresh Cartesian feedback after 30s')
   else:
    for client in [self.scene,self.valid,self.ik]:
     if not client.wait_for_service(timeout_sec=15):raise RuntimeError('MoveIt service unavailable')
    if not self.motion.client.wait_for_server(timeout_sec=15):raise RuntimeError('MoveIt action unavailable')
   named=self.cfg.get('named_joint_targets')
   if named:
    # 真机和仿真使用同一份安装模式专属 readout 关节姿态。
    sleep=self.fk(named['sleep'])['spad_measurement_tip'].copy()
    readout=self.fk(named['readout'])['spad_measurement_tip'].copy()
   else:
    sleep=self.fk()['spad_measurement_tip'].copy();readout=sleep.copy()
   env=os.environ.copy();env['PIPER_SPAD_SCENE']=f"measurement/{self.cfg['installation_variant']}";self.vlog=(self.path/'video.log').open('w')
   self.recorder=subprocess.Popen([str(ROOT/'mujoco/record.sh'),'--duration','600','--fps','10','--width','640','--height','480','--stop-file',str(self.path/'video.stop'),'--output',str(self.path/'measurement.mp4')],env=env,stdout=self.vlog,stderr=subprocess.STDOUT)
   planning_info={k:self.report[k] for k in ['planning_mode','collision_checking_enabled','allow_leaf_contact','ignore_plant_collisions']}
   planning_info.update(velocity_scale=self.move_cfg.get('velocity_scale'),
                        acceleration_scale=self.move_cfg.get('acceleration_scale'),
                        ompl_path_tolerance_rad=self.move_cfg.get('ompl_path_tolerance_rad'))
   self.event('PLANNING_MODE',**planning_info)
   self.environment();used=[];failures=[]
   if self.args.vision_only:
    result=self.observe(1);self.report.update(state='VISION_CAPTURED',detected_count=result['detected_count'],usable_target_count=len(result['candidates']));raise VisionDone()
   measured=run_measurements(self,self.args.count,sleep,readout)
   self.report['requested_count']=self.args.count
   self.report['valid_measurement_count']=measured
   if measured!=self.args.count:
    raise RuntimeError(f'Measured {measured}/{self.args.count} targets')
   self.report['state']='COMPLETED'
  except VisionDone:pass
  except Exception as exc:
   self.report['error']=str(exc)
   self.report['state']='PARTIAL' if self.rows else 'FAILED'
   self.event('FAILED',error=str(exc),successful_count=len(self.rows),requested_count=self.args.count)
  finally:
   self.report['debug_completed_count']=len(self.rows);self.report['valid_measurement_count']=len(self.rows);self.report['requested_count']=self.args.count;self.report['events']=self.events
  self.report['limitations']=['fixed simulated readout; no OCR measurement','SPAD upper jaw fixed; gripper closure is only a debug action','tool local +Z aligned to leaf projected normal using simulation geometry convention; not a physical calibration',('Direct Cartesian position debug: MoveIt IK, planning-scene collision and path collision checks were skipped' if self.direct_position else ('MoveIt collision checks disabled for simulation debug' if self.ignore_collisions else ('all robot/plant collision pairs allowed; self/ground checks retained' if self.cfg.get('ignore_plant_collisions',False) else 'plant collision policy applied through MoveIt mesh; native plant has no contact physics')))]
  if self.cfg.get('allow_leaf_contact',False):self.report['limitations'].append('Simulation permits robot/SPAD contact with configured leaf mesh nodes; no leaf deformation/contact-force model')
  if self.ignore_collisions:
   self.report['limitations'].append('SIM DEBUG: MoveIt self/environment collision checks disabled; joint limits and arrival feedback remain enabled; native MuJoCo contacts unchanged')
   # Restore the checked scene before terminating our owned simulator.
   self.ignore_collisions=False
   try:self.environment();self.report['collision_matrix_restored']=True
   except Exception as exc:self.report['collision_matrix_restored']=False;self.report['collision_restore_error']=str(exc)
  if self.recorder:
   (self.path/'video.stop').touch();end=time.monotonic()+45
   while self.recorder.poll() is None and time.monotonic()<end:self.spin()
   if self.recorder.poll() is None:self.recorder.terminate();self.recorder.wait(timeout=5)
   self.vlog.close();self.report['video_returncode']=self.recorder.returncode
   if self.recorder.returncode!=0:
    self.report['video_error']='Recording failed; see video.log'
    if self.report['state'] in ('COMPLETED','VISION_CAPTURED'):self.report['state']='FAILED_RECORDING'
  (self.path/'summary.json').write_text(json.dumps(self.report,indent=2)+'\n')
  if self.sim:
   self.sim.send_signal(signal.SIGINT)
   try:self.sim.wait(timeout=20)
   except subprocess.TimeoutExpired:self.sim.terminate()
   self.simlog.close()
  if rclpy.ok():
   self.node.destroy_node();rclpy.shutdown()
  print(json.dumps(self.report,indent=2));return 0 if self.report['state'] in ('COMPLETED','VISION_CAPTURED') else 1
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--ignore-collisions',action='store_true',help='Simulation only: allow self/environment collisions in MoveIt IK + OMPL; requires --launch-sim');p.add_argument('--debug-direct-position',action='store_true',help='Simulation only: publish Cartesian targets directly; skip MoveIt IK and all collision checks');p.add_argument('--config',type=Path,default=DEFAULT);p.add_argument('--calib','--calib-file',dest='calib',type=Path,help='Eye-to-hand calibration result.json; positions the simulated RGB-D camera');p.add_argument('--vision-only',action='store_true');p.add_argument('--count',type=int,default=1);p.add_argument('--output',type=Path,required=True);p.add_argument('--launch-sim',action='store_true');a=p.parse_args()
 if a.ignore_collisions and not a.launch_sim:p.error('--ignore-collisions requires --launch-sim')
 if a.ignore_collisions and a.debug_direct_position:p.error('--ignore-collisions and --debug-direct-position are mutually exclusive')
 if not 1<=a.count<=100:p.error('count must be 1..100')
 raise SystemExit(Run(a).execute())
