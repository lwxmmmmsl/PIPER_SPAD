"""Shared ROS MoveIt kinematics, flange arrival and timed gripper policy."""
import time
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from moveit_msgs.srv import GetPositionIK,GetStateValidity
from piper_spad_core.contracts import Pose
from piper_spad_core.tool_geometry import normal_preserving_rotations
from .adapters import to_msg
class RosMotionMixin:
 def feedback(self,msg):
  stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
  values=dict(zip(msg.name,msg.position))
  # MuJoCo/官方驱动有两种反馈格式：
  # 1) joint7、joint8 两个相向的夹指关节；
  # 2) 一个总开口量 gripper。
  # 运动学只需要前六轴，但 FK 会遍历完整 URDF，所以这里把两种格式
  # 统一成 joint7/joint8，避免因为消息格式不同而被误判为“反馈过期”。
  if 'gripper' in values and ('joint7' not in values or 'joint8' not in values):
   try:
    half=float(values['gripper'])/2.0
    values.setdefault('joint7',half)
    values.setdefault('joint8',-half)
   except (TypeError,ValueError):
    return
  if 'joint7' in values and 'joint8' not in values: values['joint8']=-float(values['joint7'])
  if 'joint8' in values and 'joint7' not in values: values['joint7']=-float(values['joint8'])
  required=[f'joint{i}' for i in range(1,9)]
  # 仿真刚启动时 /joint_states 的首帧可能仍是 ROS 时间 0；只要消息是
  # 新收到的有效数据就应当接受，不能因为 stamp==0 把所有反馈丢掉。
  # 后续只有在时间戳为正且确实倒退时才过滤旧消息。
  if (stamp>0 and self.stamp>0 and stamp<=self.stamp) or not all(name in values and np.isfinite(values[name]) for name in required):return
  if stamp<=self.stamp: stamp=self.stamp+1
  self.states=values;self.stamp=stamp;self.received=time.monotonic()

 def spin(self):rclpy.spin_once(self.node,timeout_sec=.01)

 def fresh(self):
  # 目标坐标轴渲染会调用外部渲染器并阻塞几秒。返回前先处理一次
  # ROS 回调队列，否则持续发布的 /joint_states 会被误报为 stale。
  for _ in range(3): self.spin()
  return bool(self.states) and time.monotonic()-self.received<.5

 def wait(self,future,timeout=30):
  end=time.monotonic()+timeout
  while not future.done():
   self.spin()
   if time.monotonic()>end:raise TimeoutError('ROS service timeout')
  return future.result()

 def fk(self,states=None):
  states=self.states if states is None else states;poses={'base_link':np.eye(4)}
  for j in self.joints:
   o=j.find('origin');t=np.eye(4);t[:3,3]=np.fromstring(o.get('xyz'),sep=' ');t[:3,:3]=Rotation.from_euler('xyz',np.fromstring(o.get('rpy'),sep=' ')).as_matrix();m=np.eye(4)
   if j.get('type')!='fixed':
    a=np.fromstring(j.find('axis').get('xyz'),sep=' ');q=states[j.get('name')]
    if j.get('type')=='prismatic':m[:3,3]=a*q
    else:m[:3,:3]=Rotation.from_rotvec(a*q).as_matrix()
   poses[j.find('child').get('link')]=poses[j.find('parent').get('link')]@t@m
  return poses

 def pose(self,T):
  q=Rotation.from_matrix(T[:3,:3]).as_quat();return Pose(tuple(T[:3,3]),tuple(q[[3,0,1,2]]),'base_link')

 def flange_feedback(self):return (self.pose(self.fk()['link6']),self.received) if self.fresh() else (None,self.received)

 def gripper_mount(self,states=None):
  """返回 gripper_base 到 SPAD 测量口的固定安装变换。"""
  tf=states if isinstance(states,dict) and 'link6' in states else (self.fk(states) if states is not None else self.fk())
  if 'spad_measurement_tip' not in tf or 'link6' not in tf:return np.eye(4)
  gripper=tf.get('gripper_base',tf['link6'])
  mount=np.linalg.inv(gripper)@tf['spad_measurement_tip']
  configured=getattr(self,'cfg',{}).get('tcp_offset_gripper_base_m')
  if configured is not None:
   v=np.asarray(configured,dtype=float)
   if v.shape!=(3,) or not np.isfinite(v).all():raise ValueError('Invalid tcp_offset_gripper_base_m')
   mount[:3,3]=v
  return mount

 def gripper_link6_mount(self,states=None):
  """返回 link6 到 gripper_base 的固定变换。"""
  tf=states if isinstance(states,dict) and 'link6' in states else (self.fk(states) if states is not None else self.fk())
  if 'link6' not in tf:return np.eye(4)
  # 当前 URDF 没有独立的 gripper_base link，只有 link6、link7、link8。
  # gripper_base 是我们定义的虚拟安装坐标系：其到 SPAD 测量口的
  # 关系由 tcp_offset_gripper_base_m 指定。因此不能简单把 link6 当作
  # gripper_base，否则 MoveIt 会漏掉 link6 到虚拟夹爪基座的安装偏移。
  if getattr(self,'cfg',{}).get('tcp_offset_gripper_base_m') is not None and 'spad_measurement_tip' in tf:
   gripper_world=np.asarray(tf['spad_measurement_tip'])@np.linalg.inv(self.gripper_mount(tf))
   return np.linalg.inv(tf['link6'])@gripper_world
  gripper=tf.get('gripper_base',tf['link6'])
  return np.linalg.inv(tf['link6'])@gripper

 def gripper_to_spad(self,gripper_target,states=None):
  """由 gripper_base 目标位姿计算 SPAD 测量口目标位姿。"""
  return np.asarray(gripper_target)@self.gripper_mount(states)

 def spad_to_gripper(self,tcp_target,states=None):
  """由 SPAD 测量口（TCP）目标位姿反解 gripper_base 目标位姿。"""
  return np.asarray(tcp_target)@np.linalg.inv(self.gripper_mount(states))

 def gripper_to_link6(self,gripper_target,states=None):
  """MoveIt 使用 link6，因此将 gripper_base 目标换算为 link6 目标。"""
  return np.asarray(gripper_target)@np.linalg.inv(self.gripper_link6_mount(states))

 def gripper_to_spad_rotation(self,gripper_rotation):
  """兼容旧调用：只转换旋转，不改变当前姿态逻辑。"""
  g=np.eye(4);g[:3,:3]=np.asarray(gripper_rotation)
  if getattr(self,'cfg',{}).get('installation_variant')=='right':
   return np.asarray(gripper_rotation)
  return self.gripper_to_spad(g)[:3,:3]

 def leaf_gripper_rotation(self,rotation):
  """按安装方式把叶片坐标约定转换为 gripper_base 姿态。

  左指保持原约定：+Y=法向、+X=边缘到目标。
  右指要求 -Y=法向、-X=边缘到目标，因此在局部坐标中绕 Z 旋转 180°。
  """
  rotation=np.asarray(rotation,dtype=float)
  if getattr(self,'cfg',{}).get('installation_variant')=='right':
   return rotation@np.diag([-1.0,-1.0,1.0])
  return rotation

 def target_gripper_pose(self,position,rotation,states=None):
  """把叶片目标点和目标姿态转换为 gripper_base 目标位姿。"""
  position=np.asarray(position,dtype=float);rotation=np.asarray(rotation,dtype=float)
  if getattr(self,'cfg',{}).get('installation_variant')=='right':
   offset=np.asarray(self.cfg['tcp_offset_gripper_base_m'],dtype=float)
   target=np.eye(4);target[:3,:3]=rotation;target[:3,3]=position-rotation@offset
   return target
  desired=np.eye(4);desired[:3,:3]=rotation;desired[:3,3]=position
  return self.spad_to_gripper(desired,states)

 def measured_target_pose(self,states):
  """返回当前状态下用于目标误差检查的 gripper_base 参考点姿态。"""
  tf=states if isinstance(states,dict) and 'link6' in states else self.fk(states)
  if getattr(self,'cfg',{}).get('installation_variant')=='right':
   gripper=tf['link6']@self.gripper_link6_mount(states)
   offset=np.asarray(self.cfg['tcp_offset_gripper_base_m'],dtype=float)
   point=gripper[:3,3]+gripper[:3,:3]@offset
   return point,gripper[:3,:3]
  return tf['spad_measurement_tip'][:3,3],tf['spad_measurement_tip'][:3,:3]

 def save_strict_ik_debug(self,point,rotation,label=None):
  """在最近一次相机图像上绘制目标 gripper_base 坐标轴。

  红/绿/蓝分别表示 +X/+Y/+Z。图像使用 RGB-D 采集的原始相机视角；
  既可记录严格姿态失败的首选目标，也可记录最终选中的备用姿态。
  """
  frame=getattr(self,'last_observation_frame',None)
  if frame is None:return
  try:
   import json
   from pathlib import Path
   from PIL import Image,ImageDraw
   frame=Path(frame);image=Image.open(frame/'rgb.png').convert('RGB');meta=json.loads((frame/'camera.json').read_text())
   K=np.asarray(meta['K'],dtype=float)
   # 文件名虽写作 T_robot_base_camera_optical，但采集器保存的是
   # camera_optical -> robot_base；绘制时需要反解为 robot_base -> camera_optical。
   T=np.linalg.inv(np.asarray(meta['T_robot_base_camera_optical'],dtype=float))
   tcp=np.eye(4);tcp[:3,:3]=rotation;tcp[:3,3]=np.asarray(point,float)
   gripper=self.target_gripper_pose(point,rotation,self.states);origin=gripper[:3,3];axes=gripper[:3,:3]
   def project(p):
    c=T@np.r_[p,1.0]
    if c[2]<=1e-6:return None
    uv=K@c[:3];return tuple(np.rint(uv[:2]/uv[2]).astype(int))
   p0=project(origin);draw=ImageDraw.Draw(image)
   if p0 is not None:
    colors=[(255,0,0),(0,255,0),(0,0,255)];labels=['+X','+Y','+Z'];length=.06
    for axis,color,label in zip(axes.T,colors,labels):
     p1=project(origin+length*axis)
     if p1 is not None:
      draw.line([p0,p1],fill=color,width=5);draw.ellipse((p1[0]-5,p1[1]-5,p1[0]+5,p1[1]+5),fill=color);draw.text((p1[0]+6,p1[1]+6),label,fill=color)
    draw.ellipse((p0[0]-6,p0[1]-6,p0[0]+6,p0[1]+6),outline=(255,255,0),width=3)
   suffix='' if label is None else f'_leaf_{label}'
   out=frame/f'strict_ik_target_gripper_axes{suffix}.png';image.save(out)
   self.event('STRICT_IK_DEBUG_IMAGE',path=str(out),camera_view=True,axis_colors={'x':'red','y':'green','z':'blue'},gripper_target_matrix=gripper.tolist())
  except Exception as exc:
   self.event('STRICT_IK_DEBUG_IMAGE_FAILED',error=str(exc))

 def run_operation(self,port,key,success_state='reached'):
  end=time.monotonic()+self.cfg['operation_timeout_s']+5
  try:
   while time.monotonic()<end:
    self.spin()
    if not self.fresh():raise RuntimeError('Feedback stale')
    state=port.poll(key)
    if state==success_state:return
    if state!='executing':
     result=getattr(port,'last_result',None);code=getattr(getattr(result,'error_code',None),'val',None)
     label=getattr(port,'__class__',type(port)).__name__
     target=getattr(port,'target',None)
     self.event('MOVEIT_EXECUTION_RESULT',controller=label,state=state,moveit_error_code=code,
                action_status=getattr(getattr(port,'last_result',None),'status',None),
                target_position=list(getattr(target,'position',())) if target is not None else None,
                target_quaternion=list(getattr(target,'quaternion',())) if target is not None else None)
     raise RuntimeError('Operation '+state+' via '+label+(f' (MoveIt error_code={code})' if code is not None else ''))
   raise TimeoutError('Operation deadline')
  except BaseException:
   port.cancel(key);stop=time.monotonic()+3
   while time.monotonic()<stop:
    self.spin()
    if port.poll(key) in ('canceled','failed'):break
   raise

 def log_state_validity(self,states,context):
  req=GetStateValidity.Request()
  req.robot_state.joint_state.name=list(states)
  req.robot_state.joint_state.position=list(states.values())
  result=self.wait(self.valid.call_async(req),5)
  contacts=[dict(body1=c.contact_body_1,body2=c.contact_body_2,
                 depth_m=c.depth,position_m=[c.position.x,c.position.y,c.position.z],
                 frame=c.header.frame_id) for c in result.contacts]
  self.event('MOVEIT_STATE_CHECK',context=context,valid=result.valid,
             joint_positions=states,contacts=contacts,
             constraint_results=[dict(satisfied=c.result,distance=c.distance) for c in result.constraint_result])
  return result

 def diagnose_ik_failure(self,request,seed,context):
  # Diagnostic only: the result never reaches a controller or the accepted seed.
  import copy
  self.log_state_validity(seed,context+'_seed')
  diagnostic=copy.deepcopy(request)
  diagnostic.ik_request.avoid_collisions=False
  result=self.wait(self.ik.call_async(diagnostic),5)
  code=result.error_code.val
  self.event('MOVEIT_DIAGNOSTIC_IK',context=context,execution_allowed=False,
             avoid_collisions=False,moveit_error_code=code,
             interpretation='solution_requires_state_check' if code==1 else 'no_solution_found_in_timeout_not_proof_of_unreachability')
  if code==1:
   q=dict(seed)
   joints=dict(zip(result.solution.joint_state.name,result.solution.joint_state.position))
   if not all(f'joint{i}' in joints and np.isfinite(joints[f'joint{i}']) for i in range(1,7)):
    self.event('MOVEIT_DIAGNOSTIC_ERROR',context=context,error='Missing finite arm joints')
    return
   q.update({f'joint{i}':joints[f'joint{i}'] for i in range(1,7)})
   self.log_state_validity(q,context+'_diagnostic_solution')

 def position_priority_ik(self,candidates,point,retreat):
  """姿态无解时，用 URDF 数值 FK 求位置解，再交给 MoveIt 检查和规划。

  MoveIt 的 PositionIK 服务会把 ``pose_stamped`` 姿态继续当作硬约束，
  所以不能靠删掉 OrientationConstraint 实现真正的位置优先。这里使用
  scipy 的有界最小二乘只拟合 SPAD 测量口 XYZ；得到关节解后仍调用
  ``/check_state_validity``，实际执行仍通过 MoveIt 的关节规划器。
  """
  from scipy.optimize import least_squares
  names=[f'joint{i}' for i in range(1,7)]
  limits={j.get('name'):j.find('limit') for j in self.joints if j.get('name') in names}
  lower=np.array([float(limits[n].get('lower')) for n in names]);upper=np.array([float(limits[n].get('upper')) for n in names])
  best=None
  for label,angle,rotation,dx,dy,dz in candidates:
   seed=self.states.copy();solutions={};errors=[];valid_candidate=True
   for stage,position in [('INSERT',point),('RETREAT',retreat)]:
    if not self.fresh():raise RuntimeError('Feedback stale during position-priority IK')
    # 仿真反馈在零位附近可能有几万分之一的越界数值误差，最小二乘法要求
    # 初值严格位于边界内，因此先做一个极小的边界裁剪。
    x0=np.clip(np.array([seed[n] for n in names],dtype=float),lower+1e-8,upper-1e-8)
    target=np.asarray(position,dtype=float)
    def residual(values):
     q=seed.copy();q.update(dict(zip(names,values)))
     return self.measured_target_pose(q)[0]-target
    started=time.monotonic();solution=least_squares(residual,x0,bounds=(lower,upper),max_nfev=500,xtol=1e-8,ftol=1e-8,gtol=1e-8)
    q=seed.copy();q.update(dict(zip(names,solution.x)))
    actual_point,actual_rotation=self.measured_target_pose(q);pe=float(np.linalg.norm(actual_point-target));oe=float(Rotation.from_matrix(rotation.T@actual_rotation).magnitude())
    self.event('MOVEIT_POSITION_IK_RESULT',endpoint=stage,candidate=label,solver='bounded_fk_least_squares',
               elapsed_s=time.monotonic()-started,solver_success=bool(solution.success),
               position_error_m=pe,orientation_error_rad=oe)
    if not solution.success or pe>self.cfg['position_tolerance_m']:
     valid_candidate=False;break
    validity=self.log_state_validity(q,stage+'_position_priority')
    self.event('MOVEIT_POSITION_PRIORITY_CHECK',endpoint=stage,valid=validity.valid,
               position_error_m=pe,orientation_error_rad=oe,position_tolerance_m=self.cfg['position_tolerance_m'])
    if not validity.valid:
     valid_candidate=False;break
    errors.append((pe,oe));solutions[stage]={n:float(q[n]) for n in names};seed=q
   if valid_candidate and len(solutions)==2:
    score=sum(pe*100.0+oe for pe,oe in errors)
    if best is None or score<best[0]:best=(score,rotation,solutions,errors,label,angle,dx,dy,dz)
  if best is None:return None
  _,rotation,solutions,errors,label,angle,dx,dy,dz=best
  # 流程先调用 APPROACH，再调用 INSERT；两者都使用 RETREAT 的预接近解。
  solutions['APPROACH']=dict(solutions['RETREAT'])
  self.position_priority_targets=solutions
  self.event('IK_POSITION_PRIORITY',candidate=label,angle_deg=angle,attitude_fallback_deg=[dx,dy,dz],
             orientation_relaxed=True,solver='bounded_fk_least_squares',
             insert_position_error_m=errors[0][0],retreat_position_error_m=errors[1][0],
             insert_orientation_error_rad=errors[0][1],retreat_orientation_error_rad=errors[1][1])
  return rotation

 def select_orientation(self,point,retreat,normal,rear_direction=None,edge_point=None,target_label=None):
  # Endpoint filtering always uses the checked scene, even in the path-debug mode.
  debug=self.ignore_collisions;self.ignore_collisions=False
  self.position_priority_targets={}
  try:
   self.environment(point)
   angles=self.cfg.get('normal_rotation_angles_deg',[0,30,-30,60,-60,90,-90,120,-120,150,-150,180])
   candidates=[]
   fixed_axis=self.cfg.get('fixed_tcp_axis_base')
   if fixed_axis is not None:
    from piper_spad_core.tool_geometry import tcp_orientation_from_axis
    local_axis=self.cfg.get('fixed_tcp_axis_local','x')
    candidates=[('fixed_tcp_axis',0.0,tcp_orientation_from_axis(fixed_axis,local_axis),0.0,0.0,0.0)]
   else:
    for angle,gripper_rotation in normal_preserving_rotations(normal,angles,rear_direction,edge_point,point):
     rotation=self.gripper_to_spad_rotation(self.leaf_gripper_rotation(gripper_rotation))
     candidates.append((f'normal_{angle:g}',angle,rotation,0.0,0.0,0.0))
   # If preserving the measured normal has no IK solution, try small attitude
   # deviations around that target.  This is deliberately bounded: each XYZ
   # attitude component is limited to +/-20 degrees and the normal-preserving
   # candidates are always attempted first.
   # 备用姿态搜索顺序固定为 Y -> Z -> X，且任何单轴偏转不超过 20°。
   limit=min(abs(float(self.cfg.get('attitude_fallback_limit_deg',20.0))),20.0)
   step=min(abs(float(self.cfg.get('attitude_fallback_step_deg',5.0))),limit)
   if fixed_axis is None and limit>0 and step>0:
    # 按距离从近到远交替搜索正负角度：+5、-5、+10、-10…+20、-20。
    offsets=[]
    magnitude=step
    while magnitude<=limit+1e-9:
     offsets.extend((magnitude,-magnitude));magnitude+=step
    for angle,base in normal_preserving_rotations(normal,angles,rear_direction,edge_point,point):
     for axis in (1,2,0):
      for delta in offsets:
       d=[0.0,0.0,0.0];d[axis]=delta
       gripper_rotation=Rotation.from_euler('xyz',d,degrees=True).as_matrix()@base
       rotation=self.gripper_to_spad_rotation(self.leaf_gripper_rotation(gripper_rotation))
       candidates.append((f'attitude_{axis}_{delta:g}_from_{angle:g}',angle,rotation,*d))
   # 不在 IK 搜索前渲染首选姿态：首选可能无解，备用姿态才是实际执行姿态。
   # 成功选中后再渲染，确保调试图与机械臂真正执行的姿态一致。
   renderer=getattr(self,'render_target_axes',None)
   for label,angle,rotation,dx,dy,dz in candidates:
    # rotation 是 SPAD 测量口的目标旋转；这里明确反解 gripper_base，
    # 不再额外叠加 joint6 旋转偏置。
    seed=self.states.copy();ok=True
    for stage,position in [('INSERT',point),('RETREAT',retreat)]:
     if not self.fresh():
      self.event('FEEDBACK_STALE_DIAGNOSTIC',context='orientation_search',
                 feedback_age_s=(time.monotonic()-self.received if self.received else None),
                 stamp=self.stamp,received=bool(self.received),
                 joint_names=sorted(self.states) if isinstance(self.states,dict) else [])
      raise RuntimeError('Feedback stale during orientation search')
     tf=self.fk(seed);offset=np.linalg.inv(tf['link6'])@tf['spad_measurement_tip']
     desired=np.eye(4);desired[:3,:3]=rotation;desired[:3,3]=position
     gripper_target=self.target_gripper_pose(position,rotation,seed)
     flange=self.pose(self.gripper_to_link6(gripper_target,seed))
     req=GetPositionIK.Request();ik=req.ik_request;ik.group_name=self.move_cfg['group'];ik.ik_link_name='link6'
     ik.robot_state.joint_state.name=list(seed);ik.robot_state.joint_state.position=list(seed.values())
     ik.pose_stamped=to_msg(flange,self.node,'base_link');ik.timeout.sec=1;ik.avoid_collisions=True
     self.event('MOVEIT_IK_REQUEST',endpoint=stage,angle_deg=angle,attitude_fallback_deg=[dx,dy,dz],candidate=label,group=ik.group_name,
                link=ik.ik_link_name,frame='base_link',timeout_s=1,avoid_collisions=True,
                tool_target_matrix=desired.tolist(),tcp_target_matrix=desired.tolist(),
                gripper_target_matrix=gripper_target.tolist(),flange_position_m=list(flange.position),
                flange_quaternion_wxyz=list(flange.quaternion),seed_joints=seed.copy())
     started=time.monotonic()
     response=self.wait(self.ik.call_async(req),5)
     self.event('MOVEIT_IK_RESULT',endpoint=stage,angle_deg=angle,attitude_fallback_deg=[dx,dy,dz],candidate=label,
                moveit_error_code=response.error_code.val,elapsed_s=time.monotonic()-started)
     if response.error_code.val!=1:
      self.event('ORIENTATION_REJECTED',angle_deg=angle,attitude_fallback_deg=[dx,dy,dz],candidate=label,endpoint=stage,reason='collision-aware IK failed',moveit_error_code=response.error_code.val)
      try:self.diagnose_ik_failure(req,seed,stage)
      except Exception as exc:self.event('MOVEIT_DIAGNOSTIC_ERROR',context=stage,error=str(exc))
      ok=False;break
     q=dict(zip(response.solution.joint_state.name,response.solution.joint_state.position))
     if not all(f'joint{i}' in q and np.isfinite(q[f'joint{i}']) for i in range(1,7)):raise RuntimeError('IK response missing finite arm joints')
     # Keep the measured gripper opening; solve only the six-axis arm.
     seed.update({f'joint{i}':q[f'joint{i}'] for i in range(1,7)})
     actual_point,actual_rotation=self.measured_target_pose(seed)
     pe=float(np.linalg.norm(actual_point-position));oe=float(Rotation.from_matrix(rotation.T@actual_rotation).magnitude())
     check=GetStateValidity.Request();check.robot_state.joint_state.name=list(seed);check.robot_state.joint_state.position=list(seed.values())
     valid=self.log_state_validity(seed,stage+'_accepted_ik')
     self.event('MOVEIT_TCP_CHECK',endpoint=stage,position_error_m=pe,orientation_error_rad=oe,
                position_tolerance_m=self.cfg['position_tolerance_m'],
                orientation_tolerance_rad=self.cfg['orientation_tolerance_rad'])
     if not valid.valid or pe>self.cfg['position_tolerance_m'] or oe>self.cfg['orientation_tolerance_rad']:
      self.event('ORIENTATION_REJECTED',angle_deg=angle,attitude_fallback_deg=[dx,dy,dz],candidate=label,endpoint=stage,reason='state validity or TCP tolerance',position_error_m=pe,orientation_error_rad=oe,contacts=[(c.contact_body_1,c.contact_body_2) for c in valid.contacts]);ok=False;break
    if ok:
     if renderer is not None:renderer(point,rotation,target_label)
     self.event('ORIENTATION_SELECTED',angle_deg=angle,candidate=label,attitude_fallback_deg=[dx,dy,dz],normal_base=list(normal),target_tcp_axes=rotation.tolist(),collision_checked=True,endpoints=['INSERT','RETREAT'],joint_seed=seed)
     return rotation
   # 严格候选全部失败时，保存 primary target 的 gripper_base 坐标轴图；
   # 无论是否启用位置优先回退，都保留这份调试证据。
   if candidates:self.save_strict_ik_debug(point,candidates[0][2],target_label)
   if self.cfg.get('position_priority_fallback',False):
    relaxed=self.position_priority_ik(candidates,point,retreat)
    if relaxed is not None:return relaxed
   raise RuntimeError('No orientation or position-priority IK solution; see MOVEIT_* events')
  finally:
   self.ignore_collisions=debug
   if debug:self.environment(point)

 def flange_target(self,desired,offset,apply_empirical=True):
  # 旧接口保留给测试和外部调用；新流程使用明确的 TCP->gripper->link6 变换。
  target=desired@np.linalg.inv(offset)
  if apply_empirical:target[:3,3]+=np.asarray(self.cfg.get('flange_offset_base_m',[0,0,0]),dtype=float)
  return target

 def move_tip(self,position,rotation,stage):
  relaxed=getattr(self,'position_priority_targets',{}).pop(stage,None)
  if relaxed is not None:
   self.event(stage,control='moveit_position_priority',target_position=list(map(float,position)),
              orientation_relaxed=True,target_joints=relaxed)
   self.run_operation(self.motion,self.motion.start_joints(relaxed),success_state='executed')
   end=time.monotonic()+self.cfg.get('flange_correction',{}).get('settle_timeout_s',2.0);stable=0;stamp=None
   while time.monotonic()<end:
    self.spin()
    if not self.fresh():raise RuntimeError('Feedback stale during position-priority arrival')
    actual=self.fk()['spad_measurement_tip'];pe=float(np.linalg.norm(actual[:3,3]-position))
    if self.stamp!=stamp:
     stamp=self.stamp;stable=stable+1 if pe<=self.cfg['position_tolerance_m'] else 0
    if stable>=self.move_cfg['settle_samples']:
     oe=float(Rotation.from_matrix(rotation.T@actual[:3,:3]).magnitude())
     self.event(stage+'_REACHED',control='moveit_position_priority',position_error_m=pe,orientation_error_rad=oe,orientation_relaxed=True)
     return
   raise RuntimeError(f'Position-priority TCP arrival failed: {pe:.6f} m')
  desired=np.eye(4);desired[:3,:3]=rotation;desired[:3,3]=position
  tf=self.fk()
  # Captured sleep/readout poses already describe the actual tool; do not shift them again.
  # 目标链路：TCP -> gripper_base -> link6。这样日志和实际 MoveIt 末端
  # 使用同一套固定安装关系，不再把 SPAD 姿态直接误当作夹爪姿态。
  gripper_target=self.target_gripper_pose(position,rotation,tf)
  nominal=self.gripper_to_link6(gripper_target,tf)
  if stage not in ('SLEEP','READOUT'):
   nominal[:3,3]+=np.asarray(self.cfg.get('flange_offset_base_m',[0,0,0]),dtype=float)
  command=nominal.copy();settings=self.cfg.get('flange_correction',{})
  retries=settings.get('max_attempts',2);step=settings.get('max_translation_step_m',.003);rotstep=settings.get('max_rotation_step_deg',1.)
  self.event(stage,target_position=list(position),target_quaternion_wxyz=list(self.pose(desired).quaternion),
             tcp_target_matrix=desired.tolist(),gripper_target_matrix=gripper_target.tolist(),
             flange_target_position=nominal[:3,3].tolist(),arrival_reference='link6')
  for attempt in range(retries+1):
   if not self.fresh():raise RuntimeError('Feedback stale before flange motion')
   self.run_operation(self.motion,self.motion.start(self.pose(command)),success_state='executed')
   end=time.monotonic()+settings.get('settle_timeout_s',2.);stable=0;stamp=None
   while True:
    self.spin()
    if not self.fresh():raise RuntimeError('Feedback stale during flange arrival check')
    actual=self.fk();flange=actual['link6'];dp=nominal[:3,3]-flange[:3,3];dr=Rotation.from_matrix(nominal[:3,:3]@flange[:3,:3].T).as_rotvec()
    pe=float(np.linalg.norm(dp));oe=float(np.linalg.norm(dr))
    if self.stamp!=stamp:
     stamp=self.stamp;stable=stable+1 if pe<=self.cfg['position_tolerance_m'] and oe<=self.cfg['orientation_tolerance_rad'] else 0
    if stable>=self.move_cfg['settle_samples']:
     actual_point,_=self.measured_target_pose(actual)
     self.event(stage+'_REACHED',arrival_reference='link6',flange_error_m=pe,flange_orientation_error_rad=oe,target_reference_error_m=float(np.linalg.norm(actual_point-position)),corrections=attempt)
     return
    if time.monotonic()>=end:break
   self.event(stage+'_FLANGE_ERROR',attempt=attempt,flange_error_m=pe,flange_orientation_error_rad=oe)
   if attempt==retries:raise RuntimeError(f'Flange outside tolerance after {retries} corrections: {pe:.6f} m, {oe:.6f} rad')
   # Accumulate capped command bias, always measure arrival against the original nominal target.
   # Preserve existing command bias for any component already within tolerance.
   dp=dp*min(1.,step/max(pe,1e-12)) if pe>self.cfg['position_tolerance_m'] else np.zeros(3)
   dr=dr*min(1.,np.deg2rad(rotstep)/max(oe,1e-12)) if oe>self.cfg['orientation_tolerance_rad'] else np.zeros(3)
   command[:3,3]+=dp;command[:3,:3]=Rotation.from_rotvec(dr).as_matrix()@command[:3,:3]
   self.event(stage+'_CORRECTION',attempt=attempt+1,translation_step_m=dp.tolist(),rotation_step_rad=dr.tolist())

 def timed_gripper_press(self):
  # Arm remains still; the full closing sweep also covers the reverse opening path.
  self.check_gripper_sweep(True)
  self.head.start(True)
  started=time.monotonic();duration=self.cfg['hold_s']
  self.event('CLOSE_HEAD',mode='timed_press',seconds=duration)
  try:
   while time.monotonic()-started<duration:
    self.spin()
    if not self.fresh() or not self.head.fresh():raise RuntimeError('Feedback lost during timed gripper press')
    if hasattr(self.head,'check_press'):self.head.check_press()
  finally:
   # Do not wait for zero finger opening or an arm adjustment before releasing.
   key=self.head.start(False)
   self.event('OPEN_HEAD',mode='timed_press_release',close_command_duration_s=time.monotonic()-started)
   self.run_operation(self.head,key)

