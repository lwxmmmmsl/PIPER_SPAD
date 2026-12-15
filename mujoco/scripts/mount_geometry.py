"""Solve a mount point on the actual scaled STL surface, in the initial world frame."""
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

def vector(text):return np.fromstring(text,sep=' ')
def transform(body):
 t=np.eye(4);t[:3,3]=vector(body.get('pos','0 0 0'))
 if 'quat' in body.attrib:
  q=vector(body.get('quat'));t[:3,:3]=Rotation.from_quat(q[[1,2,3,0]]).as_matrix()
 else:t[:3,:3]=Rotation.from_euler('xyz',vector(body.get('euler','0 0 0'))).as_matrix()
 return t

def body_poses(scene,q):
 poses={}
 def visit(b,parent):
  t=parent@transform(b)
  for j in b.findall('joint'):
   axis=vector(j.get('axis','0 0 1'));value=q.get(j.get('name'),0);motion=np.eye(4)
   if j.get('class')=='finger' or j.get('type')=='slide':motion[:3,3]=axis*value
   else:motion[:3,:3]=Rotation.from_rotvec(axis*value).as_matrix()
   t=t@motion
  poses[b.get('name')]=t
  for child in b.findall('body'):visit(child,t)
 for world in scene.findall('worldbody'):
  for b in world.findall('body'):visit(b,np.eye(4))
 return poses

def stl_triangles(path):
 raw=Path(path).read_bytes();n=int.from_bytes(raw[80:84],'little')
 if len(raw)!=84+50*n:raise ValueError('Expected binary STL: '+str(path))
 dtype=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('attribute','<u2')])
 return np.frombuffer(raw,offset=84,count=n,dtype=dtype)['v'].astype(float)

def solve_mount(scene,mount):
 poses=body_poses(scene,mount['initial_joint_positions']);spad=scene.find(".//body[@name='spad_body']")
 assets={m.get('name',Path(m.get('file')).stem):m for m in scene.findall('asset/mesh')}
 triangles=[]
 for b in spad.iter('body'):
  for g in b.findall('geom'):
   if g.get('contype')!='0' or 'mesh' not in g.attrib:continue
   mesh=assets[g.get('mesh')];v=stl_triangles(mesh.get('file'))*vector(mesh.get('scale','1 1 1'))
   t=poses[b.get('name')]@transform(g);triangles.append(v@t[:3,:3].T+t[:3,3])
 tri=np.concatenate(triangles);lower=tri.reshape(-1,3).min(axis=0);upper=tri.reshape(-1,3).max(axis=0)
 height=float(mount['attachment']['height_above_lowest_m']);z=lower[2]+height
 if not lower[2]<z<upper[2]:raise ValueError('Attachment height outside SPAD')
 # Slice triangles at the exact height; then intersect the slice at its X midpoint.
 segments=[]
 for vertices in tri:
  hits=[]
  for a,b in zip(vertices,np.roll(vertices,-1,axis=0)):
   if abs(a[2]-z)<1e-10:hits.append(a)
   if (a[2]-z)*(b[2]-z)<0:hits.append(a+(b-a)*(z-a[2])/(b[2]-a[2]))
  if len(hits)>=2:
   points=np.unique(np.round(hits,12),axis=0)
   if len(points)>=2:segments.append(points[:2])
 if not segments:raise ValueError('No mesh section at requested height')
 segments=np.array(segments);x=(segments[:,:,0].min()+segments[:,:,0].max())/2;hits=[]
 for a,b in segments:
  if abs(b[0]-a[0])<1e-12:
   if abs(x-a[0])<1e-10:hits.extend([a,b])
  elif min(a[0],b[0])-1e-10<=x<=max(a[0],b[0])+1e-10:hits.append(a+(b-a)*(x-a[0])/(b[0]-a[0]))
 if not hits:raise ValueError('No +Y surface at section center')
 mode=mount.get('attachment',{}).get('mode','world_positive_y_surface')
 if mode=='world_positive_y_surface':
  point=max(hits,key=lambda p:p[1])
 elif mode=='world_negative_y_surface':
  point=min(hits,key=lambda p:p[1])
 else:
  raise ValueError('Unsupported attachment mode: '+str(mode))
 T=poses['spad_body'];local=T[:3,:3].T@(point-T[:3,3])
 parent=poses[mount['parent_link']];center=np.array(mount['attachment']['finger_center_local_m'])
 new_position=center-transform(spad)[:3,:3]@local
 target=parent[:3,:3]@center+parent[:3,3];delta=target-point
 return new_position.tolist(),{'reference_joints':mount['initial_joint_positions'],
  'spad_attachment_local_m':local.tolist(),'finger_center_local_m':center.tolist(),
  'attachment_world_m':target.tolist(),'world_lowest_z_after_m':float(lower[2]+delta[2]),
  'height_above_lowest_m':float(target[2]-(lower[2]+delta[2])),
  'selection':('max world Y surface at mesh horizontal section X midpoint' if mode=='world_positive_y_surface' else 'min world Y surface at mesh horizontal section X midpoint'),
  'position_m':new_position.tolist(),'alignment_error_m':float(np.linalg.norm(new_position+transform(spad)[:3,:3]@local-center))}
