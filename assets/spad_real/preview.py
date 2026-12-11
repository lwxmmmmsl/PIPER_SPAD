"""静态装配检查：独立指定两夹口角度，导出 GLB 及末端局部三视图。"""
from pathlib import Path
import argparse
import json
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parent

def origin(e):
    t=np.eye(4)
    if e is not None:
        t[:3,3]=np.fromstring(e.get('xyz','0 0 0'),sep=' ')
        t[:3,:3]=Rotation.from_euler('xyz',np.fromstring(e.get('rpy','0 0 0'),sep=' ')).as_matrix()
    return t

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--finger',type=float,default=json.loads((ROOT/'mount.json').read_text())['preview_finger_m'])
    p.add_argument('--jaw',type=float,default=json.loads((ROOT/'mount.json').read_text())['preview_spad_jaw_rad'])
    a=p.parse_args();tree=ET.parse(ROOT/'wx250s_with_spad.urdf').getroot()
    q=dict(waist=0.,shoulder=-.7,elbow=.8,forearm_roll=0.,wrist_angle=-.1,wrist_rotate=np.pi/2,gripper=0.,left_finger=a.finger,right_finger=-a.finger,spad_jaw_hinge=a.jaw)
    poses={'wx250s_base_link':np.eye(4)};pending=list(tree.findall('joint'))
    while pending:
        progress=False
        for j in pending[:]:
            parent=j.find('parent').get('link')
            if parent not in poses:continue
            t=origin(j.find('origin'));angle=q.get(j.get('name'),0)
            if j.get('type') in ('revolute','prismatic'):
                lim=j.find('limit');assert float(lim.get('lower'))<=angle<=float(lim.get('upper'))
                r=np.eye(4);axis=np.fromstring(j.find('axis').get('xyz'),sep=' ')
                if j.get('type')=='prismatic':r[:3,3]=axis*angle
                else:r[:3,:3]=Rotation.from_rotvec(axis*angle).as_matrix()
                t=t@r
            poses[j.find('child').get('link')]=poses[parent]@t;pending.remove(j);progress=True
        if not progress:raise ValueError('Invalid URDF tree')
    scene=trimesh.Scene();local=[];gripper_inv=np.linalg.inv(poses['wx250s_fingers_link'])
    materials={m.get('name'):np.fromstring(m.find('color').get('rgba'),sep=' ') for m in tree.findall('material') if m.find('color') is not None}
    for link in tree.findall('link'):
        name=link.get('name')
        for i,v in enumerate(link.findall('visual')):
            mesh=v.find('geometry/mesh')
            if mesh is not None:
                m=trimesh.load(ROOT/mesh.get('filename'),force='mesh');m.apply_scale(np.fromstring(mesh.get('scale','1 1 1'),sep=' '))
            else:m=trimesh.creation.box(np.fromstring(v.find('geometry/box').get('size'),sep=' '))
            mat=v.find('material');color=materials.get(mat.get('name'),[.1,.5,.9,1]) if mat is not None else [.8,.8,.8,1]
            m.visual.face_colors=np.array(color)*255;m.apply_transform(poses[name]@origin(v.find('origin')))
            scene.add_geometry(m,node_name=f'{name}_{i}')
            if name in ('wx250s_left_finger_link','wx250s_right_finger_link') or name.startswith('spad_'):
                m=m.copy();m.apply_transform(gripper_inv);local.append((name,m))
    scene.export(ROOT/'assembly.glb')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    fig,axs=plt.subplots(1,3,figsize=(15,6))
    for ax,(u,v,title) in zip(axs,[(1,2,'Cross mount: Y-Z'),(1,0,'Jaw contact: Y-X'),(2,0,'Finger side: Z-X')]):
        for name,m in local:
            # 投影三角面，安装方案示意；不是碰撞求解。
            color='ivory' if name.startswith('spad_') else 'gold'
            if name in ('spad_mount_pad','spad_upper_pusher'):color='dodgerblue'
            if name=='spad_upper_jaw':color='salmon'
            ax.add_collection(PolyCollection(m.triangles[:,:,[u,v]]*1000,facecolors=color,edgecolors='none',alpha=.65))
        ax.autoscale();ax.set_aspect('equal');ax.set_title(title);ax.set_xlabel('mm');ax.set_ylabel('mm');ax.grid(alpha=.3)
    fig.suptitle(f'Assembly concept | finger={a.finger:.4f} m, SPAD jaw={a.jaw:.2f} rad | independent angles, no contact simulation')
    fig.tight_layout();fig.savefig(ROOT/'assembly_preview.png',dpi=160)
    print(ROOT/'assembly_preview.png')
if __name__=='__main__':main()
