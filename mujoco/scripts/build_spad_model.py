#!/usr/bin/env python3
"""Build separate native MuJoCo + consistent URDF models; never edit originals."""
from pathlib import Path
import argparse,copy,json,os,xml.etree.ElementTree as E
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
import sys
sys.path.insert(0,str(ROOT/'common/src'))
from piper_spad_core.installation import apply_installation
configured_ws=os.environ.get('PIPER_SPAD_MUJOCO_WS')
if configured_ws:
    WS=Path(configured_ws)
elif (ROOT/'external/src/agilex_ws').is_dir():
    WS=ROOT/'external/src/agilex_ws'
else:
    WS=ROOT.parent/'agilex_arm/agilex_ws'
SRC=WS/'src/agilex_piper_mujoco/models'
parser=argparse.ArgumentParser(description='生成指定安装变体的 MuJoCo 基础模型')
parser.add_argument('--variant', choices=('left','right'), default=None)
args=parser.parse_args()
if args.variant: os.environ['PIPER_SPAD_VARIANT']=args.variant
def numbers(s):return list(map(float,s.split()))
def fmt(xs):return ' '.join(format(float(x),'.12g') for x in xs)
def rpy(el):
    if 'quat' in el.attrib:
        w,x,y,z=numbers(el.get('quat'));return Rotation.from_quat([x,y,z,w]).as_euler('xyz')
    return numbers(el.get('euler','0 0 0'))
def origin(dst,el):E.SubElement(dst,'origin',xyz=el.get('pos','0 0 0'),rpy=fmt(rpy(el)))
def save(root,path):E.indent(root);E.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
installation=apply_installation({'installation_config':'config/robot_installation.json'},ROOT)
OUT=ROOT/'mujoco/models/spad'/installation['installation_variant'];OUT.mkdir(parents=True,exist_ok=True)
mount_path=Path(installation['mujoco_mount_config'])
mount_path=mount_path if mount_path.is_absolute() else ROOT/mount_path
mount=json.loads(mount_path.read_text())
mount['position_offset_m'] = installation['mount_translation_m']
scene=E.parse(SRC/'demo/piper_slope_demo.xml').getroot()
# Retain environment rendering and robot assets, drop unrelated slope/ball demo objects.
for mesh in scene.findall('asset/mesh'):
    mesh.set('file',str((SRC/'demo'/mesh.get('file')).resolve()))
for inc in scene.findall('include'):scene.remove(inc)
for world in scene.findall('worldbody'):
    for body in list(world.findall('body')):world.remove(body)
bodyroot=E.parse(SRC/'agilex_piper/piper_body.xml').getroot()
for child in bodyroot:
    if child.tag=='option':
        scene.find('option').attrib.update(child.attrib)
    else:scene.append(copy.deepcopy(child))
asset=scene.find('asset');finger=scene.find(f".//body[@name='{mount['parent_link']}']")
assert finger is not None
# 完整的 PIPER+SPAD URDF 是唯一安装源；从其中读取 SPAD 的 link 和固定关节。
configured_robot_path=Path(installation['robot_urdf'])
configured_robot_path=configured_robot_path if configured_robot_path.is_absolute() else ROOT/configured_robot_path
configured_robot=E.parse(configured_robot_path).getroot()
configured_joint=configured_robot.find("joint[@name='spad_body_fixed']")
if configured_joint is None or configured_joint.find('origin') is None:
    raise ValueError('Configured robot URDF must define spad_body_fixed/origin')
configured_parent=configured_joint.find('parent').get('link')
if configured_parent!=mount['parent_link']:
    raise ValueError('URDF parent and MuJoCo mount parent differ: '+configured_parent+' vs '+mount['parent_link'])
configured_origin=configured_joint.find('origin')
configured_xyz=numbers(configured_origin.get('xyz','0 0 0'))
configured_rpy=numbers(configured_origin.get('rpy','0 0 0'))
spad=E.SubElement(finger,'body',name='spad_body',pos=fmt(configured_xyz),euler=fmt(configured_rpy))

def add_urdf_link(link, body_name, body, mesh_root):
    """把完整 URDF 中一个 SPAD link 的惯量、视觉网格和碰撞盒复制到 MuJoCo。"""
    inert=link.find('inertial')
    if inert is not None:
        tensor=inert.find('inertia'); io=inert.find('origin')
        attrs={'pos':io.get('xyz','0 0 0') if io is not None else '0 0 0',
               'mass':inert.find('mass').get('value')}
        attrs['diaginertia']=fmt([float(tensor.get(k)) for k in ('ixx','iyy','izz')])
        E.SubElement(body,'inertial',**attrs)
    for idx,visual in enumerate(link.findall('visual')):
        mesh=visual.find('geometry/mesh')
        if mesh is None: continue
        filename=mesh.get('filename','')
        if filename.startswith('package://'):
            raise ValueError('SPAD mesh must be a local path: '+filename)
        mesh_path=(mesh_root/filename).resolve()
        if not mesh_path.is_file(): raise FileNotFoundError('Missing SPAD mesh: '+str(mesh_path))
        mesh_name=body_name+'_mesh_'+str(idx)
        mesh_attrs={'name':mesh_name,'file':str(mesh_path)}
        if mesh.get('scale'): mesh_attrs['scale']=mesh.get('scale')
        E.SubElement(asset,'mesh',**mesh_attrs)
        vo=visual.find('origin'); geom_attrs={'name':body_name+'_visual_'+str(idx),'type':'mesh','mesh':mesh_name,
            'rgba':'.93 .94 .92 1','contype':'0','conaffinity':'0','density':'0','group':'2'}
        if vo is not None:
            geom_attrs['pos']=vo.get('xyz','0 0 0'); geom_attrs['euler']=vo.get('rpy','0 0 0')
        E.SubElement(body,'geom',**geom_attrs)
    for idx,col in enumerate(link.findall('collision')):
        box=col.find('geometry/box')
        if box is None: continue
        co=col.find('origin'); geom_attrs={'name':body_name+'_collision_'+str(idx),'type':'box',
            'size':fmt([v/2 for v in numbers(box.get('size'))]),'rgba':'.9 .7 .2 .25','group':'3','contype':'1','conaffinity':'1','density':'0'}
        if co is not None:
            geom_attrs['pos']=co.get('xyz','0 0 0'); geom_attrs['euler']=co.get('rpy','0 0 0')
        E.SubElement(body,'geom',**geom_attrs)

spad_link=configured_robot.find("link[@name='spad_body']")
jaw_link=configured_robot.find("link[@name='spad_upper_jaw']")
if spad_link is None or jaw_link is None: raise ValueError('Configured URDF missing SPAD links')
add_urdf_link(spad_link,'spad_body',spad,configured_robot_path.parent)
jaw_joint=configured_robot.find("joint[@name='spad_upper_jaw_fixed']")
if jaw_joint is None or jaw_joint.find('origin') is None: raise ValueError('Configured URDF missing spad_upper_jaw_fixed')
jo=jaw_joint.find('origin')
jaw=E.SubElement(spad,'body',name='spad_upper_jaw',pos=jo.get('xyz','0 0 0'),euler=jo.get('rpy','0 0 0'))
add_urdf_link(jaw_link,'spad_upper_jaw',jaw,configured_robot_path.parent)
tip_joint=configured_robot.find("joint[@name='spad_measurement_tip_fixed']")
if tip_joint is None or tip_joint.find('origin') is None: raise ValueError('Configured URDF missing measurement tip joint')
tip=tip_joint.find('origin')
tip_xyz=tip.get('xyz','0 0 0'); tip_rpy=tip.get('rpy','0 0 0')
E.SubElement(spad,'body',name='spad_measurement_tip',pos=tip_xyz,euler=tip_rpy)
E.SubElement(spad,'site',name='spad_measurement_site',pos=tip_xyz,size='.003',rgba='1 0 0 1')
# 资产 URDF 是真机和仿真的共同安装变换来源。若其中存在 SPAD 固定关节，
# 直接把它的 link7/link8 相对位姿写入 MuJoCo 场景，避免另一套自动贴合
# 结果覆盖手动校准的 URDF。
attachment_report={'source':'configured_robot_urdf','robot_urdf':str(configured_robot_path.resolve()),
                   'parent_link':configured_parent,'spad_attachment_local_m':configured_xyz,
                   'rotation_rpy_rad':configured_rpy,'alignment_error_m':0.0}
mount['position_m']=configured_xyz
(OUT/'attachment.json').write_text(json.dumps(attachment_report,indent=2)+'\n')
E.SubElement(spad,'site',name='spad_mount_point',pos='0 0 0',size='.002',rgba='0 1 0 1')
# Attached rigid mount pair only; other arm/environment contacts remain enabled.
contact=scene.find('contact')
E.SubElement(contact,'exclude',body1=mount['parent_link'],body2='spad_body')
# Fixed preview instrument may intentionally touch either finger.  Which finger
# carries the SPAD is selected by the shared installation configuration.
for finger in ('link7', 'link8'):
    for part in ('spad_body','spad_upper_jaw'):
        E.SubElement(contact,'exclude',body1=finger,body2=part)
# ROS position_pid drives qfrc_applied. Native position actuators must not
# pull the same fingers toward stale/default ctrl values at the same time.
for actuator in scene.findall('actuator/position'):
    if actuator.get('joint') in ('joint7','joint8'):
        actuator.set('kp','0');actuator.set('kv','0')
save(scene,OUT/'scene.xml')
# 机器人 URDF 的唯一来源是统一安装配置选中的资产文件；不再从 MuJoCo XML
# 重新拼装一份可能与真机不同的关节/固定安装关系。
robot_path=Path(installation['robot_urdf'])
robot_path=robot_path if robot_path.is_absolute() else ROOT/robot_path
if not robot_path.is_file():raise FileNotFoundError('Missing configured robot URDF: '+str(robot_path))
robot=E.parse(robot_path).getroot()
if robot.tag!='robot':raise ValueError('Configured robot URDF root must be <robot>: '+str(robot_path))
required_links={'base_link','link6','link7','link8','spad_body','spad_measurement_tip'}
links={link.get('name') for link in robot.findall('link')}
missing=required_links-links
if missing:raise ValueError('Configured robot URDF missing links: '+str(sorted(missing)))
# Retain the existing native simulation hardware interfaces/PID configuration.
import xacro
from ament_index_python.packages import get_package_share_directory
upstream=Path(get_package_share_directory('agilex_piper_mujoco'))/'urdf/agilex_piper.mj.urdf.xacro'
expanded=E.fromstring(xacro.process_file(str(upstream)).toxml())
control=copy.deepcopy(expanded.find('ros2_control'))
old_control=robot.find('ros2_control')
if old_control is not None:robot.remove(old_control)
for name,value in mount.get('initial_joint_positions',{}).items():
    param=control.find(f"joint[@name='{name}']/state_interface[@name='position']/param[@name='initial_value']")
    if param is None:raise ValueError('Missing initial state for '+name)
    param.text=str(value)
robot.append(control)
save(robot,OUT/'robot.urdf')
semantic=E.Element('robot',name='piper');group=E.SubElement(semantic,'group',name='arm');E.SubElement(group,'chain',base_link='base_link',tip_link='link6')
# Keep six arm DOFs; the instrument tip moves with joint7 and is not a fixed flange offset.
for j in robot.findall('joint'):
    E.SubElement(semantic,'disable_collisions',link1=j.find('parent').get('link'),link2=j.find('child').get('link'),reason='Adjacent')
E.SubElement(semantic,'disable_collisions',link1='link7',link2='link8',reason='Gripper contact')
# Intentional finger/instrument contact while pressing the SPAD head.
for finger in ('link7', 'link8'):
    E.SubElement(semantic,'disable_collisions',link1=finger,link2='spad_upper_jaw',reason='Intentional SPAD pressing contact')
    E.SubElement(semantic,'disable_collisions',link1=finger,link2='spad_body',reason='Intentional SPAD pressing contact')
save(semantic,OUT/'robot.srdf')
(OUT/'manifest.json').write_text(json.dumps({'mount':mount,'source_models':str(SRC),'robot_urdf':str(configured_robot_path.resolve()),'jaw_actuated':False,'arm_tip':'link6','measurement_tip':'spad_measurement_tip','note':'PIPER and SPAD geometry, inertial data, collision shapes, and installation are read from the selected complete URDF.'},indent=2)+'\n')
print(OUT)
