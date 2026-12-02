#!/usr/bin/env python3
"""Build separate native MuJoCo + consistent URDF models; never edit originals."""
from pathlib import Path
import copy,json,math,os,xml.etree.ElementTree as E
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
WS=Path(os.environ.get('PIPER_SPAD_MUJOCO_WS',ROOT.parent/'agilex_arm/agilex_ws'))
SRC=WS/'src/agilex_piper_mujoco/models'
OUT=ROOT/'mujoco/models/spad';OUT.mkdir(parents=True,exist_ok=True)
SPAD=ROOT.parent/'widowx_codex/assets/spad_real'
def numbers(s):return list(map(float,s.split()))
def fmt(xs):return ' '.join(format(float(x),'.12g') for x in xs)
def rpy(el):
    if 'quat' in el.attrib:
        w,x,y,z=numbers(el.get('quat'));return Rotation.from_quat([x,y,z,w]).as_euler('xyz')
    return numbers(el.get('euler','0 0 0'))
def origin(dst,el):E.SubElement(dst,'origin',xyz=el.get('pos','0 0 0'),rpy=fmt(rpy(el)))
def save(root,path):E.indent(root);E.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
mount=json.loads((ROOT/'mujoco/config/spad_mount.json').read_text())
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
instrument=E.parse(SPAD/'yl01_thin.urdf').getroot()
scale=float(mount.get('scale',1.0))
if not math.isfinite(scale) or scale<=0:raise ValueError('Invalid SPAD scale')
def scaled(value):return fmt([v*scale for v in numbers(value)])
mount_quat=Rotation.from_euler('xyz',mount['rotation_rpy_rad']).as_quat()
spad=E.SubElement(finger,'body',name='spad_body',pos=fmt(mount['position_m']),quat=fmt(mount_quat[[3,0,1,2]]))
for old,name in [('yl01_body','spad_body'),('upper_jaw','spad_upper_jaw')]:
    link=instrument.find(f"link[@name='{old}']")
    if old=='yl01_body':body=spad
    else:
        hinge=instrument.find("joint[@name='jaw_hinge']/origin")
        body=E.SubElement(spad,'body',name=name,pos=scaled(hinge.get('xyz')),euler=hinge.get('rpy'))
    inert=link.find('inertial');tensor=inert.find('inertia')
    E.SubElement(body,'inertial',pos=scaled(inert.find('origin').get('xyz')),mass=inert.find('mass').get('value'),diaginertia=fmt([float(tensor.get(k))*scale**2 for k in ['ixx','iyy','izz']]))
    mesh=link.find('visual/geometry/mesh')
    E.SubElement(asset,'mesh',name=name+'_mesh',file=str(SPAD/mesh.get('filename')),scale=scaled(mesh.get('scale')))
    E.SubElement(body,'geom',name=name+'_visual',type='mesh',mesh=name+'_mesh',rgba='.93 .94 .92 1',contype='0',conaffinity='0',density='0',group='2')
    col=link.find('collision');size=numbers(col.find('geometry/box').get('size'))
    E.SubElement(body,'geom',name=name+'_collision',type='box',size=fmt([v*scale/2 for v in size]),pos=scaled(col.find('origin').get('xyz')),rgba='.9 .7 .2 .25',group='3',contype='1',conaffinity='1',density='0')
tip=instrument.find("joint[@name='measurement_tip_fixed']/origin")
E.SubElement(spad,'body',name='spad_measurement_tip',pos=scaled(tip.get('xyz')))
E.SubElement(spad,'site',name='spad_measurement_site',pos=scaled(tip.get('xyz')),size=str(.003*scale),rgba='1 0 0 1')
if mount.get('attachment',{}).get('mode')=='world_positive_y_surface':
    from mount_geometry import solve_mount
    position,attachment_report=solve_mount(scene,mount)
    spad.set('pos',fmt(position))
    mount['position_m']=position
    (OUT/'attachment.json').write_text(json.dumps(attachment_report,indent=2)+'\n')
    E.SubElement(spad,'site',name='spad_mount_point',pos=fmt(attachment_report['spad_attachment_local_m']),size='.002',rgba='0 1 0 1')
# Attached rigid mount pair only; other arm/environment contacts remain enabled.
contact=scene.find('contact')
E.SubElement(contact,'exclude',body1=mount['parent_link'],body2='spad_body')
# Fixed preview instrument must not trap the pressing finger during release.
for part in ('spad_body','spad_upper_jaw'):
    E.SubElement(contact,'exclude',body1='link7',body2=part)
# ROS position_pid drives qfrc_applied. Native position actuators must not
# pull the same fingers toward stale/default ctrl values at the same time.
for actuator in scene.findall('actuator/position'):
    if actuator.get('joint') in ('joint7','joint8'):
        actuator.set('kp','0');actuator.set('kv','0')
save(scene,OUT/'scene.xml')
# Use the native joint transforms/axes rather than a different vendor URDF convention.
robot=E.Element('robot',name='piper');assets={m.get('name',Path(m.get('file')).stem):m for m in asset.findall('mesh')}
materials={m.get('name'):m.get('rgba','0.6 0.6 0.6 1') for m in asset.findall('material')}
def walk(body,parent=None):
    name=body.get('name');link=E.SubElement(robot,'link',name=name)
    if parent is not None:
        mj=body.find('joint');typ='fixed' if mj is None else ('prismatic' if mj.get('class')=='finger' or mj.get('type')=='slide' else 'revolute')
        joint=E.SubElement(robot,'joint',name=mj.get('name') if mj is not None else name+'_fixed',type=typ)
        E.SubElement(joint,'parent',link=parent);E.SubElement(joint,'child',link=name);origin(joint,body)
        if mj is not None:
            E.SubElement(joint,'axis',xyz=mj.get('axis','0 0 1'));lo,hi=numbers(mj.get('range'))
            E.SubElement(joint,'limit',lower=str(lo),upper=str(hi),effort='100',velocity='0.5' if typ=='revolute' else '0.05')
    inert=body.find('inertial')
    if inert is not None:
        i=E.SubElement(link,'inertial');origin(i,inert);E.SubElement(i,'mass',value=inert.get('mass'))
        a,b,c=numbers(inert.get('diaginertia'));E.SubElement(i,'inertia',ixx=str(a),iyy=str(b),izz=str(c),ixy='0',ixz='0',iyz='0')
    for n,g in enumerate(body.findall('geom')):
        visual=g.get('class')=='visual' or g.get('contype')=='0'
        el=E.SubElement(link,'visual' if visual else 'collision',name=name+'_'+str(n));origin(el,g);geo=E.SubElement(el,'geometry')
        if 'mesh' in g.attrib:
            m=assets[g.get('mesh')];E.SubElement(geo,'mesh',filename=Path(m.get('file')).as_uri(),scale=m.get('scale','1 1 1'))
        elif g.get('type')=='box':E.SubElement(geo,'box',size=fmt([v*2 for v in numbers(g.get('size'))]))
        else:raise ValueError('Unsupported geometry '+str(g.attrib))
        if visual:
            mat=E.SubElement(el,'material',name=name+'_material_'+str(n));E.SubElement(mat,'color',rgba=g.get('rgba',materials.get(g.get('material'),'0.6 0.6 0.6 1')))
    for sub in body.findall('body'):walk(sub,name)
walk(scene.find(".//body[@name='base_link']"))
# Retain the existing native simulation hardware interfaces/PID configuration.
import xacro
from ament_index_python.packages import get_package_share_directory
upstream=Path(get_package_share_directory('agilex_piper_mujoco'))/'urdf/agilex_piper.mj.urdf.xacro'
expanded=E.fromstring(xacro.process_file(str(upstream)).toxml())
control=copy.deepcopy(expanded.find('ros2_control'))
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
E.SubElement(semantic,'disable_collisions',link1='link7',link2='spad_upper_jaw',reason='Intentional SPAD pressing contact')
E.SubElement(semantic,'disable_collisions',link1='link7',link2='spad_body',reason='Intentional SPAD pressing contact')
save(semantic,OUT/'robot.srdf')
(OUT/'manifest.json').write_text(json.dumps({'mount':mount,'source_models':str(SRC),'spad_source':str(SPAD),'jaw_actuated':False,'arm_tip':'link6','measurement_tip':'spad_measurement_tip','note':'Arm collision meshes approximate native fitted collision shapes. Instrument collision boxes shared exactly; mass/inertia copied from source approximation.'},indent=2)+'\n')
print(OUT)
