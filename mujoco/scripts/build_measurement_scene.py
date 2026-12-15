"""生成测量场景。

输入是 SPAD 基础场景和植物转换结果，输出是独立的 ``models/measurement``。
这样不会覆盖可复用的基础模型，也方便用不同植物位置、旋转和相机标定重复生成。
"""
import json,sys,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from measurement_config import config_args,DEFAULT,plant_rotation
config_path,cfg=config_args()
ROOT=Path(__file__).resolve().parents[2]
variant=cfg['installation_variant']
out=ROOT/'mujoco/models/measurement'/variant;out.mkdir(parents=True,exist_ok=True)
base_model=ROOT/'mujoco/models/spad'/variant
scene=E.parse(base_model/'scene.xml').getroot();asset=scene.find('asset');plant=ROOT/'mujoco/models/plant'
if not (plant/'plant.obj').exists():raise RuntimeError('Run convert_plant.py in perception environment first')
if json.loads((plant/'manifest.json').read_text())['scale']!=cfg['plant']['scale']:raise RuntimeError('Plant scale changed; run prepare_measurement.sh with the same --config')
manifest=json.loads((plant/'manifest.json').read_text())
source=Path(cfg['plant']['source']);source=source if source.is_absolute() else ROOT/source
if manifest['source']!=str(source.resolve()):raise RuntimeError('Plant source changed; rerun prepare_measurement.sh')
plant_q=plant_rotation(cfg).as_quat()
world=scene.find('worldbody');body=E.SubElement(world,'body',name='plant',pos=' '.join(map(str,cfg['plant']['position_m'])),quat=' '.join(map(str,plant_q[[3,0,1,2]])))
for idx,part in enumerate(manifest['parts']):
 name=f'plant_{idx}'
 E.SubElement(asset,'mesh',name=name,file=str(plant/part['mesh']))
 E.SubElement(asset,'texture',name=name,type='2d',file=str(plant/part['texture']))
 E.SubElement(asset,'material',name=name,texture=name,texuniform='false',rgba='1 1 1 1',specular='0',shininess='0')
 E.SubElement(body,'geom',name=name,type='mesh',mesh=name,material=name,contype='0',conaffinity='0',group='2')
c=cfg['camera'];eye=np.array(c['position_m'])
if 'quaternion_wxyz' in c:q=np.array(c['quaternion_wxyz'])[[1,2,3,0]]
else:
 forward=np.array(c['look_at_m'])-eye;forward/=np.linalg.norm(forward)
 right=np.cross(forward,[0,0,1]);right/=np.linalg.norm(right);up=np.cross(right,forward)
 q=Rotation.from_matrix(np.column_stack([right,up,-forward])).as_quat()
E.SubElement(world,'camera',name='rgbd',pos=' '.join(map(str,eye)),quat=' '.join(map(str,q[[3,0,1,2]])),fovy=str(c['fovy_deg']))
# Fixed near/far improves depth precision independent of plant/robot extent.
mapel=scene.find('visual/map')
if mapel is None:mapel=E.SubElement(scene.find('visual'),'map')
mapel.set('znear','0.01');mapel.set('zfar','10')
E.indent(scene);E.ElementTree(scene).write(out/'scene.xml',encoding='utf-8',xml_declaration=True)
for name in ['robot.urdf','robot.srdf']:(out/name).write_text((base_model/name).read_text())
print(out)

import hashlib
mount_config=Path(cfg['mujoco_mount_config']);mount_config=mount_config if mount_config.is_absolute() else ROOT/mount_config
# 不把整个 robot_installation.json 纳入哈希：切换 active_variant 只应选择
# 已生成的 left/right 目录，不应让另一套模型失效。选中的 URDF、挂载配置
# 和场景文件本身已经分别参与哈希。
robot_source=Path(cfg['robot_urdf']); robot_source=robot_source if robot_source.is_absolute() else ROOT/robot_source
inputs=[DEFAULT,config_path,mount_config,robot_source,ROOT/'mujoco/models/plant/plant.obj',ROOT/'mujoco/models/plant/manifest.json',base_model/'robot.urdf',base_model/'scene.xml',base_model/'robot.srdf']
inputs.extend(plant/part[key] for part in manifest['parts'] for key in ['mesh','texture'])
inputs.extend(Path(p) for p in manifest['source_hashes'])
if cfg['camera'].get('calibration_file'):inputs.append(Path(cfg['camera']['calibration_file']))
(out/'build_manifest.json').write_text(json.dumps({str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs},indent=2)+'\n')

(out/'resolved_config.json').write_text(json.dumps(cfg,indent=2)+'\n')
