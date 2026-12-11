"""生成独立装配 URDF；只读取源模型，复制网格，不修改原项目。"""
from pathlib import Path
import copy
import hashlib
import json
import shutil
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent

def main():
    cfg = json.loads((ROOT/'mount.json').read_text())
    arm_path = Path(cfg['robot_urdf'])
    tool_path = Path(cfg['spad_urdf'])
    arm = ET.parse(arm_path).getroot()
    tool = ET.parse(tool_path).getroot()
    hashes = {}
    def record(path):
        hashes[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    record(arm_path); record(tool_path)
    # 复制两个模型的网格，输出文件不再依赖下载目录或原项目的网格路径。
    for tree, source, folder in [(arm, arm_path, 'robot'), (tool, tool_path, 'spad')]:
        for mesh in tree.findall('.//mesh'):
            original = (source.parent/mesh.get('filename')).resolve()
            dest = ROOT/'meshes'/folder/original.name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(original, dest); record(original)
            mesh.set('filename', str(dest.relative_to(ROOT)))
    # 只修正 SPAD 厚度轴 Z；保留 170 mm 长度和原宽度。
    # 同步缩放网格、铰链/测量点、碰撞盒、质心；不能只缩视觉外壳。
    scale = float(cfg['spad_thickness_scale'])
    if not 0 < scale <= 1: raise ValueError('Thickness scale must be in (0, 1]')
    S = np.diag([1., 1., scale])
    for e in tool.findall('.//origin'):
        xyz = np.fromstring(e.get('xyz','0 0 0'),sep=' ')
        e.set('xyz',' '.join(map(str,S@xyz)))
    for e in tool.findall('.//mesh'):
        e.set('scale',' '.join(map(str,S@np.fromstring(e.get('scale','1 1 1'),sep=' '))))
    for e in tool.findall('.//box'):
        e.set('size',' '.join(map(str,S@np.fromstring(e.get('size'),sep=' '))))
    # 保留原估计质量，以固定质量的仿射压缩更新惯性张量；仍非实测动力学。
    for e in tool.findall('.//inertia'):
        I=np.array([[float(e.get('ixx')),float(e.get('ixy')),float(e.get('ixz'))],
                    [float(e.get('ixy')),float(e.get('iyy')),float(e.get('iyz'))],
                    [float(e.get('ixz')),float(e.get('iyz')),float(e.get('izz'))]])
        C=S@(.5*np.trace(I)*np.eye(3)-I)@S.T
        J=np.trace(C)*np.eye(3)-C
        for key,i,j in [('ixx',0,0),('iyy',1,1),('izz',2,2),('ixy',0,1),('ixz',0,2),('iyz',1,2)]:
            e.set(key,str(J[i,j]))
    ET.indent(tool)
    ET.ElementTree(tool).write(ROOT/'yl01_thin.urdf',encoding='utf-8',xml_declaration=True)
    # 给 SPAD 名称加前缀，避免与机械臂同名 link/material/joint 冲突。
    for element in tool.iter():
        if 'name' in element.attrib: element.set('name', 'spad_'+element.get('name'))
        if 'link' in element.attrib: element.set('link', 'spad_'+element.get('link'))
    for child in tool: arm.append(copy.deepcopy(child))
    arm.set('name', 'wx250s_yl01_cross_mount_preview')
    rotation = np.array(cfg['spad_axes_in_gripper']).T
    assert np.allclose(rotation.T@rotation, np.eye(3)) and np.linalg.det(rotation)>0
    # 将下夹口的安装参考点定位到固定指内侧；三轴列向量定义十字交叉方向。
    anchor = S@np.array(cfg['lower_jaw_anchor_spad_m'])
    destination = np.array(cfg['anchor_in_gripper_m'])
    offset = destination-rotation@anchor
    joint = ET.SubElement(arm, 'joint', name='spad_cross_mount', type='fixed')
    ET.SubElement(joint, 'parent', link='wx250s_right_finger_link')
    ET.SubElement(joint, 'child', link='spad_yl01_body')
    ET.SubElement(joint, 'origin', xyz=' '.join(map(str,offset)),
                  rpy=' '.join(map(str,Rotation.from_matrix(rotation).as_euler('xyz'))))
    ET.indent(arm)
    ET.ElementTree(arm).write(ROOT/'wx250s_with_spad.urdf',encoding='utf-8',xml_declaration=True)
    # 验证原关节结构和质量参数没有因装配被改动。
    original = ET.parse(arm_path).getroot()
    ET.indent(original)
    for joint in original.findall('joint'):
        output = arm.find(f"joint[@name='{joint.get('name')}']")
        assert ET.tostring(joint).strip() == ET.tostring(output).strip()
    for path, sha in hashes.items():
        assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==sha
    (ROOT/'source_hashes.json').write_text(json.dumps(hashes,indent=2))
    print('Generated', ROOT/'wx250s_with_spad.urdf')

if __name__ == '__main__': main()
