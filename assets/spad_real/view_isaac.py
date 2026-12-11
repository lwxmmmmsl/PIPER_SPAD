"""独立 Isaac Lab 装配预览，不连接机器人、不加载原检测/控制流程。

两只夹口独立定位；这是装配展示，未模拟活动指推动 SPAD 的接触传动。
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parent

def main():
    from isaaclab.app import AppLauncher
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--finger',type=float,default=json.loads((ROOT/'mount.json').read_text())['preview_finger_m'])
    p.add_argument('--jaw',type=float,default=json.loads((ROOT/'mount.json').read_text())['preview_spad_jaw_rad'])
    p.add_argument('--steps',type=int,default=0)
    AppLauncher.add_app_launcher_args(p);a=p.parse_args()
    if not .015<=a.finger<=.03699 or not 0<=a.jaw<=.45:p.error('Angle exceeds source URDF limits')
    app=AppLauncher(a).app
    try:
        import isaaclab.sim as sim
        from isaaclab.assets import Articulation,ArticulationCfg
        from isaaclab.actuators import ImplicitActuatorCfg
        from isaaclab.sim.converters import UrdfConverter,UrdfConverterCfg
        tree=ET.parse(ROOT/'wx250s_with_spad.urdf')
        for mesh in tree.findall('.//mesh'):mesh.set('filename',str(ROOT/mesh.get('filename')))
        out=ROOT/'artifacts';out.mkdir(exist_ok=True)
        source=out/'assembly.import.urdf';tree.write(source,encoding='utf-8',xml_declaration=True)
        converter=UrdfConverter(UrdfConverterCfg(asset_path=str(source),usd_dir=str(out/'usd'),usd_file_name='assembly.usd',fix_base=True,merge_fixed_joints=False,self_collision=False,
            joint_drive=UrdfConverterCfg.JointDriveCfg(gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.,damping=0.))))
        context=sim.SimulationContext(sim.SimulationCfg(dt=1/120,device=a.device))
        q=dict(waist=0.,shoulder=-.7,elbow=.8,forearm_roll=0.,wrist_angle=-.1,wrist_rotate=1.5707963267948966,gripper=0.,left_finger=a.finger,right_finger=-a.finger,spad_jaw_hinge=a.jaw)
        # 关闭重力用于几何预览，避免估计的 SPAD 质量影响姿态。不能用于负载验收。
        robot=Articulation(ArticulationCfg(prim_path='/World/Assembly',spawn=sim.UsdFileCfg(usd_path=converter.usd_path,rigid_props=sim.RigidBodyPropertiesCfg(disable_gravity=True)),
            init_state=ArticulationCfg.InitialStateCfg(joint_pos=q),
            actuators={'preview':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=200.,damping=20.)}))
        light=sim.DomeLightCfg(intensity=1800.);light.func('/World/Light',light)
        context.reset();robot.update(1/120)
        context.set_camera_view(eye=[.55,-.45,.4],target=[.22,0,.12])
        desired=robot.data.joint_pos.clone()
        print('ASSEMBLY_READY: independent jaw positioning, no contact actuation',flush=True)
        count=0
        while app.is_running() and (not a.steps or count<a.steps):
            robot.set_joint_position_target(desired);robot.write_data_to_sim();context.step();robot.update(1/120);count+=1
    finally:app.close(skip_cleanup=True)

if __name__=='__main__':main()
