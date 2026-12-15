"""MuJoCo RGB-D 采集辅助函数。

相机输出保存为本次运行目录中的图像、深度、内参和关节快照，后续 perception
程序只读取这些文件，不直接依赖 MuJoCo Python 对象。
"""
from pathlib import Path
import json,subprocess,time
import numpy as np
from PIL import Image
ROOT=Path(__file__).resolve().parents[2]
def capture(directory,joints,stamp_ns,spin,scene='measurement',camera_config=None):
 directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
 if scene in ('measurement','spad'):
  installation=json.loads((ROOT/'config/robot_installation.json').read_text())
  scene=f"{scene}/{installation.get('active_variant','left')}"
 cfg=camera_config if camera_config is not None else json.loads((ROOT/'mujoco/models'/scene/'resolved_config.json').read_text())['camera'];w,h=cfg['width'],cfg['height']
 with (directory/'render.log').open('w') as log:
  proc=subprocess.Popen([str(ROOT/'mujoco/build/render_video'),str(ROOT/'mujoco/models'/scene/'scene.xml'),str(w),str(h),'capture',str(directory),'0','0','0','0'],stdin=subprocess.PIPE,stdout=log,stderr=log)
  proc.stdin.write((' '.join(map(str,joints))+'\n').encode());proc.stdin.close();deadline=time.monotonic()+60
  while proc.poll() is None:
   spin()
   if time.monotonic()>deadline:proc.kill();proc.wait();raise TimeoutError('Camera rendering timeout')
  if proc.returncode:raise RuntimeError('RGB-D rendering failed; see render.log')
 rgb=np.fromfile(directory/'rgb.raw',np.uint8).reshape(h,w,3);depth=np.fromfile(directory/'depth.raw','<f4').reshape(h,w)
 Image.fromarray(rgb).save(directory/'rgb.png');np.save(directory/'depth_m.npy',depth)
 meta=json.loads((directory/'native_camera.json').read_text());meta.update(width=w,height=h,simulation_time_s=stamp_ns/1e9,source_joint_stamp_ns=stamp_ns,joint_positions=joints,depth_convention='optical_z_m',frame='camera_optical',base_frame='base_link',source='MuJoCo fixed rgbd camera, rendered at actual ROS joint snapshot')
 (directory/'camera.json').write_text(json.dumps(meta,indent=2)+'\n')
 for name in ['rgb.raw','depth.raw']:(directory/name).unlink()
 return meta,depth
