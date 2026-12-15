"""Native-render check: known frontoparallel plane has 0.1m optical depth."""
from pathlib import Path
import tempfile,subprocess,json,xml.etree.ElementTree as E
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
installation=json.loads((ROOT/'config/robot_installation.json').read_text())
MODEL=ROOT/'mujoco/models/measurement'/installation.get('active_variant','left')
with tempfile.TemporaryDirectory() as folder:
 out=Path(folder);scene=E.parse(MODEL/'scene.xml');camera=scene.find('.//camera[@name="rgbd"]');q=np.fromstring(camera.get('quat'),sep=' ');R=Rotation.from_quat(q[[1,2,3,0]]).as_matrix();eye=np.fromstring(camera.get('pos'),sep=' ');point=eye-R[:,2]*.1
 # Isolate the calibration plane from plant occluders; this checks the camera, not scene visibility.
 for body in list(scene.find('worldbody').findall('body')):
  if body.get('name') in ('plant','tomato'):scene.find('worldbody').remove(body)
 E.SubElement(scene.find('worldbody'),'geom',name='depth_calibration_plane',type='plane',size='1 1 .001',pos=' '.join(map(str,point)),quat=camera.get('quat'),rgba='.4 .4 .4 1',contype='0',conaffinity='0',group='2')
 scene.write(out/'scene.xml')
 result=subprocess.run([str(ROOT/'mujoco/build/render_video'),str(out/'scene.xml'),'640','480','capture',str(out),'0','0','0','0'],input='0 0 0 0 0 0 .035 -.035\n',text=True,capture_output=True,timeout=60)
 if result.returncode:raise RuntimeError(result.stderr)
 depth=np.fromfile(out/'depth.raw','<f4').reshape(480,640);meta=json.loads((out/'native_camera.json').read_text());K=np.array(meta['K']);T=np.array(meta['T_robot_base_camera_optical']);error=float(np.max(np.abs(depth-.1)));assert error<1e-5,error
 assert np.allclose(T[:3,3],eye);assert np.allclose(T[:3,:3],R@np.diag([1,-1,-1]));assert np.isclose(K[1,1],480/(2*np.tan(np.deg2rad(float(camera.get('fovy')))/2)))
 for x,y in [(0,0),(639,479),(320,240)]:
  p=np.linalg.solve(K,np.array([x,y,1]))*depth[y,x];world=T[:3,:3]@p+T[:3,3];assert abs((world-point)@R[:,2])<1e-5
 report={'state':'PASS','maximum_depth_error_m':error,'checks':['optical_z_depth','intrinsics_from_fovy','optical_to_base_extrinsics','pixel_backprojection_on_known_plane']};(ROOT/'reports/mujoco_rgbd_test.json').write_text(json.dumps(report,indent=2)+'\n');print(report)
