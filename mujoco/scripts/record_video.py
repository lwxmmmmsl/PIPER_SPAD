#!/usr/bin/env python3
"""Record actual /joint_states as headless MuJoCo MP4; no robot commands."""
import argparse,json,math,os,shutil,subprocess,time
from datetime import datetime
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
ROOT=Path(__file__).resolve().parents[2]
def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--output',type=Path,default=ROOT/'runs/videos'/('spad_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.mp4'));p.add_argument('--duration',type=float,default=15)
 p.add_argument('--stop-file',type=Path,help='Finish MP4 cleanly when this file appears')
 p.add_argument('--fps',type=int,default=15);p.add_argument('--width',type=int,default=960);p.add_argument('--height',type=int,default=720)
 p.add_argument('--azimuth',type=float,default=135);p.add_argument('--elevation',type=float,default=-25);p.add_argument('--distance',type=float,default=.85)
 p.add_argument('--lookat',type=float,nargs=3,default=[.12,0,.22]);args=p.parse_args()
 if not 0<args.duration<=600 or not 1<=args.fps<=60 or any(v<64 or v>1920 or v%2 for v in (args.width,args.height)) or args.distance<=0:p.error('Invalid duration, frame rate, resolution or distance')
 out=args.output.resolve();out.parent.mkdir(parents=True,exist_ok=True)
 if out.exists():p.error('Output exists; choose a new --output (never overwrite videos)')
 binary=ROOT/'mujoco/build/render_video';source=ROOT/'mujoco/scripts/render_video.cc'
 native=Path(os.environ.get('PIPER_SPAD_MUJOCO_EXEC',ROOT.parent/'agilex_arm/agilex_arm_mujoco/simulate/build/agilex_mujoco')).resolve().parent.parent/'mujoco'
 if not binary.exists() or binary.stat().st_mtime<source.stat().st_mtime:
  binary.parent.mkdir(parents=True,exist_ok=True)
  library=next((native/'lib').glob('libmujoco.so.*'))
  subprocess.run(['g++','-std=c++17','-O2',str(source),'-I'+str(native/'include'),str(library),'-Wl,-rpath,'+str(native/'lib'),'-lEGL','-o',str(binary)],check=True)
 if not shutil.which('ffmpeg'):raise RuntimeError('ffmpeg is required')
 report={'state':'FAIL','source':'live ROS /joint_states','physics':'rendered from received states; no independent stepping','output':str(out),'fps':args.fps,'samples':[]}
 rclpy.init();node=rclpy.create_node('spad_video_recorder');latest=None;received=0.;stamp=-1
 def feedback(msg):
  nonlocal latest,received,stamp
  values=dict(zip(msg.name,msg.position));names=[f'joint{i}' for i in range(1,9)]
  newstamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
  if len(msg.name)!=len(msg.position) or len(values)!=len(msg.name) or newstamp<=stamp:return
  if not all(n in values and math.isfinite(values[n]) for n in names):return
  latest=[values[n] for n in names];received=time.monotonic();stamp=newstamp
 node.create_subscription(JointState,'/joint_states',feedback,qos_profile_sensor_data)
 renderer=encoder=None;log=None
 try:
  deadline=time.monotonic()+15
  while latest is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
  if latest is None:raise RuntimeError('No live MuJoCo joint feedback; start start_spad.sh in same ROS domain first')
  log=out.with_suffix('.render.log').open('wb')
  scene_name=os.environ.get('PIPER_SPAD_SCENE','spad')
  if scene_name in ('measurement','spad'):
   installation=json.loads((ROOT/'config/robot_installation.json').read_text())
   scene_name=f"{scene_name}/{installation.get('active_variant','left')}"
  renderer=subprocess.Popen([str(binary),str(ROOT/'mujoco/models'/scene_name/'scene.xml'),str(args.width),str(args.height),str(args.azimuth),str(args.elevation),str(args.distance),*map(str,args.lookat)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log)
  encoder=subprocess.Popen(['ffmpeg','-nostdin','-hide_banner','-loglevel','error','-n','-f','rawvideo','-pixel_format','rgb24','-video_size',f'{args.width}x{args.height}','-framerate',str(args.fps),'-i','pipe:0','-an','-c:v','libx264','-preset','veryfast','-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=renderer.stdout,stderr=log)
  renderer.stdout.close();start=time.monotonic()
  for frame in range(round(args.duration*args.fps)):
   if frame>0 and args.stop_file and args.stop_file.exists():break
   target=start+frame/args.fps
   while time.monotonic()<target:rclpy.spin_once(node,timeout_sec=min(.02,max(0,target-time.monotonic())))
   rclpy.spin_once(node,timeout_sec=0)
   age=time.monotonic()-received
   if age>.5:raise RuntimeError('Joint feedback stale; recording stopped')
   renderer.stdin.write((' '.join(map(str,latest))+'\n').encode());renderer.stdin.flush()
   report['samples'].append({'frame':frame,'elapsed_s':time.monotonic()-start,'source_stamp_ns':stamp,'age_s':age,'positions':latest})
  renderer.stdin.close()
  if renderer.wait(timeout=120)!=0 or encoder.wait(timeout=120)!=0:raise RuntimeError('Rendering/encoding failed; see render.log')
  report['state']='PASS';report['frames']=len(report['samples']);report['video_duration_s']=report['frames']/args.fps
 except Exception as exc:report['error']=str(exc)
 finally:
  for process in (renderer,encoder):
   if process is not None and process.poll() is None:
    process.terminate()
    try:process.wait(timeout=5)
    except subprocess.TimeoutExpired:process.kill();process.wait()
  if log:log.close()
  out.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n');node.destroy_node();rclpy.shutdown()
 print(json.dumps({k:v for k,v in report.items() if k!='samples'},indent=2));return 0 if report['state']=='PASS' else 1
if __name__=='__main__':raise SystemExit(main())
