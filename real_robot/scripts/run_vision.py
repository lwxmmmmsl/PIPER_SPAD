#!/usr/bin/env python3
"""Read-only RGB-D -> existing perception -> diagnostic base targets.
No robot command publishers, action clients or enable calls.
"""
import argparse,json,time,subprocess
from collections import deque
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from cv_bridge import CvBridge
ROOT=Path(__file__).resolve().parents[2]

def depth_metres(raw,encoding):
    if encoding=='16UC1':z=raw.astype(np.float32)*.001
    elif encoding=='32FC1':z=raw.astype(np.float32)
    else:raise ValueError('Unsupported depth encoding: '+encoding)
    z[~np.isfinite(z)|(z<=0)]=np.nan
    return z

def rectify(rgb,depth,K,D):
    if rgb.shape[:2]!=depth.shape:raise ValueError('RGB/depth resolution mismatch')
    h,w=depth.shape
    mx,my=cv2.initUndistortRectifyMap(K,D,np.eye(3),K,(w,h),cv2.CV_32FC1)
    # Same optical frame; nearest depth avoids mixing foreground with background.
    color=cv2.remap(rgb,mx,my,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
    z=cv2.remap(depth,mx,my,cv2.INTER_NEAREST,borderMode=cv2.BORDER_CONSTANT,borderValue=float('nan'))
    return color,z

def timestamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec/1e9

class Capture(Node):
    def __init__(self,topics):
        super().__init__('piper_spad_rgbd_capture');self.rgb=deque(maxlen=5);self.depth=deque(maxlen=5);self.infos={};self.bridge=CvBridge();self.topics=topics
        for topic,queue in [(topics['rgb_topic'],self.rgb),(topics['depth_topic'],self.depth)]:
            self.create_subscription(Image,topic,queue.append,qos_profile_sensor_data)
        for key,topic in [('rgb',topics['rgb_info_topic']),('depth',topics['depth_info_topic'])]:
            self.create_subscription(CameraInfo,topic,lambda m,k=key:self.infos.__setitem__(k,m),qos_profile_sensor_data)
    def pair(self):
        if not self.rgb or not self.depth or len(self.infos)!=2:return None
        pairs=[(r,d) for r in self.rgb for d in self.depth if abs(timestamp(r)-timestamp(d))<=.05]
        if not pairs:return None
        r,d=max(pairs,key=lambda pair:min(timestamp(pair[0]),timestamp(pair[1])))
        if max(abs(self.get_clock().now().nanoseconds/1e9-timestamp(m)) for m in (r,d))>1.:return None
        a,b=self.infos['rgb'],self.infos['depth']
        if not r.header.frame_id or len({m.header.frame_id for m in (r,d,a,b)})!=1:raise ValueError('RGB/aligned depth/CameraInfo frames differ')
        if len({(m.width,m.height) for m in (r,d,a,b)})!=1:raise ValueError('Resolution mismatch')
        if a.distortion_model not in ('plumb_bob','rational_polynomial'):raise ValueError('Unsupported RGB distortion model')
        # Aligned depth is already registered into the RGB pixel grid.  Some
        # RealSense versions publish zero/empty distortion for the aligned
        # depth CameraInfo, so do not require its K/D to equal RGB's K/D.
        K=np.asarray(a.k,dtype=float).reshape(3,3);D=np.asarray(a.d,dtype=float)
        if not np.isfinite(K).all() or not np.isfinite(D).all() or min(K[0,0],K[1,1])<=0:raise ValueError('Invalid camera intrinsics')
        rgb=self.bridge.imgmsg_to_cv2(r,'bgr8');z=depth_metres(self.bridge.imgmsg_to_cv2(d,'passthrough'),d.encoding)
        rgb,z=rectify(rgb,z,K,D)
        return rgb,z,K,D,r,d

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--calibration',type=Path,default=ROOT/'calibration/azure-eye-to-hand-05/result.json')
    p.add_argument('--output',type=Path,required=True);p.add_argument('--capture-only',action='store_true');p.add_argument('--timeout',type=float,default=30)
    p.add_argument('--camera-profile',choices=('azure_kinect','realsense_d435i'),default='azure_kinect')
    p.add_argument('--camera-config',type=Path,default=ROOT/'config/real_robot/camera_profiles.json')
    a=p.parse_args();profiles=json.loads(a.camera_config.read_text());topics=profiles.get(a.camera_profile)
    if not isinstance(topics,dict):raise ValueError('Unknown camera profile: '+a.camera_profile)
    required=('rgb_topic','rgb_info_topic','depth_topic','depth_info_topic','source')
    if not all(isinstance(topics.get(k),str) and topics[k] for k in required):raise ValueError('Incomplete camera profile: '+a.camera_profile)
    cal=json.loads(a.calibration.read_text());T=np.asarray(cal['T_base_cam'],float)
    if T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1]) or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-5) or not np.isclose(np.linalg.det(T[:3,:3]),1):raise ValueError('Invalid extrinsic matrix')
    # RealRun precreates its frame folder and opens capture.log before invoking us.
    if a.capture_only and a.output.is_dir():
        if any(p.name != 'capture.log' for p in a.output.iterdir()):
            raise ValueError('Capture directory already contains data; choose a new output')
    else:
        a.output.mkdir(parents=True,exist_ok=False)
    report={'state':'FAILED','read_only':True,'motion_allowed':False,'calibration_validated':cal.get('validated',False),'calibration_file':str(a.calibration.resolve()),'calibration_translation_rms_m':cal.get('translation_rms_m')}
    node=None
    try:
        rclpy.init();node=Capture(topics);end=time.monotonic()+a.timeout;pair=None
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.1);pair=node.pair()
            if pair is not None:break
        if pair is None:raise RuntimeError('No fresh aligned RGB-D pair; verify driver, ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY')
        rgb,z,K,D,r,d=pair
        if r.header.frame_id!=cal['camera_frame']:raise ValueError('Calibration camera frame differs from live RGB optical frame')
        if not np.any(np.isfinite(z)):raise ValueError('Aligned depth contains no valid values')
        if not cv2.imwrite(str(a.output/'rgb.png'),rgb):raise RuntimeError('Failed to save RGB')
        np.save(a.output/'depth_m.npy',z,allow_pickle=False)
        meta={'K':K.tolist(),'T_robot_base_camera_optical':T.tolist(),'base_frame':cal['base_frame'],'camera_frame':r.header.frame_id,'capture_timestamp_unix_s':timestamp(r),'simulation_time_s':timestamp(r),'source':topics['source'],'camera_profile':a.camera_profile,'rgb_topic':topics['rgb_topic'],'depth_topic':topics['depth_topic'],'rgb_stamp_s':timestamp(r),'depth_stamp_s':timestamp(d),'pair_skew_s':abs(timestamp(r)-timestamp(d)),'depth_encoding_original':d.encoding,'rectified':True,'original_distortion':D.tolist(),'distortion':[0.]*len(D),'calibration_validated':cal.get('validated',False),'motion_allowed':False}
        (a.output/'camera.json').write_text(json.dumps(meta,indent=2)+'\n')
        node.destroy_node();node=None;rclpy.shutdown()
        report.update(state='CAPTURED',depth_valid_fraction=float(np.isfinite(z).mean()))
        if not a.capture_only:
            with (a.output/'inference.log').open('w') as log:
                subprocess.run([str(ROOT/'environments/run.sh'),'perception','--','python',str(ROOT/'tools/detect_rgbd_leaves.py'),'--frame',str(a.output.resolve())],stdout=log,stderr=subprocess.STDOUT,check=True,timeout=120)
            leaves=json.loads((a.output/'leaves.json').read_text())
            targets={'base_frame':cal['base_frame'],'camera_frame':r.header.frame_id,'motion_allowed':False,'calibration_validated':cal.get('validated',False),'targets':leaves['candidates'],'rejected':leaves['rejected'],'note':'Diagnostic targets only; calibration, firmware-base/URDF equivalence and SPAD TCP not verified.'}
            (a.output/'targets_base.json').write_text(json.dumps(targets,indent=2)+'\n')
            report.update(state='PERCEPTION_COMPLETED',detected_count=leaves['detected_count'],target_count=len(leaves['candidates']))
    except Exception as exc:report.update(state='FAILED',error=str(exc))
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        (a.output/'vision_summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2));return 1 if report['state']=='FAILED' else 0
if __name__=='__main__':raise SystemExit(main())
