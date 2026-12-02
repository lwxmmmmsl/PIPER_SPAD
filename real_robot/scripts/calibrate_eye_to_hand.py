#!/usr/bin/env python3
"""Manual stopped-pose capture; no publishers, enable services or motion commands."""
import argparse,json,threading,time
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
ROOT=Path(__file__).resolve().parents[2]

def matrix(p):
    q=p.orientation;t=p.position;v=np.array([q.x,q.y,q.z,q.w])
    if not np.isfinite(v).all() or abs(np.linalg.norm(v)-1)>.01:raise ValueError('Invalid robot/tag quaternion')
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(v).as_matrix();T[:3,3]=[t.x,t.y,t.z]
    if not np.isfinite(T).all():raise ValueError('Nonfinite pose')
    return T

def solve(samples,min_samples=15):
    if len(samples)<min_samples:raise ValueError(f'Need at least {min_samples} samples')
    B=np.array([s['T_base_ee'] for s in samples]);C=np.array([s['T_cam_tag'] for s in samples])
    rv=Rotation.from_matrix(B[0,:3,:3].T@B[:,:3,:3]).as_rotvec()
    singular=np.linalg.svd(rv,compute_uv=False)
    if singular[1]<.2:raise ValueError('Insufficient rotations about different axes; collect more tilted poses')
    inv=np.linalg.inv(B)
    R,t=cv2.calibrateHandEye(list(inv[:,:3,:3]),list(inv[:,:3,3]),list(C[:,:3,:3]),list(C[:,:3,3]),method=cv2.CALIB_HAND_EYE_PARK)
    X=np.eye(4);X[:3,:3]=R;X[:3,3]=np.asarray(t).ravel()
    if not np.isfinite(X).all() or not np.allclose(R.T@R,np.eye(3),atol=1e-5) or np.linalg.det(R)<.99:raise ValueError('Invalid calibration solution')
    mounts=inv@X@C;centre=np.mean(mounts[:,:3,3],axis=0);meanR=Rotation.from_matrix(mounts[:,:3,:3]).mean().as_matrix()
    pe=np.linalg.norm(mounts[:,:3,3]-centre,axis=1);oe=Rotation.from_matrix(meanR.T@mounts[:,:3,:3]).magnitude()
    return {'T_base_cam':X.tolist(),'T_ee_tag_estimated':np.block([[meanR,centre[:,None]],[np.zeros((1,3)),np.ones((1,1))]]).tolist(),
            'translation_rms_m':float(np.sqrt(np.mean(pe**2))),'rotation_rms_deg':float(np.rad2deg(np.sqrt(np.mean(oe**2)))),
            'translation_max_m':float(max(pe)),'rotation_max_deg':float(np.rad2deg(max(oe))),
            'sample_count':len(samples),'validated':False,
            'note':'In-sample mount consistency only; independent physical validation required. Firmware ee frame, not assumed link6 or SPAD TCP.'}

class Collector(Node):
    def __init__(self,cfg):
        super().__init__('piper_spad_handeye_capture');self.cfg=cfg;self.lock=threading.Lock();self.latest={};self.samples=[];self.last_pair=None
        for key,topic in [('robot',cfg['robot_pose_topic']),('tag',cfg['pose_topic'])]:
            self.create_subscription(PoseStamped,topic,lambda msg,k=key:self.update(k,msg),qos_profile_sensor_data)
    def update(self,key,msg):
        with self.lock:self.latest[key]=msg
    def capture(self):
        with self.lock:
            if set(self.latest)!= {'robot','tag'}:raise ValueError('Waiting for both stamped robot pose and tag pose')
            b=self.latest['robot'];c=self.latest['tag']
            stamps=[m.header.stamp.sec+m.header.stamp.nanosec/1e9 for m in (b,c)];now=self.get_clock().now().nanoseconds/1e9
            if any(abs(now-t)>self.cfg['max_age_s'] for t in stamps):raise ValueError('Stale pose; tag must be currently visible')
            if abs(stamps[0]-stamps[1])>self.cfg['max_pair_skew_s']:raise ValueError('Robot/image timestamps too far apart')
            if tuple(stamps)==self.last_pair:raise ValueError('Duplicate messages')
            if not c.header.frame_id:raise ValueError('Missing camera optical frame')
            if self.samples and c.header.frame_id!=self.samples[0]['camera_frame']:raise ValueError('Camera frame changed')
            B=matrix(b.pose);C=matrix(c.pose)
            if any(np.linalg.norm(B[:3,3]-np.array(s['T_base_ee'])[:3,3])<.005 and Rotation.from_matrix(np.array(s['T_base_ee'])[:3,:3].T@B[:3,:3]).magnitude()<np.deg2rad(3) for s in self.samples):raise ValueError('Pose too similar to existing sample')
            self.last_pair=tuple(stamps)
            self.samples.append({'robot_stamp_s':stamps[0],'image_stamp_s':stamps[1],'camera_frame':c.header.frame_id,'robot_header_frame':b.header.frame_id,'T_base_ee':B.tolist(),'T_cam_tag':C.tolist()})

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',type=Path,default=ROOT/'config/calibration/azure_apriltag.json');p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    cfg=json.loads(a.config.read_text());a.output.mkdir(parents=True,exist_ok=False)
    (a.output/'config.json').write_text(json.dumps(cfg,indent=2))
    rclpy.init();node=Collector(cfg);
    def spin():
        try:rclpy.spin(node)
        except rclpy.executors.ExternalShutdownException:pass
    thread=threading.Thread(target=spin,daemon=True);thread.start()
    print('固定相机与标签；机械臂停稳后 Enter 采样，d 删除末组，c 求解，q 退出。不发送任何运动指令。')
    try:
        while True:
            action=input(f'[{len(node.samples)} samples] > ').strip().lower()
            try:
                if action=='q':break
                if action=='d':
                    if node.samples:node.samples.pop()
                elif action=='c':
                    result=solve(node.samples,cfg['min_samples']);result.update(camera_frame=node.samples[0]['camera_frame'],base_frame='base_link',base_frame_assumption='Verify firmware base matches URDF base_link before use',configuration=cfg)
                    (a.output/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));break
                elif action=='':node.capture();print('Saved')
                else:continue
                (a.output/'samples.json').write_text(json.dumps(node.samples,indent=2)+'\n')
            except (ValueError,cv2.error) as exc:print('Rejected:',exc)
    except (KeyboardInterrupt,EOFError):pass
    finally:
        (a.output/'samples.json').write_text(json.dumps(node.samples,indent=2)+'\n')
        rclpy.shutdown();thread.join(3);node.destroy_node()
if __name__=='__main__':main()
