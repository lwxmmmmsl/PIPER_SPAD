#!/usr/bin/env python3
"""Read-only Azure RGB AprilTag detector. Raw-image PnP uses K AND distortion."""
import argparse,json
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import apriltag
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
ROOT=Path(__file__).resolve().parents[2]

def estimate(corners,K,D,size):
    # Official Python binding: left-bottom,right-bottom,right-top,left-top.
    # Tag frame: x right, y down, z into tag, origin at its centre.
    obj=np.array([[-1,1,0],[1,1,0],[1,-1,0],[-1,-1,0]],dtype=np.float64)*size/2
    pts=np.asarray(corners,dtype=np.float64).reshape(4,2)
    ok,r,t=cv2.solvePnP(obj,pts,K,D,flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or not np.isfinite(t).all() or t[2,0]<=0:raise ValueError('Invalid tag pose')
    projected=cv2.projectPoints(obj,r,t,K,D)[0].reshape(4,2)
    error=float(np.sqrt(np.mean(np.sum((projected-pts)**2,axis=1))))
    T=np.eye(4);T[:3,:3]=cv2.Rodrigues(r)[0];T[:3,3]=t[:,0]
    return T,error

class Detector(Node):
    def __init__(self,cfg):
        super().__init__('piper_spad_apriltag');self.cfg=cfg;self.info=None;self.bridge=CvBridge()
        if cfg['tag_size_m']<=0:raise ValueError('Invalid tag size')
        self.detector=apriltag.apriltag(cfg['family'],threads=2,maxhamming=0,decimate=1.)
        self.pose=self.create_publisher(PoseStamped,cfg['pose_topic'],10)
        self.debug=self.create_publisher(Image,'/apriltag/debug_image',1)
        self.create_subscription(CameraInfo,cfg['camera_info_topic'],self.camera,qos_profile_sensor_data)
        self.create_subscription(Image,cfg['image_topic'],self.image,qos_profile_sensor_data)
        self.get_logger().info(f"Read-only detector: {cfg['family']} ID {cfg['tag_id']}, detection edge {cfg['tag_size_m']} m")
    def camera(self,msg):self.info=msg
    def image(self,msg):
        try:
            info=self.info
            if info is None:return
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            if abs(self.get_clock().now().nanoseconds/1e9-stamp)>self.cfg['max_age_s']:return
            if not msg.header.frame_id or msg.header.frame_id!=info.header.frame_id:raise ValueError('CameraInfo/image frame mismatch')
            if (msg.width,msg.height)!=(info.width,info.height):raise ValueError('CameraInfo/image resolution mismatch')
            if info.distortion_model not in ('rational_polynomial','plumb_bob'):raise ValueError('Unsupported distortion model')
            K=np.asarray(info.k,dtype=float).reshape(3,3);D=np.asarray(info.d,dtype=float)
            if not np.isfinite(K).all() or not np.isfinite(D).all() or min(K[0,0],K[1,1])<=0:raise ValueError('Invalid camera intrinsics')
            gray=self.bridge.imgmsg_to_cv2(msg,'mono8');rgb=cv2.cvtColor(gray,cv2.COLOR_GRAY2BGR)
            detections=[d for d in self.detector.detect(np.ascontiguousarray(gray)) if d['id']==self.cfg['tag_id'] and d['hamming']==0]
            if len(detections)==1:
                corners=detections[0]['lb-rb-rt-lt'];T,error=estimate(corners,K,D,self.cfg['tag_size_m'])
                cv2.polylines(rgb,[np.asarray(corners,dtype=np.int32)],True,(0,255,0),2)
                cv2.putText(rgb,f"ID {self.cfg['tag_id']} reproj {error:.2f}px",(20,40),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,255,0),2)
                if error<=self.cfg['max_reprojection_error_px']:
                    p=PoseStamped();p.header=msg.header
                    p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,T[:3,3])
                    q=Rotation.from_matrix(T[:3,:3]).as_quat()
                    p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w=map(float,q)
                    self.pose.publish(p)
            out=self.bridge.cv2_to_imgmsg(rgb,'bgr8');out.header=msg.header;self.debug.publish(out)
        except (ValueError,cv2.error) as exc:self.get_logger().warning(str(exc),throttle_duration_sec=5.)

def main():
    p=argparse.ArgumentParser();p.add_argument('--config',type=Path,default=ROOT/'config/calibration/azure_apriltag.json');a=p.parse_args()
    rclpy.init();node=Detector(json.loads(a.config.read_text()))
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
