#!/usr/bin/env python3
"""Publish two RViz TF frames for the Piper gripper and SPAD TCP.

The node only reads joint states.  It does not publish motion commands.
Add a TF display in RViz and enable ``debug_gripper`` and ``debug_tcp``.
"""
import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class DebugFrames(Node):
    def __init__(self, args):
        super().__init__('piper_spad_debug_frames')
        self.joints = ET.parse(args.urdf).findall('joint')
        self.values = {}
        self.parent = args.base_frame
        self.gripper_frame = args.gripper_frame
        self.tcp_frame = args.tcp_frame
        self.br = TransformBroadcaster(self)
        links = {j.find('child').get('link') for j in self.joints}
        self.gripper_source = 'gripper_base' if 'gripper_base' in links else 'link6'
        required = {self.gripper_source, 'spad_measurement_tip'}
        available = {'base_link'} | links
        missing = required - available
        if missing:
            raise ValueError('URDF is missing frames: %s' % ', '.join(sorted(missing)))
        self.create_subscription(JointState, args.joint_topic, self.joint_callback, qos_profile_sensor_data)
        self.get_logger().info('Publishing %s and %s from %s' % (self.gripper_frame, self.tcp_frame, args.joint_topic))

    def joint_callback(self, msg):
        self.values.update(dict(zip(msg.name, msg.position)))
        # Some Piper drivers publish one gripper value instead of joint7/joint8.
        # Mirror it to both fingers so this node remains a read-only visualizer.
        if 'gripper' in self.values:
            self.values.setdefault('joint7', float(self.values['gripper']))
            self.values.setdefault('joint8', -float(self.values['gripper']))
        required = {j.get('name') for j in self.joints if j.get('type') != 'fixed'}
        if required.issubset(self.values):
            self.publish(self.frames(self.values))

    def frames(self, q):
        """Very small URDF FK: enough for the two fixed debug frames."""
        result = {'base_link': np.eye(4)}
        for joint in self.joints:
            origin = joint.find('origin'); t = np.eye(4)
            t[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            t[:3, :3] = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')).as_matrix()
            motion = np.eye(4)
            if joint.get('type') != 'fixed':
                axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                value = float(q.get(joint.get('name'), 0.0))
                if joint.get('type') == 'prismatic': motion[:3, 3] = axis * value
                else: motion[:3, :3] = Rotation.from_rotvec(axis * value).as_matrix()
            parent = joint.find('parent').get('link'); child = joint.find('child').get('link')
            result[child] = result[parent] @ t @ motion
        return result

    def publish(self, frames):
        stamp = self.get_clock().now().to_msg()
        for name, source in ((self.gripper_frame, 'gripper_base'), (self.tcp_frame, 'spad_measurement_tip')):
            source = self.gripper_source if name == self.gripper_frame else source
            T = frames[source]
            msg = TransformStamped()
            msg.header.stamp = stamp
            msg.header.frame_id = self.parent
            msg.child_frame_id = name
            msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = T[:3, 3]
            q = Rotation.from_matrix(T[:3, :3]).as_quat()
            msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = q
            self.br.sendTransform(msg)


def main():
    root = Path(__file__).resolve().parents[2]; p = argparse.ArgumentParser(description=__doc__)
    installation = json.loads((root/'config/robot_installation.json').read_text())
    variant = installation.get('active_variant', 'left')
    p.add_argument('--urdf', type=Path, default=root/f'assets/robots/piper_spad/robot_{variant}.urdf')
    p.add_argument('--joint-topic', default='/joint_states', help='Use /piper/joint_states for the real robot')
    p.add_argument('--base-frame', default='base_link'); p.add_argument('--gripper-frame', default='debug_gripper'); p.add_argument('--tcp-frame', default='debug_tcp')
    args = p.parse_args(); rclpy.init(); node = DebugFrames(args)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
