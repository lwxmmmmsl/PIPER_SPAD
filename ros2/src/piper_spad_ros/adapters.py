"""Small ROS message helpers used by the simulation and real backends."""
import math
import time
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray
from piper_spad_core.contracts import Pose


def to_msg(pose, node, frame):
    """Convert our wxyz pose to a ROS xyzw PoseStamped."""
    msg = PoseStamped(); msg.header.frame_id = frame
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pose.position
    msg.pose.orientation.w, msg.pose.orientation.x = pose.quaternion[0], pose.quaternion[1]
    msg.pose.orientation.y, msg.pose.orientation.z = pose.quaternion[2], pose.quaternion[3]
    return msg


def from_msg(msg):
    p, q = msg.pose.position, msg.pose.orientation
    return Pose((p.x, p.y, p.z), (q.w, q.x, q.y, q.z), msg.header.frame_id)


def pose_close(actual, target, position_tolerance, orientation_tolerance):
    """Return whether the current pose is close enough to the target."""
    if actual is None or actual.frame != target.frame: return False
    dot = min(1.0, abs(sum(a * b for a, b in zip(actual.quaternion, target.quaternion))))
    return math.dist(actual.position, target.position) <= position_tolerance and 2 * math.acos(dot) <= orientation_tolerance


class CartesianTopicMotion:
    """Publish a TCP target and wait for the Cartesian controller feedback."""
    def __init__(self, node, cfg):
        self.node, self.cfg = node, cfg
        self.pub = node.create_publisher(PoseStamped, cfg['target_topic'], 10)
        node.create_subscription(PoseStamped, cfg['feedback_topic'], self.feedback, qos_profile_sensor_data)
        self.actual = None; self.received = 0.; self.sequence = 0

    def feedback(self, msg):
        pose = from_msg(msg)
        if pose.frame == self.cfg['base_frame']:
            self.actual = pose; self.received = time.monotonic(); self.sequence += 1

    def fresh(self): return self.actual is not None and time.monotonic() - self.received < self.cfg['feedback_timeout_s']

    def start(self, goal):
        if not self.fresh(): raise RuntimeError('No fresh Cartesian feedback')
        self.goal = goal; self.start_sequence = self.sequence; self.good = 0; self.started = time.monotonic()
        self.pub.publish(to_msg(goal, self.node, self.cfg['base_frame'])); return self.start_sequence

    def poll(self, key):
        if time.monotonic() - self.started > self.cfg['operation_timeout_s']: return 'failed'
        if self.sequence != self.start_sequence:
            self.start_sequence = self.sequence
            self.good = self.good + 1 if pose_close(self.actual, self.goal, self.cfg['position_tolerance_m'], self.cfg['orientation_tolerance_rad']) else 0
        return 'reached' if self.good >= self.cfg['settle_samples'] else 'executing'

    def cancel(self, key):
        if self.fresh(): self.pub.publish(to_msg(self.actual, self.node, self.cfg['base_frame']))


class GripperTopicHead:
    """Publish the two finger positions used by the MuJoCo debug controller."""
    def __init__(self, node, cfg):
        self.node, self.cfg = node, cfg
        self.pub = node.create_publisher(Float64MultiArray, cfg['gripper_topic'], 10)
        node.create_subscription(JointState, cfg['joint_states_topic'], self.feedback, qos_profile_sensor_data)
        self.actual = None; self.received = 0.

    def feedback(self, msg):
        values = dict(zip(msg.name, msg.position))
        if all(name in values for name in self.cfg['finger_joints']):
            self.actual = [values[name] for name in self.cfg['finger_joints']]; self.received = time.monotonic()

    def fresh(self): return self.actual is not None and time.monotonic() - self.received < self.cfg['feedback_timeout_s']

    def start(self, closed):
        self.goal = self.cfg['gripper_closed_m' if closed else 'gripper_open_m']; self.started = time.monotonic()
        self.pub.publish(Float64MultiArray(data=list(self.goal))); return self.started

    def poll(self, key):
        if time.monotonic() - self.started > self.cfg['operation_timeout_s']: return 'failed'
        if self.actual and max(abs(a - b) for a, b in zip(self.actual, self.goal)) < self.cfg['finger_tolerance_m']: return 'reached'
        return 'executing'

    def cancel(self, key): pass
