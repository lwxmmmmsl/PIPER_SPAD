"""Minimal MoveGroup action adapter.

This file only builds goals and waits for the action result.  Arrival checks
remain in the caller because real hardware feedback is application-specific.
"""
import time
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, JointConstraint
from shape_msgs.msg import SolidPrimitive
from .adapters import to_msg


def make_pose_goal(node, pose, cfg, execute=True):
    msg = to_msg(pose, node, cfg['base_frame']); goal = MoveGroup.Goal(); req = goal.request
    req.group_name = cfg['group']; req.allowed_planning_time = cfg['planning_time_s']; req.num_planning_attempts = 3
    req.max_velocity_scaling_factor = cfg['velocity_scale']; req.max_acceleration_scaling_factor = cfg['acceleration_scale']; req.start_state.is_diff = True
    pc = PositionConstraint(); pc.header = msg.header; pc.link_name = cfg['tool_frame']; pc.weight = 1.0
    pc.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[cfg.get('planning_position_tolerance_m', cfg['position_tolerance_m'])])]
    pc.constraint_region.primitive_poses = [msg.pose]
    oc = OrientationConstraint(); oc.header = msg.header; oc.link_name = cfg['tool_frame']; oc.orientation = msg.pose.orientation; oc.weight = 1.0
    tol = cfg.get('planning_orientation_tolerance_rad', cfg['orientation_tolerance_rad'])
    oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = tol
    req.goal_constraints = [Constraints(position_constraints=[pc], orientation_constraints=[oc])]
    goal.planning_options.plan_only = not execute; goal.planning_options.replan = False; goal.planning_options.planning_scene_diff.is_diff = True
    return goal


def make_joint_goal(positions, cfg):
    goal = MoveGroup.Goal(); req = goal.request; req.group_name = cfg['group']; req.allowed_planning_time = cfg['planning_time_s']
    req.num_planning_attempts = 3; req.max_velocity_scaling_factor = cfg['velocity_scale']; req.max_acceleration_scaling_factor = cfg['acceleration_scale']; req.start_state.is_diff = True
    constraints = Constraints()
    for i in range(1, 7):
        name = f'joint{i}'; constraints.joint_constraints.append(JointConstraint(joint_name=name, position=positions[name], tolerance_above=.001, tolerance_below=.001, weight=1.0))
    req.goal_constraints = [constraints]
    # planning_options 属于 MoveGroup.Goal，不属于其中的 MotionPlanRequest。
    goal.planning_options.plan_only = False
    goal.planning_options.replan = False
    goal.planning_options.planning_scene_diff.is_diff = True
    return goal


class MoveItMotion:
    """Send one MoveGroup goal at a time."""
    def __init__(self, node, cfg, feedback=None):
        self.node, self.cfg, self.feedback = node, cfg, feedback; self.client = ActionClient(node, MoveGroup, cfg['action']); self.number = 0

    def _send(self, goal, target=None, plan_only=False):
        if not self.client.server_is_ready(): raise RuntimeError('MoveGroup action server unavailable')
        self.number += 1; self.target = target; self.plan_only = plan_only; self.started = time.monotonic(); self.sent = self.client.send_goal_async(goal); self.handle = None; self.result = None
        return self.number

    def plan(self, pose): return self._send(make_pose_goal(self.node, pose, self.cfg, False), pose, True)

    def start(self, pose): return self._send(make_pose_goal(self.node, pose, self.cfg, True), pose)

    def start_joints(self, positions): return self._send(make_joint_goal(positions, self.cfg))

    def poll(self, key):
        if key != self.number: raise ValueError('Stale MoveIt handle')
        if time.monotonic() - self.started > self.cfg['operation_timeout_s']: return 'failed'
        if not self.sent.done(): return 'executing'
        if self.handle is None:
            self.handle = self.sent.result()
            if not self.handle.accepted: return 'failed'
            self.result = self.handle.get_result_async()
        if not self.result.done(): return 'executing'
        value = self.result.result()
        self.last_result = value.result
        if value.status != GoalStatus.STATUS_SUCCEEDED or value.result.error_code.val != 1: return 'failed'
        return 'planned' if self.plan_only else 'executed'

    def cancel(self, key):
        if hasattr(self, 'sent') and self.sent.done() and self.sent.result().accepted: self.sent.result().cancel_goal_async()
