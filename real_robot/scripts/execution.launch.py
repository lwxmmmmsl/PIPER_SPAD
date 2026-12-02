"""Calibrated MoveIt model + actual-feedback action bridge, no mock ros2_control."""
import json
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
ROOT=Path(__file__).resolve().parents[2]

def setup(context):
    """Start MoveIt, robot_state_publisher, and the action-to-Piper bridge."""
    path=Path(LaunchConfiguration('config').perform(context));cfg=json.loads(path.read_text())
    from piper_spad_ros.real_backend import validate_deployment
    robot=validate_deployment(cfg)
    srdf=Path(cfg['robot_srdf']);bridge=Path(cfg['bridge_config'])
    bc=json.loads(bridge.read_text())
    if not bc.get('execution_enabled') or Path(bc['robot_urdf']).resolve()!=robot.resolve():
        raise ValueError('Bridge must be enabled with the SAME calibrated URDF')
    if bc['state_topic']!=cfg['joint_states_topic'] or bc['gripper_action']!=cfg['gripper']['action']:
        raise ValueError('Bridge/measurement interfaces differ')
    config=MoveItConfigsBuilder('piper',package_name='piper_with_gripper_moveit').to_moveit_configs().to_dict()
    config['robot_description']=robot.read_text();config['robot_description_semantic']=srdf.read_text()
    config['moveit_controller_manager']='moveit_simple_controller_manager/MoveItSimpleControllerManager'
    name=bc['arm_action'].rsplit('/',1)[0].strip('/')
    config['moveit_simple_controller_manager']={'controller_names':[name],name:{'type':'FollowJointTrajectory','action_ns':bc['arm_action'].rsplit('/',1)[1],'default':True,'joints':[f'joint{i}' for i in range(1,7)]}}
    # 官方桥接器会按真实 Piper 限速重定时 MoveIt 轨迹，执行时间可能长于
    # MoveIt 原始时间参数。关闭 MoveIt 的固定时长监控，避免它提前取消一条
    # 仍在正常执行的真机轨迹；桥接器仍负责速度限制、反馈跟踪和最终容差。
    config.update(use_sim_time=False,allow_trajectory_execution=True,moveit_manage_controllers=False,
                  trajectory_execution={'execution_duration_monitoring':False,
                                        'allowed_execution_duration_scaling':3.0,
                                        'allowed_goal_duration_margin':30.0})
    return [
        # Publish the calibrated robot model using measured joint states.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': config['robot_description'], 'use_sim_time': False}],
             remappings=[('joint_states', cfg['joint_states_topic'])]),
        # MoveIt plans and executes only the six arm joints.
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[config], remappings=[('joint_states', cfg['joint_states_topic'])]),
        # The bridge forwards MoveIt actions to the official Piper topics.
        ExecuteProcess(cmd=['/usr/bin/python3', str(ROOT/'real_robot/scripts/run_official_bridge.py'), '--config', str(bridge)], output='screen')]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('config',default_value=str(ROOT/'config/real_robot/measurement.json')),OpaqueFunction(function=setup)])
