"""Official robot model/IK with execution disabled; no hardware or fake controllers."""
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    config=MoveItConfigsBuilder('piper',package_name='piper_with_gripper_moveit').to_moveit_configs()
    return LaunchDescription([Node(package='moveit_ros_move_group',executable='move_group',
        output='screen',parameters=[config.to_dict(),{'use_sim_time':False,
            'allow_trajectory_execution':False,'publish_robot_description_semantic':True}],
        remappings=[('joint_states','/piper/joint_states')])])
