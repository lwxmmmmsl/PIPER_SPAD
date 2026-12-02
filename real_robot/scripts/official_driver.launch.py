"""Official driver with explicit command/feedback separation; no automatic enable."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # This launch file is optional.  The documented three-terminal workflow
    # normally starts piper_single_ctrl directly so its topic names stay plain.
    return LaunchDescription([
        DeclareLaunchArgument('can_port',default_value='can0'),
        Node(package='piper',executable='piper_single_ctrl',output='screen',
             parameters=[{'can_port':LaunchConfiguration('can_port'),'auto_enable':False,
                          'gripper_exist':True,'gripper_val_mutiple':1}],
             remappings=[('joint_ctrl_single','/piper/command'),
                         ('joint_states_single','/piper/feedback_raw'),
                         ('joint_states_feedback','/piper/feedback_duplicate'),
                         ('joint_ctrl','/piper/command_echo'),
                         ('enable_srv','/piper/enable_srv'),('enable_flag','/piper/enable_flag'),
                         ('pos_cmd','/piper/unused_pos_cmd')])])
