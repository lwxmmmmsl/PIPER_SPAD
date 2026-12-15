"""启动带 SPAD 模型的 MuJoCo 和官方 Piper MoveIt 配置。

MuJoCo 负责动力学和关节执行，MoveIt 只负责六轴机械臂的 IK、碰撞检查和
轨迹规划；夹爪仍由 MuJoCo 的夹爪控制器执行。
"""
from pathlib import Path
import json,os,xml.etree.ElementTree as ET
import tempfile
from launch import LaunchDescription
from launch.actions import ExecuteProcess,RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    root=Path(__file__).resolve().parent.parent
    installation=json.loads((root/'config/robot_installation.json').read_text())
    variant=os.environ.get('PIPER_SPAD_VARIANT',installation.get('active_variant','left'))
    scene_name=os.environ.get('PIPER_SPAD_SCENE')
    # 兼容旧的默认值 ``spad``；现在根据 active_variant 选择对应子目录。
    if not scene_name or scene_name=='spad': scene_name=f'spad/{variant}'
    elif scene_name=='measurement': scene_name=f'measurement/{variant}'
    model=root/'mujoco/models'/scene_name
    if not (model/'robot.urdf').is_file():raise RuntimeError('Run mujoco/scripts/build_spad_model.py first')
    workspace=Path(os.environ.get('PIPER_SPAD_MUJOCO_WS',root.parent/'agilex_arm/agilex_ws'))
    binary=os.environ.get('PIPER_SPAD_MUJOCO_EXEC',str(root.parent/'agilex_arm/agilex_arm_mujoco/simulate/build/agilex_mujoco'))
    config=workspace/'src/agilex_piper_mujoco/config/agilex_piper_mujoco_controller.yaml'
    robot=(model/'robot.urdf').read_text();semantic=(model/'robot.srdf').read_text()
    # CartesianMotionController reads robot_description from its own parameter
    # namespace during configure(), unlike robot_state_publisher/move_group.
    cartesian_params=tempfile.NamedTemporaryFile(mode='w',prefix='piper_cartesian_',suffix='.yaml',delete=False)
    cartesian_params.write('/**:\n  ros__parameters:\n    robot_description: |\n')
    for line in robot.splitlines():cartesian_params.write('      '+line+'\n')
    # The Cartesian solver must terminate at the six-axis flange.  The SPAD
    # fixed offset is applied by run_measurement.py before publishing a goal;
    # ending at spad_measurement_tip would pull gripper prismatic joints into
    # the 6D solver and crash it with a dimension mismatch.
    cartesian_params.write('    end_effector_link: link6\n')
    cartesian_params.write('    robot_base_link: base_link\n')
    cartesian_params.close()
    official=MoveItConfigsBuilder('piper',package_name='piper_with_gripper_moveit').planning_pipelines(pipelines=['ompl']).to_moveit_configs()
    params=official.to_dict()
    # 仿真 MoveIt 的时间参数化默认 path_tolerance 为 0.1 rad，过小的边界
    # 误差会让控制器在执行中止。该参数只来自 MuJoCo 配置，不影响真机。
    sim_moveit=json.loads((root/'mujoco/config/moveit.json').read_text())
    path_tolerance=float(sim_moveit.get('ompl_path_tolerance_rad', 0.12))
    # ROS 2 参数字典使用点号键传递 MoveIt's ``ompl.path_tolerance``；同时
    # 保留嵌套形式，兼容不同版本的 launch 参数展开器。
    params['ompl.path_tolerance']=path_tolerance
    params.setdefault('ompl', {})['path_tolerance']=path_tolerance
    # No depth sensor is connected in this preview; do not inherit unrelated Kinect plugins.
    for key in ('sensors','default_sensor','kinect_depthimage'):
        params.pop(key,None)
    params.update(robot_description=robot,robot_description_semantic=semantic,use_sim_time=True,
        allow_trajectory_execution=True,publish_robot_description_semantic=True,
        moveit_controller_manager='moveit_simple_controller_manager/MoveItSimpleControllerManager',
        moveit_manage_controllers=False)
    # Official arm group and KDL/OMPL retained; gripper topology/controller are native MuJoCo.
    params['robot_description_kinematics']={'arm':official.robot_description_kinematics['robot_description_kinematics']['arm']}
    params['moveit_simple_controller_manager']={
        'controller_names':['agilex_piper_joint_trajectory_controller'],
        'agilex_piper_joint_trajectory_controller':{'type':'FollowJointTrajectory','action_ns':'follow_joint_trajectory','default':True,'joints':[f'joint{i}' for i in range(1,7)]}}
    # MuJoCo 的 /clock 在启动和停止时会跳变；MoveIt 默认的执行监视器
    # 可能在控制器尚未返回结果时把 RUNNING 误判成超时。关闭过短的
    # duration 监视，改为等待 FollowJointTrajectory 的最终结果。
    params['trajectory_execution']={
        'execution_duration_monitoring': False,
        'allowed_execution_duration_scaling': 2.0,
        'allowed_goal_duration_margin': 5.0,
    }
    limits={}
    for j in ET.fromstring(robot).findall('joint'):
        if j.get('type')!='fixed':limits[j.get('name')]={'has_velocity_limits':True,'max_velocity':float(j.find('limit').get('velocity')),'has_acceleration_limits':True,'max_acceleration':0.5}
    params['robot_description_planning']={'joint_limits':limits}
    sim=ExecuteProcess(cmd=[binary,'-r','piper','-s',str(model/'scene.xml'),'-p','ros2_control','--ros-args','--params-file',str(config)],output='screen')
    if os.environ.get('PIPER_SPAD_DIRECT_POSITION') == '1':
        controller_names=['joint_state_broadcaster','agilex_piper_gripper_position_controller','agilex_piper_cartesian_motion_controller']
    else:
        controller_names=['joint_state_broadcaster','agilex_piper_joint_trajectory_controller','agilex_piper_gripper_position_controller']
    controllers=[Node(package='controller_manager',executable='spawner',arguments=[name,'--controller-manager-timeout','60']+(['--param-file',cartesian_params.name] if name=='agilex_piper_cartesian_motion_controller' else []),output='screen') for name in controller_names]
    actions=[sim,
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':robot,'use_sim_time':True}],output='screen'),
        RegisterEventHandler(OnProcessStart(target_action=sim,on_start=controllers))]
    # Direct-position debug owns the simulator and Cartesian controller only.
    # It deliberately does not start move_group, so no MoveIt collision service
    # can reject a target behind the scenes.
    if os.environ.get('PIPER_SPAD_DIRECT_POSITION') != '1':
        actions.append(Node(package='moveit_ros_move_group',executable='move_group',parameters=[params],output='screen'))
    return LaunchDescription(actions)
