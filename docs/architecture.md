# 测量流程与适配

`common/src/piper_spad_core/measurement.py::run_measurements` 是唯一生产测量顺序。MuJoCo Run 和 RealRun 都直接调用它。`ros2/src/piper_spad_ros/motion_runtime.py::RosMotionMixin` 共享姿态搜索、工具到法兰转换、有限补偿、到位验证与三秒释放。平台不能在本地再增加二次拍照或另一套测量顺序。

端口职责：`observe` 输出RGB-D候选；`select_orientation` 做逆解/碰撞筛选；`move_tip` 执行并验证法兰；`timed_gripper_press` 在3秒后张开并确认；`read_result` 输出读数结构；`event` 写日志。共用层负责顺序、目标去重、CSV、计数与最终sleep。

仿真：原生相机/已知内外参、MuJoCo夹指topic、仿真环境网格与录像。真机：部署提供的同步相机采集命令、经过验收的MoveGroup与GripperCommand action、已标定URDF与独立PlanningScene。真机不读取仿真资源，不修改允许碰撞矩阵，不自动连接CAN或使能。

坐标为米，数据契约四元数wxyz，ROS消息xyzw。当前共用模型契约为base_link、link6、spad_measurement_tip及joint1..8；实际驱动需发布一致命名的完整新鲜关节状态。工具安装随夹指运动，由模型计算，不能将仿真安装当作真实标定。

故障：运动失败、反馈过期、碰撞或到位超时停止；定时闭合异常时尝试释放。不会在可能部分插入后自动切换目标或盲目回家。数据写入不等于真实测量有效，固定读数始终false。

验证：test_measurement_sequence.py 对不同端口角色执行相同序列并检查3秒释放、失败不闭爪；这证明软件顺序一致，不证明真机已运行。MuJoCo控制测试验证共享到位/补偿策略；真机部署默认禁用。
