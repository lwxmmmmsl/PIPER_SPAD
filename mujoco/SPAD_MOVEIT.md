# SPAD与MoveIt模型

`mujoco/scripts/build_spad_model.py` 从相邻agilex_arm的原生模型生成匹配的URDF、SRDF和MJCF。规划使用官方piper_with_gripper_moveit的KDL/OMPL；实际执行由仿真FollowJointTrajectory控制器承担，不使用fake joint_states桥接。

配置位于 `mujoco/config/spad_mount.json`，SPAD固定在右夹指link8。left=link7，right=link8。安装变换、0.9缩放与翻转来自预览调整；世界+Y侧、距最低点3cm的安装参考点对齐夹指接触面中心。它未经PIPER真机标定。源模型备份保存在mujoco/backups，不能当作真机标定文件。

工具测量点为 `spad_measurement_tip`，随joint8变化。六轴规划末端为link6；共享运动层每次用当前夹爪状态计算工具到法兰偏移，避免把移动夹指TCP当作固定偏移。

SRDF允许link7接触spad_body和spad_upper_jaw；原生模型也排除这两对固定预览碰撞，避免夹指卡住。植物碰撞许可由测量配置管理。真实部署必须使用实际模型、标定和接触策略，不复制仿真绕过。

ROS position_pid驱动夹爪的qfrc_applied；生成MJCF保留两指执行器但kp/kv=0。原生ctrl与ROS PID同时施力曾导致启动张开失败，现已消除。初始开度±0.035m，张开反馈容差2mm。闭合命令3秒后释放，不以达到零开度为条件。

运行及测试范围见 [MEASUREMENT.md](MEASUREMENT.md)。
