# 空载低速与夹爪实验

先拆下SPAD和其他负载，夹爪内不放物体。该实验不使用相机外参、不进入叶片测量，也不调用MoveIt避碰；由现场人员检查机械臂及夹指运动空间。脚本不自动使能。

默认动作：**关节6转+3°，4秒到达，再用4秒返回**；其他五关节保持。夹爪单独测试：**总开度50mm → 闭合指令3秒 → 总开度50mm**。夹爪effort使用官方驱动参数0.5，不能当成经过标定的牛顿值。

## 1. 切换专用驱动

先停止旧PIPER控制节点、官方MoveIt demo及其他控制发布器，避免重复控制CAN。不要停止正在承重的机械臂或随意失能。每个实验终端先执行：

```bash
cd /home/user/workspace/lwx/PIPER_SPAD
export PIPER_SPAD_ROS_DOMAIN_ID=0
export PIPER_SPAD_ROS_LOCALHOST_ONLY=0
```

终端1：

```bash
./environments/run.sh ros -- ros2 launch real_robot/scripts/official_driver.launch.py can_port:=can0
```

它固定夹爪倍率1，auto_enable=false。原有倍率2的驱动不能同时运行。

终端2：

```bash
./environments/run.sh ros -- python real_robot/scripts/run_official_bridge.py \
  --config config/real_robot/unloaded_bridge.json
```

专用实验桥允许接收动作，但启动时不会发运动命令。它使用独立 `/piper_unloaded_arm/...`、`/piper_unloaded_gripper/...` 动作名；完整测量配置仍禁用。驱动速度参数5%，轨迹段限速0.03rad/s。

## 2. 先预览（不运动）

终端3，先设置上面的环境变量：

```bash
./environments/run.sh ros -- python real_robot/scripts/unloaded_experiment.py \
  --stage arm --output runs/unloaded-preview-001
```

读取真实关节，检查驱动倍率及模型限位，保存plan.json。若+3°超限，可加 `--delta-deg -3`。不会自动换方向。

## 3. 现场使能，再单独运行关节实验

**官方使能服务本身会发送闭爪指令**。确认夹爪内无物体、周围无遮挡并准备急停后，由你在现场执行：

```bash
./environments/run.sh ros -- ros2 service call /piper/enable_srv piper_msgs/srv/Enable '{enable_request: true}'
```

然后运行：

```bash
./environments/run.sh ros -- python real_robot/scripts/unloaded_experiment.py \
  --stage arm --execute --output runs/unloaded-arm-001
```

程序显示具体目标，现场输入 `EXECUTE` 后才运动。使能应在这次预览前完成；确认期间如果机械臂被移动，程序拒绝执行，需重新运行。不能让其他控制程序同时发布目标。

## 4. 单独运行夹爪实验

关节往返正常后：

```bash
./environments/run.sh ros -- python real_robot/scripts/unloaded_experiment.py \
  --stage gripper --execute --output runs/unloaded-gripper-001
```

同样输入 `EXECUTE`。闭合计时从动作被接受后开始，不等到夹爪开度为零再计时；3秒后发送张开并检查反馈。该阶段会保持开始时的六关节位置。

两项分别通过后才考虑 `--stage both`。每次换输出目录名，程序不覆盖记录。

## 结果与停止

- `plan.json`：初始位置与具体目标。
- `events.jsonl`：阶段、实际关节反馈与释放时间。
- `summary.json`：PREVIEW_ONLY、COMPLETED或FAILED。

取消/失败会请求取消未完成动作；桥在反馈有效时发送实测位置保持，不会自动回家或自动失能。Ctrl+C是软件取消请求，不代替实体急停；反馈/通信失效时无法保证保持指令送达。不要把ROS进程退出当成电机失能。

空载通过只证明接口与基本动作；不能据此开启未经标定的视觉接触。工具安装、真实场景碰撞和测量位姿仍需后续配置。
