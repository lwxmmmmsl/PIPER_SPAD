#!/usr/bin/env python3
"""Plan only through MoveIt; never start CAN or enable the arm."""
import argparse,json,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
for sub in ('common/src','ros2/src'):sys.path.insert(0,str(ROOT/sub))
import rclpy
from piper_spad_core.contracts import Pose
from piper_spad_ros.moveit import MoveItMotion
p=argparse.ArgumentParser();p.add_argument('--pose',nargs=7,type=float,required=True,metavar=('X','Y','Z','QW','QX','QY','QZ'))
p.add_argument('--config',type=Path,default=ROOT/'config/real_robot/moveit.json');p.add_argument('--output',type=Path,default=ROOT/'reports/real_moveit_plan.json');a=p.parse_args()
cfg=json.loads(a.config.read_text());pose=Pose(tuple(a.pose[:3]),tuple(a.pose[3:]),cfg['base_frame'])
rclpy.init();node=rclpy.create_node('piper_spad_plan_only',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=cfg.get('use_sim_time',False))]);adapter=MoveItMotion(node,cfg)
report={'state':'failed','plan_only':True,'tool_frame':cfg['tool_frame'],'hardware_started':False}
try:
    if not adapter.client.wait_for_server(timeout_sec=5):raise RuntimeError('MoveGroup unavailable; start planning server first')
    key=adapter.plan(pose);deadline=time.monotonic()+cfg['operation_timeout_s']+5
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.05);state=adapter.poll(key)
        if state!='executing':break
    else:adapter.cancel(key);raise TimeoutError('Planning server did not finish/cancel')
    report['state']=state
    if adapter.last_result:
        from rosidl_runtime_py.convert import message_to_ordereddict
        report['error_code']=adapter.last_result.error_code.val
        report['trajectory']=message_to_ordereddict(adapter.last_result.planned_trajectory)
except Exception as exc:report['error']=str(exc)
finally:
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,indent=2)+'\n')
    node.destroy_node();rclpy.shutdown()
print(json.dumps(report,indent=2));raise SystemExit(0 if report['state']=='planned' else 1)
