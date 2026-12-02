#!/usr/bin/env python3
"""One-terminal measurement: optional MoveIt or official direct end-pose control."""
import argparse,json,sys,os,signal,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
for folder in ('common/src','ros2/src'):sys.path.insert(0,str(ROOT/folder))
from piper_spad_ros.real_backend import RealRun,validate_deployment


def stop_control(process):
    # Only the process group created by this invocation, never the external driver.
    for sig,timeout in ((signal.SIGINT,10),(signal.SIGTERM,5),(signal.SIGKILL,3)):
        try:os.killpg(process.pid,sig)
        except ProcessLookupError:break
        try:process.wait(timeout=timeout);break
        except subprocess.TimeoutExpired:continue


def main():
    # This script owns only the project MoveIt/bridge process.  The camera and
    # official Piper driver must already be running in the other terminals.
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,default=ROOT/'config/real_robot/measurement.json')
    p.add_argument('--output',type=Path);p.add_argument('--count',type=int,default=1)
    p.add_argument('--check',action='store_true')
    p.add_argument('--external-control',action='store_true',help='Use already-running MoveIt/bridge instead of starting them')
    p.add_argument('--direct-position',action='store_true',help='Use official /pos_cmd and /end_pose_stamped; do not start MoveIt or bridge')
    a=p.parse_args()
    if not 1<=a.count<=100:p.error('count must be 1..100')
    cfg=json.loads(a.config.read_text())
    try:
        validate_deployment(cfg)
        if a.check:
            print('Deployment configuration complete; hardware has not been tested');return 0
        if not a.output:p.error('--output is required')
        output=a.output.resolve();control=None;log=None;run=None
        # Resolve relative configuration paths against the project, not launch's cwd.
        for key in ('robot_urdf','robot_srdf','bridge_config'):
            cfg[key]=str((ROOT/Path(cfg[key])).resolve())
        bridge=json.loads(Path(cfg['bridge_config']).read_text())
        if not a.external_control and not a.direct_position:
            # Measurement's explicit execution authorization also controls its owned bridge.
            # Verification flags are not changed or inferred here.
            bridge.update(execution_enabled=cfg['execution_enabled'],robot_urdf=cfg['robot_urdf'])
        try:
            run=RealRun(cfg,output,direct_position=a.direct_position)
            if not a.external_control and not a.direct_position:
                # Use a per-run bridge file so the run records its exact topics.
                bridge_file=output/'runtime_bridge.json';bridge_file.write_text(json.dumps(bridge,indent=2)+'\n')
                launch_cfg=dict(cfg,bridge_config=str(bridge_file))
                config_file=output/'runtime_measurement.json';config_file.write_text(json.dumps(launch_cfg,indent=2)+'\n')
                log=(output/'control.log').open('w')
                control=subprocess.Popen(['ros2','launch',str(ROOT/'real_robot/scripts/execution.launch.py'),'config:='+str(config_file)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                run.control_process=control
                print('Starting MoveIt and driver bridge; log: '+str(output/'control.log'),flush=True)
            elif a.direct_position:
                # Debug/direct mode deliberately skips MoveIt and publishes the
                # official end-pose topic; it is not the normal real workflow.
                print('Using official /pos_cmd direct end-pose control; MoveIt is disabled',flush=True)
            return run.execute(a.count)
        finally:
            if control is not None:stop_control(control)
            if log is not None:log.close()
            # execute() normally owns ROS cleanup; cover startup exceptions as well.
            import rclpy
            if run is not None and rclpy.ok():run.node.destroy_node();rclpy.shutdown()
    except (ValueError,RuntimeError,OSError) as exc:
        p.exit(2,str(exc)+'\n')
    except KeyboardInterrupt:return 130

if __name__=='__main__':raise SystemExit(main())
