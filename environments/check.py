"""Read-only environment diagnosis. No CAN, simulation app or model initialization."""
import importlib.util
import importlib.metadata
import json
import os
from pathlib import Path
import sys

profile=os.environ['PIPER_SPAD_PROFILE']
expected=Path(os.environ['PIPER_SPAD_ENV_PREFIX'])
required={'ros':['rclpy','piper_spad_core','piper_sdk'],
          'perception':['ultralytics','torch','cv2','paddle','yaml','trimesh']}[profile]
modules={name:importlib.util.find_spec(name) is not None for name in required}
errors=[]
if Path(sys.prefix).resolve()!=expected.resolve(): errors.append('Unexpected Python prefix')
if not all(modules.values()): errors.append('Missing required modules')
if profile=='ros':
    if sys.version_info[:2]!=(3,10): errors.append('Humble requires system Python 3.10 here')
    if sys.prefix != sys.base_prefix or sys.prefix != '/usr': errors.append('ROS must use system Python without venv')
    if sys.executable != '/usr/bin/python3': errors.append('Unexpected ROS interpreter')
    try:
        import rclpy  # Import only: no rclpy.init(), DDS sockets or hardware.
    except Exception as exc: errors.append('rclpy import failed: '+str(exc))
    if os.environ.get('CONDA_PREFIX') or os.environ.get('VIRTUAL_ENV'): errors.append('Conda leaked into ROS environment')
else:
    if os.environ.get('ROS_DISTRO') or os.environ.get('AMENT_PREFIX_PATH'):
        errors.append('ROS environment leaked into non-ROS profile')
versions={}
for name in ('ultralytics','torch','paddlepaddle','piper_sdk','python-can'):
    try: versions[name]=importlib.metadata.version(name)
    except importlib.metadata.PackageNotFoundError: pass
print(json.dumps({'profile':profile,'python':sys.executable,'prefix':sys.prefix,
                  'base_prefix':sys.base_prefix,'python_version':sys.version.split()[0],
                  'modules':modules,'versions':versions,'ros_distro':os.environ.get('ROS_DISTRO'),
                  'ros_domain_id':os.environ.get('ROS_DOMAIN_ID'),
                  'hardware_started':False,'errors':errors,'state':'PASS' if not errors else 'FAIL'},indent=2))
raise SystemExit(bool(errors))
