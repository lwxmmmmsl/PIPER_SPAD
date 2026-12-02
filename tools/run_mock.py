#!/usr/bin/env python3
"""Run the same production sequence without ROS or hardware; time is virtual."""
import sys,argparse,json
from pathlib import Path
from datetime import datetime
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'common/src'))
from piper_spad_core.measurement import run_measurements
from piper_spad_core.dry_run import DryRunPort
p=argparse.ArgumentParser();p.add_argument('--count',type=int,default=1);p.add_argument('--output',type=Path);a=p.parse_args()
port=DryRunPort(a.output or ROOT/'runs'/datetime.now().strftime('dry-run-%Y%m%d-%H%M%S-%f'))
run_measurements(port,a.count,np.eye(4),np.eye(4))
(port.path/'summary.json').write_text(json.dumps({'state':'COMPLETED','mode':'dry_run','debug_completed_count':len(port.rows),'valid_measurement_count':0,'events':port.events},indent=2)+'\n');print(port.path)
