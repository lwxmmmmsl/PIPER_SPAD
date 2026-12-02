#!/usr/bin/env python3
"""Explicitly configured official driver bridge; never enables CAN/motors."""
import argparse
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2/src'))
from piper_spad_ros.official_bridge import main
if __name__=='__main__':
    # The bridge never touches CAN or motor enable; it only translates actions.
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',default=str(ROOT/'config/real_robot/official_bridge.json'))
    args=p.parse_args();main(args.config)
