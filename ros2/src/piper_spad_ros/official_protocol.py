"""Pure conversion rules for the checked-in official piper_single_ctrl node.

Driver must use gripper_val_mutiple=1. Its gripper feedback/command is TOTAL
opening in metres; model joint7/8 are opposing half openings.
"""
import math
import xml.etree.ElementTree as ET
import numpy as np

ARM = [f'joint{i}' for i in range(1, 7)]
MODEL = ARM + ['joint7', 'joint8']

def normalize_feedback(names, positions):
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('Malformed official JointState')
    q = dict(zip(names, positions))
    values = [q[n] for n in ARM + ['gripper']]
    if not all(math.isfinite(x) for x in values) or not 0 <= values[6] <= .08:
        raise ValueError('Invalid actual feedback')
    return values[:6] + [values[6] / 2, -values[6] / 2]

def command_values(arm, half_opening, speed, effort):
    if len(arm) != 6 or not all(math.isfinite(x) for x in arm):
        raise ValueError('Six finite arm targets required')
    if not math.isfinite(half_opening) or not 0 <= half_opening <= .04:
        raise ValueError('Finger target outside 0..0.04 m')
    if not 1 <= speed <= 100 or not .5 <= effort <= 3:
        raise ValueError('Invalid official speed percentage or effort parameter')
    # Driver reads speed and effort by INDEX 6. Always send the complete vector;
    # missing arm joints otherwise become zero in the official callback.
    return (list(arm) + [2 * half_opening], [0.] * 6 + [float(speed)],
            [0.] * 6 + [float(effort)])

def arm_limits(urdf):
    root = ET.parse(urdf)
    result = []
    for name in ARM:
        limit = root.find(f"joint[@name='{name}']/limit")
        if limit is None: raise ValueError('Missing URDF limit: ' + name)
        lo, hi, vel = (float(limit.get(k)) for k in ('lower', 'upper', 'velocity'))
        if not all(math.isfinite(v) for v in (lo, hi, vel)) or lo >= hi or vel <= 0:
            raise ValueError('Invalid URDF limit: ' + name)
        result.append((lo, hi, vel))
    return np.asarray(result)

def trajectory_samples(names, points, actual, limits, max_speed=.3, start_tolerance=.05, retime=False):
    if len(names) != 6 or set(names) != set(ARM) or not points:
        raise ValueError('Trajectory must contain all six arm joints exactly once')
    order = [names.index(n) for n in ARM]
    ts=[];qs=[]
    for p in points:
        if len(p.positions)!=6: raise ValueError('Invalid trajectory positions')
        t=p.time_from_start.sec+p.time_from_start.nanosec/1e9
        q=np.asarray(p.positions)[order]
        if not np.isfinite(t) or t<0 or (ts and t<=ts[-1]) or not np.isfinite(q).all():
            raise ValueError('Invalid trajectory time/values')
        if np.any(q<limits[:,0]) or np.any(q>limits[:,1]): raise ValueError('URDF joint limit exceeded')
        ts.append(t);qs.append(q)
    if ts[-1]>120: raise ValueError('Trajectory longer than 120 seconds')
    if ts[0]==0:
        if np.max(np.abs(qs[0]-actual))>start_tolerance: raise ValueError('Trajectory start differs from actual state')
    else:ts.insert(0,0.);qs.insert(0,np.asarray(actual))
    if len(ts)<2: raise ValueError('Trajectory needs positive duration')
    speeds=np.abs(np.diff(qs,axis=0)/np.diff(ts)[:,None])
    speed_limit=np.minimum(limits[:,2],max_speed)
    if np.any(speeds>speed_limit+1e-8):
        if not retime: raise ValueError('Trajectory exceeds configured speed')
        # 保留 MoveIt 的路径点，只延长超速分段的时间，遵守官方驱动限速。
        durations=np.diff(ts)
        required=np.max(np.abs(np.diff(qs,axis=0))/speed_limit[None,:],axis=1)
        durations=np.maximum(durations,required)
        ts=np.concatenate(([ts[0]],ts[0]+np.cumsum(durations)))
    return np.asarray(ts),np.asarray(qs)

def interpolate(ts, qs, elapsed):
    return np.asarray([np.interp(elapsed,ts,qs[:,i]) for i in range(6)])
