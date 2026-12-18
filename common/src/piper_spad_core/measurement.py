"""ROS 真机和 MuJoCo 共用的同步测量流程。"""
import csv
import numpy as np


def _apply_target_offset(candidate, cfg):
    """在机械臂基坐标系中补偿深度相机的目标点偏差。

    偏置只作用于测量目标点；叶片右边缘点保持视觉测得的位置，随后
    重新计算边缘到目标的方向和右侧接近方向。这样不会改变叶片法向，
    也不会把同一个偏置重复叠加到 TCP 安装偏置上。
    """
    value = cfg.get('target_position_offset_base_m', [0.0, 0.0, 0.0])
    offset = np.asarray(value, dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError('target_position_offset_base_m must be finite [x, y, z]')
    result = dict(candidate)
    point = np.asarray(candidate['position_base_m'], dtype=float) + offset
    result['position_base_m'] = point.tolist()
    edge_value = candidate.get('edge_position_base_m')
    if edge_value is not None:
        edge = np.asarray(edge_value, dtype=float)
        direction = point - edge
        length = np.linalg.norm(direction)
        if length > 1e-9:
            result['edge_to_target_direction_base'] = (direction / length).tolist()
    radial = point.copy(); radial[2] = 0.0
    radius = np.linalg.norm(radial)
    if radius > 1e-9:
        radial /= radius
        result['robot_leaf_radial_unit'] = radial.tolist()
        result['approach_direction_base'] = [-float(radial[1]), float(radial[0]), 0.0]
    result['target_position_offset_base_m'] = offset.tolist()
    return result


def run_measurements(port, count, sleep, readout):
    if type(count) is not int or not 1 <= count <= 100:
        raise ValueError('count must be 1..100')
    used = []
    rejected = []
    successful = 0
    attempts = 0
    # 第一次观测前，在 sleep 姿态做一次夹爪闭合保持测试：闭合 3 秒后
    # 张开，确认夹爪和仪器安装状态正常，再开始接近第一个叶片。
    port.gripper(False)
    port.timed_gripper_press()
    with (port.path / 'measurements.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=[
            'leaf_id', 'value', 'unit', 'source', 'valid_measurement', 'x', 'y', 'z'])
        writer.writeheader()
        stream.flush()
        # 整个批次只做一次 YOLO/深度观测；后续目标直接按检测顺序消费，
        # 避免机械臂运动后重新检测导致目标编号和顺序变化。
        port.current_cycle=1
        observation = port.observe(1)
        detected_candidates = [_apply_target_offset(c, port.cfg)
                               for c in observation['candidates']]
        offset = np.asarray(port.cfg.get('target_position_offset_base_m', [0.0, 0.0, 0.0]), dtype=float)
        if np.linalg.norm(offset) > 0:
            port.event('TARGET_POSITION_OFFSET', frame='base_link', offset_m=offset.tolist())
        while successful < count:
            attempts += 1
            port.current_cycle=successful+1
            candidates = [c for c in detected_candidates if all(
                np.linalg.norm(np.asarray(c['position_base_m']) - p) > .02
                for p in used + rejected)]
            if not candidates:
                # 所有检测目标都已测量或确认无解，结束前仍先回到安全 sleep 姿态。
                port.move_tip(sleep[:3, 3], sleep[:3, :3], 'SLEEP_NO_REACHABLE_TARGET')
                raise RuntimeError(f'All detected leaf targets exhausted; measured {successful}/{count}')
            retreat_distance=port.cfg.get('retreat_distance_m',port.cfg.get('approach_distance_m',.03))
            # Try candidates in order.  A pure IK/orientation failure skips
            # this leaf and continues with the next detected leaf; execution
            # failures after motion starts remain fatal for safety.
            candidate=None;point=None;retreat=None;rotation=None
            for candidate_try in candidates:
                try:
                    point_try=np.asarray(candidate_try['position_base_m'],dtype=float)
                    approach=np.asarray(candidate_try.get('approach_direction_base',[1.,0.,0.]),dtype=float)
                    if approach.shape!=(3,) or not np.isfinite(approach).all() or np.linalg.norm(approach)<1e-8:
                        raise ValueError('Invalid candidate approach direction')
                    approach/=np.linalg.norm(approach)
                    # 预接近点应位于目标沿接近方向的反侧：先从外侧到
                    # retreat，再沿该方向插入 target。目标姿态和目标点本身不变。
                    retreat_try=point_try-retreat_distance*approach
                    port.event('APPROACH_DIRECTION',radial_rule='right_side_quarter_turn_robot_leaf_radial',direction_base=(-approach).tolist(),retreat_position_base=retreat_try.tolist())
                    if port.cfg.get('tool_orientation') in ('leaf_normal_xz','leaf_normal_radial_orthogonal'):
                        rotation_try=port.select_orientation(point_try,retreat_try,candidate_try['normal_base'],candidate_try.get('edge_to_target_direction_base'),candidate_try.get('edge_position_base_m'),candidate_try.get('detection_index'))
                    else:
                        rotation_try=sleep[:3,:3];port.environment(point_try)
                    candidate,point,retreat,rotation=candidate_try,point_try,retreat_try,rotation_try
                    break
                except Exception as exc:
                    if 'orientation' not in str(exc).lower() and 'ik' not in str(exc).lower():
                        raise
                    # 记录本次候选，避免下一轮反复尝试同一个无解目标。
                    rejected.append(point_try.copy())
                    port.event('TARGET_SKIPPED',leaf_id=candidate_try.get('id'),reason=str(exc))
            if candidate is None:
                port.event('NO_REACHABLE_TARGET_IN_OBSERVATION',usable_candidates=len(candidates),
                           successful_count=successful,requested_count=count)
                port.move_tip(sleep[:3, 3], sleep[:3, :3], 'SLEEP_NO_REACHABLE_TARGET')
                raise RuntimeError(f'No IK solution for remaining {len(candidates)} detected targets; measured {successful}/{count}')
            try:
                # First move to the right-side 3 cm pre-approach point, then
                # make the short insertion to the measured target point.
                port.move_tip(retreat, rotation, 'APPROACH')
                port.move_tip(point, rotation, 'INSERT')
                port.timed_gripper_press()  # close command -> 3 s -> open and verify
                port.move_tip(retreat, rotation, 'RETREAT')
                port.environment()
                port.move_tip(readout[:3, 3], readout[:3, :3], 'READOUT')
                # The real backend blocks here until the readout camera/OCR
                # confirms one numeric value; simulation keeps its explicit
                # debug reading adapter.
                reading = port.read_result()
                successful += 1
                row = dict(leaf_id=f'leaf-{successful:03d}', x=point[0], y=point[1], z=point[2], **reading)
                writer.writerow(row)
                stream.flush()
                port.rows.append(row)
                used.append(point)
                port.event('SAVE', row=row, successful_count=successful, requested_count=count)
            except Exception as exc:
                port.event('TARGET_FAILED', error=str(exc))
                raise
    # 某些 readout 姿态回到 sleep 时会经过相机或支架。开启该选项后，
    # 先以 readout 关节目标为基准让 joint1 偏转一小段，再执行原 sleep。
    return_cfg = port.cfg.get('readout_to_sleep_via_joint1_offset', {})
    if return_cfg.get('enabled', False):
        delta = float(return_cfg.get('joint1_delta_rad', -0.5))
        mover = getattr(port, 'move_joint_offset_from_named', None)
        if mover is None:
            raise RuntimeError('readout_to_sleep_via_joint1_offset requires named-joint control')
        port.event('READOUT_CLEARANCE_BEFORE_SLEEP', base='readout', joint1_delta_rad=delta)
        mover('readout', delta, 'READOUT_CLEARANCE_BEFORE_SLEEP')
    port.move_tip(sleep[:3, 3], sleep[:3, :3], 'SLEEP')
    return successful
