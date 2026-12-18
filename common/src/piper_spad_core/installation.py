"""真机和 MuJoCo 共用的 SPAD 安装配置解析。"""
import json
import os
from pathlib import Path


def apply_installation(cfg, root):
    """根据同一份安装配置覆盖 URDF、TCP 偏置和坐标变换字段。"""
    root = Path(root)
    path = Path(cfg.get('installation_config', 'config/robot_installation.json'))
    path = path if path.is_absolute() else root / path
    data = json.loads(path.read_text())
    variants = data.get('variants', {})
    # 环境变量用于一次性生成 left/right 两套仿真模型；普通运行仍使用
    # robot_installation.json 中的 active_variant。
    variant = cfg.get('installation_variant') or os.environ.get('PIPER_SPAD_VARIANT') or data.get('active_variant', 'left')
    if variant not in variants:
        raise ValueError('Unknown active SPAD installation variant: ' + str(variant))
    selected = variants[variant]
    offset = data.get('target_position_offset_base_m', [0.0, 0.0, 0.0])
    if not isinstance(offset, list) or len(offset) != 3 or not all(isinstance(x, (int, float)) for x in offset):
        raise ValueError('target_position_offset_base_m must be a numeric [x, y, z] list')
    cfg['target_position_offset_base_m'] = [float(x) for x in offset]
    return_path = data.get('readout_to_sleep_via_joint1_offset', {})
    if not isinstance(return_path, dict):
        raise ValueError('readout_to_sleep_via_joint1_offset must be an object')
    cfg['readout_to_sleep_via_joint1_offset'] = {
        'enabled': bool(return_path.get('enabled', False)),
        'joint1_delta_rad': float(return_path.get('joint1_delta_rad', -0.5)),
    }
    for key in ('robot_urdf', 'mujoco_mount_config', 'instrument_mount', 'tcp_offset_gripper_base_m', 'gripper_base_transform_rpy_deg', 'mount_translation_m', 'sleep_joint_targets', 'readout_joint_targets'):
        if key not in selected:
            raise ValueError(f'Missing {key} in installation variant {variant}')
    cfg['installation_variant'] = variant
    cfg['robot_urdf'] = selected['robot_urdf']
    cfg['tcp_offset_gripper_base_m'] = list(selected['tcp_offset_gripper_base_m'])
    cfg['named_joint_targets'] = {
        'sleep': dict(selected['sleep_joint_targets']),
        'readout': dict(selected['readout_joint_targets']),
    }
    cfg['mount_translation_m'] = list(selected['mount_translation_m'])
    cfg['gripper_base_transform_rpy_deg'] = list(selected['gripper_base_transform_rpy_deg'])
    cfg['mujoco_mount_config'] = selected['mujoco_mount_config']
    cfg['instrument_mount'] = selected['instrument_mount']
    return cfg
