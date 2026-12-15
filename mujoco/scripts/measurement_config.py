"""MuJoCo 测量配置。

这里集中读取 JSON/YAML、检查关键字段，并把眼在手外标定结果转换为
MuJoCo 相机姿态。其他脚本不再各自解释配置字段。
"""
import argparse
import json
import math
import sys
from pathlib import Path

DEFAULT = Path(__file__).resolve().parents[1] / "config/measurement.json"
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'common/src'))
from piper_spad_core.installation import apply_installation


def _read(path):
    """读取 JSON/YAML 文件，并保证根节点是字典。"""
    path = Path(path).expanduser().resolve()
    if path.suffix.lower() in (".yaml", ".yml"):
        import yaml
        data = yaml.safe_load(path.read_text())
    elif path.suffix.lower() == ".json":
        data = json.loads(path.read_text())
    else:
        raise ValueError("配置文件必须是 JSON 或 YAML")
    if not isinstance(data, dict):
        raise ValueError("配置文件根节点必须是对象")
    return data


def _merge(base, extra):
    """递归合并覆盖配置，允许本地文件只写需要修改的字段。"""
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = value
    return base


def _vec3(value, name):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{name} 必须是长度为 3 的数组")
    if not all(type(x) in (int, float) and math.isfinite(x) for x in value):
        raise ValueError(f"{name} 必须只包含有限数字")


def load_config(path=DEFAULT):
    """读取主配置，并做最基本的范围检查。"""
    path = Path(path).expanduser().resolve()
    cfg = _merge(_read(DEFAULT), _read(path))
    apply_installation(cfg, ROOT)
    cfg["plant"].setdefault("rotation_rpy_deg", [0.0, 0.0, 0.0])
    _vec3(cfg["plant"]["position_m"], "plant.position_m")
    _vec3(cfg["plant"]["rotation_rpy_deg"], "plant.rotation_rpy_deg")
    _vec3(cfg["camera"]["position_m"], "camera.position_m")
    _vec3(cfg["camera"]["look_at_m"], "camera.look_at_m")
    for key, default, arrival in (("planning_position_tolerance_m", .001, "position_tolerance_m"),
                                  ("planning_orientation_tolerance_rad", .005, "orientation_tolerance_rad")):
        value = cfg.get(key, default)
        if not isinstance(value, (int, float)) or not 0 < value < cfg[arrival]:
            raise ValueError(f"{key} 必须是小于到位容差的正数")
    if not 0 < cfg.get("hold_s", 3.0) <= 30:
        raise ValueError("hold_s 必须在 0 到 30 秒之间")
    if not isinstance(cfg.get("normal_rotation_angles_deg", [0]), list):
        raise ValueError("normal_rotation_angles_deg 必须是数组")
    if cfg.get("allow_leaf_contact", False) and not cfg.get("leaf_mesh_nodes"):
        raise ValueError("允许叶片接触时必须指定 leaf_mesh_nodes")
    return cfg


def apply_calibration(cfg, calibration_file):
    """把 T_base_cam 写入仿真相机。"""
    if calibration_file is None:
        return cfg
    import numpy as np
    from scipy.spatial.transform import Rotation
    data = json.loads(Path(calibration_file).expanduser().read_text())
    transform = np.asarray(data["T_base_cam"], dtype=float)
    if transform.shape != (4, 4) or not np.allclose(transform[3], [0, 0, 0, 1]):
        raise ValueError("T_base_cam 必须是 4x4 齐次矩阵")
    # Azure Kinect 光学轴与 MuJoCo 相机轴方向不同，需要翻转 Y、Z 轴。
    rotation = Rotation.from_matrix(transform[:3, :3] @ np.diag([1.0, -1.0, -1.0]))
    cfg["camera"]["position_m"] = transform[:3, 3].tolist()
    cfg["camera"]["quaternion_wxyz"] = rotation.as_quat()[[3, 0, 1, 2]].tolist()
    cfg["camera"]["calibration_file"] = str(Path(calibration_file).expanduser().resolve())
    return cfg


def config_args():
    parser = argparse.ArgumentParser(description="读取 MuJoCo 测量配置")
    parser.add_argument("--config", type=Path, default=DEFAULT)
    parser.add_argument("--calib", type=Path, help="眼在手外标定 result.json")
    args = parser.parse_args()
    return args.config.expanduser().resolve(), apply_calibration(load_config(args.config), args.calib)


def plant_rotation(cfg):
    """返回植物的 XYZ 欧拉角旋转。"""
    from scipy.spatial.transform import Rotation
    return Rotation.from_euler("xyz", cfg["plant"].get("rotation_rpy_deg", [0, 0, 0]), degrees=True)


def plant_points_world(points, cfg):
    """把植物点从模型坐标变换到 MuJoCo 世界坐标。"""
    import numpy as np
    return plant_rotation(cfg).apply(points) + np.asarray(cfg["plant"]["position_m"])
