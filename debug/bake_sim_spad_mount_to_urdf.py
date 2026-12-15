#!/usr/bin/env python3
"""把当前 MuJoCo 场景中的 SPAD 安装变换写入右指 URDF。

用途：
    MuJoCo 的自动贴合结果最终位于 ``link7 -> spad_body`` 的 body 位姿中。
    本脚本读取这个实际位姿，写入 ``robot_right.urdf`` 的
    ``spad_body_fixed`` 固定关节。这样右指配置中的额外平移和旋转可以归零，
    真机 URDF 与当前仿真装配使用同一组安装变换。

重要：运行前必须先把 active_variant 设为 right，并重新执行
``mujoco/prepare_measurement.sh``，否则读取到的可能是左指场景。
"""
import argparse
import json
import shutil
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]


def find_body_parent(body, wanted, parent=None):
    """递归寻找 body 的直接父节点名称。"""
    if body.get("name") == wanted:
        return parent
    for child in body.findall("body"):
        found = find_body_parent(child, wanted, body.get("name"))
        if found is not None:
            return found
    return None


def fmt(values):
    return " ".join(f"{float(v):.12g}" for v in values)


def backup(path, stamp):
    target = path.with_name(path.name + f".bak-{stamp}")
    shutil.copy2(path, target)
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    installation_data = json.loads((ROOT / "config/robot_installation.json").read_text())
    variant = installation_data.get("active_variant", "left")
    parser.add_argument("--scene", type=Path, default=ROOT / f"mujoco/models/measurement/{variant}/scene.xml",
                        help="已生成的 MuJoCo 场景 XML")
    parser.add_argument("--urdf", type=Path, default=ROOT / f"assets/robots/piper_spad/robot_{variant}.urdf",
                        help="要写入当前 active_variant 的 URDF")
    parser.add_argument("--config", type=Path, default=ROOT / "config/robot_installation.json",
                        help="统一安装配置")
    parser.add_argument("--write-config", action="store_true",
                        help="同时将 right 的两个额外变换参数清零")
    args = parser.parse_args()

    scene_path = args.scene.expanduser().resolve()
    urdf_path = args.urdf.expanduser().resolve()
    config_path = args.config.expanduser().resolve()
    for path in (scene_path, urdf_path, config_path):
        if not path.is_file():
            raise FileNotFoundError(path)

    scene = ET.parse(scene_path)
    root = scene.getroot()
    spad = root.find(".//body[@name='spad_body']")
    if spad is None:
        raise RuntimeError("场景中找不到 body name='spad_body'")
    # 生成的场景可能包含植物 worldbody 和机器人 worldbody，不能只用
    # root.find("worldbody") 取第一个节点。
    parents = [find_body_parent(world, "spad_body") for world in root.findall("worldbody")]
    parent = next((value for value in parents if value is not None), None)
    expected_parent = installation_data["variants"][variant]["parent_link"]
    if parent != expected_parent:
        raise RuntimeError(
            f"当前场景的 spad_body 直接父节点是 {parent!r}，不是 {expected_parent}；"
            "请确认 active_variant 与场景目录一致后重新 prepare_measurement。"
        )

    # MuJoCo XML 使用 wxyz；URDF origin 使用 xyz + rpy，均为父坐标系下的变换。
    position = np.fromstring(spad.get("pos", "0 0 0"), sep=" ", dtype=float)
    quat_wxyz = np.fromstring(spad.get("quat", "1 0 0 0"), sep=" ", dtype=float)
    if position.shape != (3,) or quat_wxyz.shape != (4,):
        raise ValueError("spad_body 的 pos/quat 格式错误")
    rotation = Rotation.from_quat(quat_wxyz[[1, 2, 3, 0]])
    rpy = rotation.as_euler("xyz")

    urdf = ET.parse(urdf_path)
    joint = urdf.getroot().find("joint[@name='spad_body_fixed']")
    if joint is None:
        raise RuntimeError("URDF 中找不到 joint name='spad_body_fixed'")
    joint.find("parent").set("link", expected_parent)
    origin = joint.find("origin")
    if origin is None:
        origin = ET.SubElement(joint, "origin")
    origin.set("xyz", fmt(position))
    origin.set("rpy", fmt(rpy))

    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    backup_urdf = backup(urdf_path, stamp)
    ET.indent(urdf, space="  ")
    urdf.write(urdf_path, encoding="utf-8", xml_declaration=True)

    result = {
        "scene": str(scene_path),
        "urdf": str(urdf_path),
        "parent_link": expected_parent,
        "spad_body_position_m": position.tolist(),
        "spad_body_rotation_rpy_rad": rpy.tolist(),
        "urdf_backup": str(backup_urdf),
    }

    if args.write_config:
        data = json.loads(config_path.read_text())
        selected = data.get("variants", {}).get(variant)
        if selected is None:
            raise RuntimeError(f"robot_installation.json 中找不到 {variant} 变体")
        backup_config = backup(config_path, stamp)
        selected["mount_translation_m"] = [0.0, 0.0, 0.0]
        selected["gripper_base_transform_rpy_deg"] = [0.0, 0.0, 0.0]
        config_path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
        result["config"] = str(config_path)
        result["config_backup"] = str(backup_config)

    report = ROOT / "debug" / "baked_sim_spad_mount.json"
    report.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print(f"已写入报告: {report}")


if __name__ == "__main__":
    main()
