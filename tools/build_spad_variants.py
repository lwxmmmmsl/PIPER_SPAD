#!/usr/bin/env python3
"""从左指基础 SPAD URDF 生成 left/right 两种安装模型。

原始文件只作为输入，不直接修改。默认变体只把固定关节父链接改为
link7；翻转变体再绕夹爪基座 Z 轴增加 180 度。
"""
import math
import json
import xml.etree.ElementTree as ET
from pathlib import Path

from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "assets/robots/piper_spad/robot_left.urdf"
OUT = ROOT / "assets/robots/piper_spad"


def build(name: str, extra_flip: bool) -> None:
    tree = ET.parse(SOURCE)
    robot = tree.getroot()
    joint = robot.find("joint[@name='spad_body_fixed']")
    if joint is None:
        raise RuntimeError("找不到 spad_body_fixed")
    parent = joint.find("parent")
    origin = joint.find("origin")
    if parent is None or origin is None:
        raise RuntimeError("spad_body_fixed 缺少 parent/origin")

    # left 保留原始 link8；right 使用 PIPER 右指 link7。
    if extra_flip:
        parent.set("link", "link7")
    old = [float(v) for v in origin.get("rpy", "0 0 0").split()]
    if extra_flip:
        rot = Rotation.from_euler("z", math.pi) * Rotation.from_euler("xyz", old)
        old = rot.as_euler("xyz")
    origin.set("rpy", " ".join(f"{float(v):.12g}" for v in old))
    installation = json.loads((ROOT / "config/robot_installation.json").read_text())
    variant = "right" if extra_flip else "left"
    delta = installation["variants"][variant]["mount_translation_m"]
    xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
    origin.set("xyz", " ".join(f"{a + b:.12g}" for a, b in zip(xyz, delta)))
    ET.indent(tree, space="  ")
    path = OUT / name
    tree.write(path, encoding="utf-8", xml_declaration=True)
    print(path)


if __name__ == "__main__":
    # left 模型保持 link8 原始关系；right 模型改为 link7 并翻转 180°。
    build("robot_left.urdf", False)
    build("robot_right.urdf", True)
