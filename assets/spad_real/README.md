# WidowX WX250S + 修薄版 SPAD 直接夹持装配

根据用户反馈，原 SPAD 近似模型过厚，实物可直接放入 WidowX 夹持器。
现已修正独立 SPAD 模型，删除此前的外伸托座、连接块和压头，恢复直接夹持。
原 `widowx_codex`、SO101 项目和下载目录均未修改。

## 查看

```bash
cd "$(git rev-parse --show-toplevel)/assets/spad_real"
./view_isaac.sh
# finger 为单侧位移（米），jaw 为 SPAD 上夹口角度（弧度）
./view_isaac.sh --finger 0.0369 --jaw 0.10
```

- `yl01_thin.urdf`：独立修薄的 SPAD 模型，可单独导入。
- `wx250s_with_spad.urdf`：使用修薄模型的完整装配。
- `assembly.glb` / `assembly_preview.png`：静态装配与局部三视图。
- `mount.json`：厚度、安装参考点与预览角度配置。
- `build.py` / `preview.py`：重新生成模型与预览。

## 本次几何修正

仅对 SPAD 本地 Z（厚度/开合高度方向）使用 `spad_thickness_scale=0.62`；
约 170 mm 的长度与原宽度保持不变。缩放体现在 URDF mesh scale 中，复制的 STL
保留原始几何；查看修薄模型时应打开 URDF 或 assembly.glb，不能仅打开单个原始 STL。
网格、碰撞盒、质心、铰链原点、测量点同步修正。质量保留原估计值，惯量按固定质量
的形状压缩更新，仍不属于实测动力学。

当前预览下，修薄模型上下外表面总厚度约 50.43 mm，测量中心截面的外壳厚度约
46.49 mm。原夹指夹持区域净空间约 55.89 mm，因此有装入余量。
**0.62 是根据模型空间选择的暂定比例，不是对实物厚度的测量结果。**
有实测闭合/张开厚度后应再校准；不能单凭装得下认定外形已精确还原。

右指局部安装点为 `[0.0275, 0.0091, 0] m`，SPAD 底面放到原指内侧，
下夹口随右指一起移动，另一指朝向上夹口。SPAD 长轴与夹指伸出方向垂直。
安装已绕夹持器 Y 轴翻转 180°：仪器本地 +X（测量头前端）朝夹持器 −Z，
机身尾部朝夹持器 +Z；本地 +Y 朝夹持器 −X，厚度轴 +Z 仍朝夹持器 +Y。
对应仿真测量沿夹持器 −Z 接近。此修改用于调整 sleep 附近空间占用，尚不代表全臂碰撞已验证。
WX250S 两指都会平移，右指不是相对于腕部固定不动；预览 wrist_rotate=π/2，
使右指朝下、左指朝上。此处的“固定”指 SPAD 与右指的刚性连接。

## 修改参数

```bash
# 编辑 mount.json 中 spad_thickness_scale 或 anchor_in_gripper_m 后：
/usr/bin/python3 build.py
python3 preview.py
./view_isaac.sh
```

`lower_jaw_anchor_spad_m` 始终填写原模型坐标，生成器会自动应用厚度比例，勿重复缩放。
原夹指网格、行程与关节定义不变；`--finger` 取 0.015..0.03699 m。
已删除旧支架连杆；旧 artifacts/usd 缓存会随输入 URDF 改变而重新转换。

## 验证边界

已验证源文件哈希不变、原关节定义保留，生成三视图检查装配，运行独立 Isaac Lab 加载检查。
净空间和厚度是局部几何尺寸检查，不等于全模型碰撞验证。
预览独立指定原夹指和 SPAD 铰链位置，关闭重力和自碰撞，未模拟接触压合。
不能直接使用原抓取程序的闭合终点；测量点 `spad_measurement_tip` 随右指位移变化。
本次未接入旧规划和控制流程，也未验证接触力、固定夹具、负载或传动行程。

SPAD 来源及近似几何说明见 `SPAD_SOURCE_README.md`。机器人资产来自本机 Interbotix
描述文件，SPAD 由用户提供，本装配不改变其权属。
