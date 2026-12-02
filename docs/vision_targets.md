# 自动根据 RGB-D 寻找叶片

测量入口使用RGB-D → 独立perception执行YOLO → 右半叶片目标附近局部平面 → 相机内外参变换 → 三维目标。无有效目标时停止，不退回固定点。

```bash
DISPLAY=:1 ./mujoco/run_measurement.sh --launch-sim --vision-only --output runs/vision-001
DISPLAY=:1 ./mujoco/run_measurement.sh --launch-sim --count 1 --output runs/measurement-001
```

## 看哪里

每次运行 `runs/<id>/vision/observation-001/` 保存：

- `rgb.png`、`depth_m.npy`、`camera.json`：本次实际观测证据。
- `leaf_mask_*.png`：YOLO 叶片实例掩码。
- `leaves_overlay.png`：绿色覆盖检测区域、红点标识深度候选点、数字为本帧检测序号。
- `leaves.json`：置信度、像素坐标、相机/机器人基坐标的点、法向、拟合误差及拒绝原因。
- `inference.log`：独立推理进程日志。

只有叶片类别参与目标计算，Petiole 被排除。没有有效深度、掩码太窄、点云不足或局部平面误差过大时拒绝该目标。默认置信度 0.4，不会为了得到目标自动降低阈值。

参数在 `config/perception/vision.json`；仿真相机位置在 `mujoco/config/measurement.json`。目标选在图像右侧，并检查目标中心到掩码所有外轮廓和孔洞轮廓的平面距离至少 1 cm。坐标变换来自相机内外参，不能用于真机标定。

## 观测与运动边界

每个测量周期只在 OBSERVE 采集新帧，没有运动后的二次拍照。已测目标按基坐标距离排除（2 cm）；这适用于当前静态植物调试，不代表动态叶片跟踪。

姿态由基坐标 XZ 法向、候选绕法向角及末关节方向偏置共同计算，经 MoveIt 检查目标位姿和测量后的撤离位姿。机械臂直接规划到目标，不执行预接近；测量后沿基坐标 +X 撤离 3 cm。法兰到位误差与有限补偿由真机/仿真共用运动层处理。

无有效目标、规划失败或到位失败均停止，不伪造成功。读数仍是固定调试值，CSV 标记 `valid_measurement=false`。仿真模型安装并非真机标定。

## 验证

```bash
./environments/run.sh perception -- python tests/vision_geometry.py -v
# 也可对已保存的帧离线复现检测：
./environments/run.sh perception -- python tools/detect_rgbd_leaves.py --frame /path/to/camera/initial
```

离线命令会在指定帧目录写掩码及检测结果，重复运行会覆盖这些派生文件；原 RGB/深度不修改。

## 右侧叶片目标与最小边缘间距

“右”明确指原始 RGB 图像的 +u 方向，不是机器人基坐标的 +X，也不是叶柄到叶尖方向。

1. 用掩码像素横坐标的中位数划分左右面积，目标只在图像右侧区域内搜索。
2. 从靠近右侧边缘的位置向完整掩码质心方向搜索；在目标附近的右侧局部有效点拟合平面，法向符号保持朝向相机。局部半径默认 8 像素，深度带宽 0.02 米，至少 20 点；平面残差阈值 3 mm。
3. 将掩码全部轮廓（包括孔洞边界）投影到该局部平面，选择最靠右且目标中心到任意轮廓的平面距离不小于 `minimum_edge_clearance_m` 的有效像素位置。默认最小间距为 **0.01 米**。
4. 目标点、局部平面法向和机器人基坐标变换共同定义测量 6D 位姿；具体工具朝向由运动侧的法向约束和 MoveIt 可达性筛选确定。
5. 若右侧找不到满足边缘间距的点、搜索路径离开掩码、落点没有有效深度，或平面与落点实测深度相差超过 5 mm，则拒绝目标。

目标位置按平面轮廓最短距离约束，不再要求距图像右缘固定 3 cm。位置采用拟合平面上的连续三维点，`pixel_xy` 是其近似整数投影；因此不能要求目标深度严格等于四舍五入后像素的深度。`retreat_distance_m: 0.03` 用于测量后的 +X 撤离距离，与目标边缘间距无关。

输出新增：右半掩码 leaf_right_half_*.png、右侧边缘点、叶片质心、搜索方向、最小边缘距离、目标深度误差。叠加图中右半区域为蓝青色，边缘点青色，质心紫色，目标红色，搜索方向黄色。若几何检查失败，不绘制虚构目标。



## 基坐标 XZ 法向与直接到达目标

先把右半区域拟合的相机法向通过外参旋转到机械臂基坐标，再令 Y=0，并归一化：

```text
n_base_raw = R_base_camera @ n_camera
n_base = normalize([n_base_raw.x, 0, n_base_raw.z])
retreat = target + [retreat_distance_m, 0, 0]
```

法向 XZ 投影接近零时拒绝目标，避免无效归一化。输出 normal_base_raw 保留原始三维法向，normal_base 为投影后的单位向量；不在相机坐标中提前去掉 Y 分量。

机械臂直接规划到叶片目标，不执行目标 +X 侧的预接近动作。测量完成后沿基坐标 +X 偏移 3 cm 撤离，目标和撤离位姿使用相同工具朝向；姿态筛选会先确认这两个端点均可达。撤离方向不由叶片法向决定。



### 局部法向更新验证

先以右半区域中值深度估计 1 cm 内的目标，再在目标附近且仍属于右半掩码的点云上拟合。迭代更新局部窗口，使用 0.5 阻尼避免窗口振荡；最多 24 次，目标像素偏移 ≤0.25 时收敛，否则拒绝。局部残差、深度一致性、掩码内路径和全轮廓最小距离检查均保留，XZ 投影及 +X 侧接近规则不变。

配置 `local_normal_radius_px` 与 `local_normal_depth_band_m` 位于 config/perception/vision.json。半径为像素，不是固定物理半径，后续真机分辨率/工作距离变化时须重新验证。

