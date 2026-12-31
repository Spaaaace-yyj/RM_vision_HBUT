# RM 2027 新装甲板检测 — 共享任务简报（Lead 整理，2026-12-31）

## 任务目标（用户原话要点）

- 2027 新装甲板出来了；B 站参考视频已用**纯传统视觉**做好：
  `https://www.bilibili.com/video/BV1sL22zrEkM/`
  （标题《【RM新装甲板】纯传统99.69%正确率0.75像素误差，已速通》；
  描述：边缘版纯传统视觉正确率 99.69%，32 块手工标注板上平均角点误差约 0.75 像素；
  高算力版为自研卷积网络 99.77%/0.76px。作者 Harkerbest / 北师香港浸会大学算法组。）
- 用户自己的测试视频：`/home/twy/下载/rm_pick_test.mp4`（3840×2160，60 fps，48.66 s，2920 帧）。
- **要求**：用传统视觉（不是深度学习）做出类似效果：识别新装甲板、定位四角点、识别颜色/编号；
  **目前不写 tracker**，只做纯视觉检测 detector。可以用用户的 MuJoCo 仿真（已实现新装甲四板）测试自瞄。
- 参考视频已下载 480p 版到 `/tmp/ref480.m4s`（852×480，30 fps，96 s，2850 帧）；
  关键帧抽图见 `tools/new_armor/research/ref_frames/`。

## 新装甲板（官方 2027 点阵屏）关键事实

来源：`~/RM_auto_aim_sim` 的 `src/rm_auto_aim_sim/docs/ARMOR_LAB.md` 第 8 节、
`scenes/new_armor.xml`、`tools/build_new_armor_assets.py`（均按《RoboMaster 2027 制作规范手册 V1.1.0》建模）。

- 外观：**整块点阵屏**，取消旧版两根侧边灯条。外圈 64 颗 LED 灯环 + 内部点阵数字（12 行高、笔画宽 3 颗灯）。
- 机器人编号（官方附录 3）：**1（重装）、3（步兵）、4（步兵）、7（哨兵）**；
  同一机器人 4 块板显示同一编号。红/蓝队色；灯珠可混白（`light_whiteness`）。
- 尺寸：主板体 135×125 mm，四角 45° 倒角 7.5 mm；侧耳总宽 141 mm；总高 136 mm；
  内框开口 111×96 mm（倒角 5 mm → 直边 101 / 86 mm）；点阵屏凹进 2.5 mm；法线上仰 15°。
- LED 矩阵：间距 p=6.4 mm。
  - 外圈灯环 64 颗：上/下直排各 16 颗，x=(i−7.5)p（−48…+48 mm），z=±7.5p=±48 mm；
    左/右直列各 14 颗，x=±8.5p=±54.4 mm，z=(j−6.5)p（±41.6…±3.2 mm）；
    四个倒角各 1 颗过渡灯 (±8.0p, ±7.0p)=(±51.2, ±44.8) mm。
  - 数字灯珠：12 行，z=(5.5−r)p；数字 1/3/4/7 列数分别 6/8/10/8；每板总灯珠 108/118/124/115。
  - 灯罩外半径约 1.95 mm；可见灯环外缘约 112.7×97.4 mm，基本就是内框开口边界。
- 仿真里的新装甲四板：`NEW ARMOR (4 PLATES)` 模块（`new_armor.xml`，4 块板绕 Z 轴旋转，r1/r2=0.2，
  h1/h2=0.8，tilt 15°，角速度 1.65 rad/s）；参数在 `~/RM_auto_aim_sim/src/rm_auto_aim_sim/config/sim.yaml`
  （`new_armor_enabled` 默认 false，`new_armor_number` 3，`new_armor_color` blue 等）。
  文档配图：`~/RM_auto_aim_sim/src/rm_auto_aim_sim/docs/images/new_armor_digits.png`、`new_armor_four_plate.png`。
- 仿真话题：`/sim/new_armor_enabled`（Bool，latched），`/sim/armor_enabled` = 旧四板 || 新四板；
  `/image_raw` 1280×1024，`camera_shader: true`（HDR 灯条补光/Bloom），`/camera_info`，完整 TF。

## 参考视频（B 站）检测效果

- 输入 1280×720，24 mm 镜头，约 2 m / 3 m / 5 m / 7 m 等场景；红 1、红 4、红 7、蓝 3、蓝 4、蓝 7。
- 画面右侧为两个方法（边缘版纯传统 / PlateNet 卷积网络）的同步局部放大检测结果：
  - 绿色四边形连接 4 个角点；**左上角黄色实心点，其余三角点白色实心点**（图例：● 左上角 ○ 其余三角点）。
  - 右下角标签：“红 1 号”“蓝 7 号”等（颜色 + 编号；多板时加 “×2”）。
  - 绿色四边形贴合**灯环外缘 / 内框开口**（不是外壳 135×125 mm 的边；也不是屏幕内数字）。
  - 可能同一帧检测多块板（含较斜的侧板）；极端侧视时边缘版会漏检。
- 底部信息：`24 mm / 约 3 m / 平视`、测试平台、角点误差/正确率等统计。
- 用户视频里：红色 1 号车，前板约 85×75 px（4K 全图），侧板斜视时约 30×60 px；
  背景有红色塑料桶（约 84×78 px，饱和红色，是**强干扰项**，必须靠形状/数字模板拒掉）。

## 现有仓库与可复用资产

- 旧检测器：`src/rm_auto_aim/armor_detector/`（C++，旧双灯条方案，`Detector` + `ArmorDetectorNode`）；
  `PnPSolver` 里旧小装甲板模型是 135×55 mm（灯条端点），不适用于新点阵屏。
- 仿真：`~/RM_auto_aim_sim`（C++/MuJoCo/ROS2，含新装甲四板）；`~/RM_Simulation`（桥接/benchmark）。
- 旧检测流程：`ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True`；
  `/image_raw` → `/detector/armors` → `/armor_tracker` → `/gimbal_controller`。
- 注意：`git status` 当前只有未跟踪的 `.workbuddy/`；当前分支 `outpost_dev`，勿动无关代码。
- 机器：`nvidia-smi` 当前驱动版本不匹配，MuJoCo 只能软渲染；**不要占用用户桌面 DISPLAY=:1 弹窗**。
  `Xvfb` 未安装；有 `Xephyr`、`Xorg`；`~/mujoco_env` 的 Python 有 MuJoCo 3.3.7，但无 cv2/PIL（可写 .npy 给别的 Python 转图）。
  OSMesa 离屏渲染可用（`MUJOCO_GL=osmesa ~/mujoco_env/bin/python`）；默认 framebuffer 640×480，可改场景 offwidth/offheight。
- 默认 `python3` = platformio 环境（cv2 5.0.0 / numpy 2.2.6）；`/usr/bin/python3` = cv2 4.5.4 / numpy 1.21.5（ROS 用）。
- 参考图（可直接看）：`tools/new_armor/research/ref_frames/ref_plate_30.png`、`ref_plate_45.png`、`ref_plate_75.png`、
  `ref_zoom_90` 等；`ref_full_90.png` 有完整布局/图例。

## 建议的检测思路（供参考，不强制）

1. LED 颜色/亮度候选：HSV 或通道差提取红/蓝高亮饱和像素 → 形态学闭运算把点阵连成灯环 → 连通域/轮廓。
2. 候选灯环：外轮廓近似四边形/凸包/四条边；检查内部有暗屏 + 亮点数字；排除实心红桶等干扰。
3. 四角点：先粗定位（凸包/approxPolyDP/最小外接矩形）→ 沿四条边法向做亚像素边缘/梯度搜索 →
   鲁棒直线拟合 → 相邻边求交得到 4 角点；顺序 TL,TR,BR,BL（顺时针）。
4. 透视矫正：用 4 角点 homography 把板内区域拉到正视图；扣掉灯环区域，取内部数字。
5. 数字识别（传统）：官方点阵模板（1/3/4/7）或点阵投影相关/几何特征；输出颜色 + 编号 + 置信度。
6. 输出：角点、中心、颜色、编号、置信度；可视化绿色四边形 + 黄/白角点标记 + “红 1 号”标签。

角点语义统一约定（重要）：
- 检测器输出的 4 角点 = **灯环可见外缘（≈内框开口 111×96 mm）的四角**；
- 做 PnP 时可用官方 111×96 mm 平面（屏幕面 x=+2.5 mm）作为物理尺寸，允许 ~1.5% 尺度差；
- 仿真 GT 同时给出 ring_outer 与 opening 两套，比较时以 ring_outer 为准并注明。

## 分工 / 写作用域（避免冲突）

- `ref-analyst` → `tools/new_armor/research/`：参考视频/官方规格/开源方案梳理，抽取参考视频 overlay 为伪 GT。
- `video-proto` → `tools/new_armor/detector/`：传统视觉检测器 Python 原型 + 实拍视频评测/可视化。
- `sim-harness` → `tools/new_armor/sim/`：仿真数据/GT 生成与检测评测（含新装甲模块）。
- Lead：集成、C++/ROS 接入、文档、最终验收。
- 公共只读参考：`tools/new_armor/BRIEF.md`、`/tmp/ref480.m4s`、`/tmp/rmframes/`。

## 接口约定（原型，供仿真评测复用）

`tools/new_armor/detector/new_armor_detector.py` 提供：

```python
class Detection:
    corners: np.ndarray   # 4x2 float32, TL, TR, BR, BL (image px)
    center: tuple[float, float]
    color: str            # "red" | "blue"
    number: str           # "1" | "3" | "4" | "7" | "" (未知)
    confidence: float     # 0~1
    # 可选：score_num, ring_mask 等

def detect(frame_bgr: np.ndarray, **kwargs) -> list[Detection]: ...
```

以及 CLI：`run_video.py --input ... --output ... --json ...`，支持 `--max-width` 等参数。
仿真评测脚本可直接 import `detect`。
