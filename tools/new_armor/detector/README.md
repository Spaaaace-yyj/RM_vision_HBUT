# RM 2027 新装甲板检测器 — 纯传统视觉 Python 原型（legacy，可选）

> **注意：运行主路径已改为 C++**：检测/PnP/跟踪/瞄准/视频/ROS 均在 `src/rm_auto_aim/armor_detector/`（`new_armor_offline`、`new_armor_aim_video`、`new_armor_mode`）。
> 本目录 Python 实现仅保留作为离线研究/评测原型（仿真/参考伪 GT 评测脚本仍会调用它），**C++ 自瞄视频与 ROS 运行不依赖 Python**。

> **最终版本**：`new_armor_detector.py` sha256 `fe3f657a0466baaa68f869279690280cde4bb60435df0ec6c8d15c94e14eae60`
> （lead 的全片 4K demo 与 sim-harness 评测均基于此版本）；`run_video.py` sha256 `9555e1df7dae5eff…`。
> 对应参数快照 `params_default.json`、算法/移植文档 `ALGORITHM.md`。

纯 OpenCV + NumPy 实现（**无深度学习、无预训练模型、无 scipy 依赖**），兼容
`/usr/bin/python3`（cv2 4.5.4 / numpy 1.21）与默认 `python3`（cv2 5.0 / numpy 2.2）。
针对 2027 赛季「点阵屏新装甲」：外圈 64 颗 LED 灯环 + 内部 1/3/4/7 点阵数字，红/蓝队色。

## 1. 文件与快速开始

| 文件 | 说明 |
|---|---|
| `new_armor_detector.py` | 检测器核心：`Detection` / `NewArmorDetector` / `detect(frame_bgr, **kwargs)` / `detect_debug()` |
| `run_video.py` | 视频评测 CLI：检测 + 标注视频 + 逐帧 JSON + 汇总指标（支持多进程分片） |
| `params_default.json` | 全部可调参数默认值（可直接用 `--params` 覆盖） |
| `ALGORITHM.md` | 算法步骤、伪代码、关键阈值、C++ 移植要点（给 ros-integrator） |
| `outputs/` | `preview_0-3s_960.mp4`（0–3s 标注预览）、`preview_0-3s.json`、`preview_0-3s_metrics.json`、`frames/`（代表帧 PNG，960×540）；全片 demo 在 `tools/new_armor/demo/` |
| `../../sim/eval_detector.py` | sim-harness 的仿真评测脚本（直接 import 本模块 `detect()`） |

### 1.1 Python 接口（BRIEF 约定，保持稳定）

```python
import sys; sys.path.insert(0, 'tools/new_armor/detector')
from new_armor_detector import detect, NewArmorDetector, Detection

dets = detect(frame_bgr, **param_overrides)   # -> list[Detection]，按 confidence 降序
for d in dets:
    d.corners      # np.ndarray (4,2) float32, TL, TR, BR, BL（原图像素）
    d.center       # (x, y)
    d.color        # "red" | "blue"
    d.number       # "1" | "3" | "4" | "7" | ""（低置信时为空，角点仍输出）
    d.confidence   # 0~1
    d.scores       # dict: ring_contrast, ring_cov, reproj_rms, digit_corr, digit_margin,
                   #       content_scale, content_scale_y, ring_px, halo_px, ...
```

`detect(frame_bgr, **kwargs)` 对任意分辨率鲁棒、不依赖相机内参；`kwargs` 为
`DEFAULT_PARAMS` 的参数覆盖。模块级默认实例首次调用时创建（线程/多进程各自创建即可）。

### 1.2 视频 CLI

```bash
cd tools/new_armor/detector

# 用户 4K 实拍视频：全片（4 进程，720p 标注视频 + JSON + 指标 + 代表帧 PNG）
python3 run_video.py \
  --input /home/twy/下载/rm_pick_test.mp4 \
  --output outputs/demo_rm_pick_test_720p.mp4 \
  --json   outputs/rm_pick_test_detections.json \
  --stats  outputs/metrics.json \
  --out-width 1280 --workers 4 \
  --debug-dir outputs/frames --save-png-times 0,4,10,18,26,34,38,42,46

# 快速预览 / 调试（只跑 0–6s、每 4 帧取 1 帧、960 宽、单进程）
python3 run_video.py --input /home/twy/下载/rm_pick_test.mp4 \
  --output outputs/preview.mp4 --json outputs/preview.json --stats outputs/preview_metrics.json \
  --start 0 --end 6 --stride 4 --out-width 960 --workers 1
```

参数：

| 参数 | 说明 |
|---|---|
| `--input` / `--output` | 输入视频 / 标注视频输出路径（mp4；优先 GStreamer `x264enc`→H.264，失败回退 OpenCV mp4v） |
| `--json` | 逐帧检测 JSON（**角点始终是原图像素坐标**；若 `--max-width` 下采样检测会映射回原图） |
| `--stats` | 汇总指标 JSON（同时打印到终端） |
| `--out-width` | 标注视频宽度（默认 1280，高度按比例；960/1280/1920 可选） |
| `--max-width` | 若 >0 且输入更宽：检测前把帧缩到该宽度（角点仍换算回原图坐标）。默认 0=原分辨率（4K 下亚像素角点最好） |
| `--start` / `--end` | 起止时间（秒，`--end -1` 到结尾） |
| `--stride` | 每 N 帧处理 1 帧（输出视频 fps 自动变为 `fps/stride`，保持时长不变） |
| `--workers` | 检测并行进程数（按帧区间分片，各进程独立打开视频；标注/写视频在主进程顺序完成） |
| `--bitrate` | H.264 码率 kbps（默认 3000；720p 60fps 全片约 20–35MB） |
| `--params` | JSON 参数覆盖文件（例如 `params_default.json` 的修改版） |
| `--debug-dir` / `--save-png-times` | 在指定秒数保存标注 PNG（参考风格代表帧） |
| `--no-video` / `--no-json` / `--no-stats` | 跳过对应输出 |
| `--distractors` / `--no-distractors` | 是否审计 4K 视频中的已知干扰区（红桶、蓝塑料箱、背景红/蓝小物体） |

标注样式对齐参考视频：**绿色四边形**贴合灯环外缘、**左上角黄色实心点**、其余三角白色实心点、
右下角彩色标签「红 1 号 / 蓝 7 号」（PIL + Noto Sans CJK；无字体时回退 `RED 1`），
左上角小字 HUD 显示检测数与时间。

### 1.3 汇总指标（`--stats`）

- `detection`：任意检出帧率、**前板帧率**（`ring_px>=35`）、极端侧板检出数、逐帧检出数直方图
- `false_positives`：已知干扰区（红桶/蓝箱/背景红蓝小物体）命中统计
- `color_number`：颜色/编号计数、前板编号非空率、`1` 号率（用户视频 GT=红 1）
- `corner_jitter`：角点高频抖动（连续跟踪帧二阶差分 RMS/√6，原图像素），前板/侧板分开
- `timing`：单帧耗时 mean/median/p95、吞吐 FPS
- `by_second`：逐秒前板检出率、编号 1 率
- `front_by_size_px`：按前板尺寸分箱的检出数与编号率（近似距离分档）

## 2. 角点语义（重要）

- 输出四角 = **LED 灯环外缘外接矩形** `112.4 × 99.6 mm`（`±56.2 mm × ±49.8 mm`，sim-harness GT
  主语义 `ring_outer`），顺时针 `TL, TR, BR, BL`，`TL` 为装甲板自身左上角（按此顺序拉正后数字正立）。
- 官方内框开口 `111 × 96 mm` 与 `ring_outer` 差约 1.3% 宽 / 3.75% 高；如需 opening 语义把
  输出角点朝中心缩放 `(55.5/56.2, 48.0/49.8)`（或直接对输出角点做各向异性缩放）。
- 实拍 4K 红色 LED 有强 Bloom：颜色通道 50% 亮度边缘（精修四边形）比物理灯环外缘大 ~10–15%
  （4K 约 3–4px/边）。本实现通过「环芯几何」把四边形收缩回物理 `ring_outer`（见 ALGORITHM.md），
  因此在仿真 GT 上角点误差 <1px；参考视频作者 overlay 的绿色框落在亮带内（≈0.91w/0.94h of
  bloom 外接框，lead 标定），即比物理 ring_outer 略大。若要与参考 overlay 完全对齐，可把
  `corner_mode` 保持 `ring_outer` 并加一个 1.05–1.10 的放大系数（本版本未默认启用，
  避免破坏 sim GT / PnP 尺度）。
- 精修定义自洽：每边对同一颜色/亮度响应做 50% 峰值亚像素边缘 → IRLS 直线 → 相邻边求交；
  `reproj_rms` 约 0.2–1.0px（实拍 4K），几何校验失败/边数不足的候选直接丢弃。

## 3. 算法摘要（详见 ALGORITHM.md）

1. **候选**：颜色差 LED mask（红 `R-max(G,B)` / 蓝 `B-max(R,G)`）→ 多尺度闭运算（3/7/13）→
   连通域 → 凸包极值点粗四边形（边长/角度/长宽比筛；不一致时回退 minAreaRect）。
   工作分辨率 max side 1920，原生分辨率精修。
2. **精修**：ROI 内沿四边法向采样响应通道，50% 峰值亚像素外缘 → Huber IRLS 拟合直线 → 求交，迭代 3 次；
   校验角点位移 / 重投影 RMS / 环覆盖 / 边长 / 内角 / 长宽比。
3. **双通道 & 环几何**：对 base（R/蓝用 B）与 alt（G）分别拉正到 225×200 规范视图；
   在 G 上二次精修（白核 LED / sim 默认外观 / 实拍高光都更贴灯环外缘）；
   用左右/上下侧面剖面的峰值（带靠边先验，左右只取中间行、上下只取避开数字的环列）
   测出环芯中心线 → 按物理比例推出 `ring_outer` 矩形 → 用 homography 逆变换映射回原图。
4. **抗干扰**：环带 vs 屏面暗区对比度、队色 R/B 比值、中心 55% 亮像素占比、
   环覆盖、几何一致性；**无编号检测**必须 `geom_valid & ring_cov>=0.78 & contrast>=70 & ring_px>=24`
   （拒红桶/蓝贴纸/背景红蓝物体；极端侧板 11–17px 随之漏检）。
5. **数字识别**：规范视图内取 `D=(resp-bg)/(ring-bg)`，阈值+膨胀取数字连通域（容忍 PWM 条纹/点阵间隙）
   → bbox 合理性检查 → 以环几何为网格先验，在 `s±5%, dx±4px, dy±4px` 内对官方 12 行点阵
   `1/3/4/7` 做 point-biserial 相关（LED 位置处取局部最大值，容忍条纹/模糊）；接收阈值
   `corr>=0.52 & margin>=0.10`，否则输出 `number=""`。`1` 的斜笔+右竖笔与 `7` 区分度在实拍 4K 上
   corr 0.86–0.98 vs 0.2–0.5。
6. **多板/NMS**：同类候选按置信度降序做 bbox IoU 0.25 去重；多板（前板+侧板）同时输出。

## 4. 实测结果

### 4.1 用户 4K 视频（`/home/twy/下载/rm_pick_test.mp4`，3840×2160@60fps，2920 帧，红 1 号）

**全片 4K 官方 demo**（由 lead 用本模块 `detect()` 以 6 进程/stride=2 跑完 1460 帧；输出
`tools/new_armor/demo/rm_pick_test_annotated_720p.mp4` 9.9MB + `rm_pick_test_detections.json` +
`rm_pick_test_metrics.json`，detector sha 与上方一致）：

| 指标 | 数值 |
|---|---|
| 帧检出率（≥1 板） | **99.93%**（1459/1460；唯一空帧 frame 1498，车体出画/极端姿态） |
| 红 1 帧率 | **98.77%**（1442/1460） |
| 多板帧（前板+侧板） | 81 帧（1542 次检出；前板检出尺寸中位 63.2×56.3 px） |
| 颜色/编号 | red 1 = 1483；red 7 = 27（斜视/远帧 1→7 误判，1.7%）；red "" = 29；blue 7 = 1；blue "" = 2 |
| 干扰区（红桶/蓝箱/背景小物体 5 区） | **1 次命中**（frame158 左侧蓝色贴纸误判 blue 7；0.27s 处同款贴纸已由无编号门控拒掉） |
| 置信度 | mean 0.95 / p05 0.865 |
| 角点时间抖动（归一化，lead 统计） | mean 0.226 / p95 0.465；本模块 `--stats` 高频二阶差分估计：前板中位 **0.38 px**、p90 1.36 px、RMS 0.84 px（0–3s 段，stride 3） |
| 单帧耗时（4K 原生，单进程无竞争） | 中位 **325 ms**（mean 353 ms；前板单检 ~280–360 ms，多板 ~450 ms）；6 进程并行按 lead 统计 median 526 ms（受并行竞争影响），全片 stride=2 约 4–6 分钟 |

**`run_video.py` 与 lead demo 一致性核对**：用 `run_video.py` 跑 0–3s（stride=3，60 帧，1 进程，960 宽，
输出 `outputs/preview_0-3s_960.mp4` / `.json` / `_metrics.json`），与 lead 全片 JSON 共有 30 帧：
**30/30 帧 color/number 完全一致，前板红 1 角点平均差 0.0036 px（仅 JSON 舍入）**；指标字段
（帧检出率、前板率、干扰区命中、编号统计、尺寸分箱）计算口径一致。代表帧 PNG 见 `outputs/frames/`。

抽样帧（0/0.27/4/10/18/26/34/38/42/46 s）全部检出前板 `red 1`：confidence 0.87–0.98，
`ring_px` 49–71（0s 56 → 26s 62 → 42s 71），`digit_corr` 0.71–0.98，`reproj_rms` 0.2–1.0px；
0.27s 蓝色圆形贴纸误检已修复（无编号门控）。
已知：车体转向很大时侧板仅 11–17px 宽（≈70° 斜视），参考「边缘版」同样漏检；本版本为避免
蓝贴纸类 FP 也将其过滤（`number==""` 需 `geom_valid & ring_px>=24`），故全片侧板只在
环宽≥24px 的斜视帧（81 帧多板）出现，且斜视帧上 1 可能被判成 7（27 次）。

### 4.2 仿真（`/tmp/new_armor_sim/full/`，1280×1024，真实渲染器 + Bloom）

默认 shader 外观（抽测 12 个场景，每场景 frame_0000）：

| 场景 | GT | 结果 | 角点均值误差 | digit_corr |
|---|---|---|---|---|
| n1_blue_2.8m | blue 1 | blue 1 | 0.4–0.5 px | 0.99 |
| n1_red_2.8m | red 1 | red 1 | 0.5 px | 1.00 |
| n3_blue_2.8m | blue 3 | blue 3 | 0.5 px | 0.99 |
| n3_red_2.8m | red 3 | red 3 | 0.6 px | 1.00 |
| n3_red_whiteness25 | red 3 | red 3 | 0.4 px | 0.85 |
| n3_blue_1.3m | blue 3 | blue 3 | 0.7 px | 0.97 |
| n3_blue_1.8m | blue 3 | blue 3 | 0.4 px | 0.98 |
| n4_red_2.8m | red 4 | red 4 | 0.5 px | 1.00 |
| n4_blue_static_57deg | blue 4 | blue 4 | 0.3 px | 0.98 |
| n7_blue_whiteness0 | blue 7 | blue 7 | 0.5 px | 0.98 |
| n7_red_2.8m | red 7 | red 7 | 0.4 px | 1.00 |
| n3_blue_5.8m / 7.3m | blue 3 | **漏检** | – | – |

耗时（1280×1024）：默认外观 60–170 ms/帧，native/loose 回退 100–250 ms/帧。
`look_lowbloom_blue3_f0.jpg` → blue 3，角点≈default GT；`look_native_blue3_f0.jpg` → blue 3，conf 0.80。
全量 33 场景 1043 帧由 sim-harness 的 `tools/new_armor/sim/eval_detector.py` 评测（结果见其 `results/`）。

### 4.3 参考视频 480p 小目标（`research/ref_gt.json` 187 样本，板宽 22–53px）

- 小目标 recall ≈ 0.6–0.7（loose 回退后），颜色准确率高；**角点误差中位数 ~6–7px**（大板偏差更大），
  远不及参考作者 0.75px（那是 720p 原图手工标注 + 专用小目标流程）。
- 原因：480p 下灯环仅 3–5px 宽、数字笔画 1–2px，环几何/数字模板都接近分辨率极限；
  本版本定位精度主要面向 ≥40px 板（4K 实拍 50–90px、仿真 25–160px）。
- 改进方向：小目标专用预处理（ROI 2× 上采样 + 更松阈值 + 多帧聚合）或仅输出粗四边形。

## 5. 已知局限

1. **远距小目标**：环宽 < ~25px（仿真 ≥5.8m、参考 480p <30px）容易漏检或角点偏差大；
   数字模板在板宽 <~30px 时基本不可辨（输出空编号或错误）。
2. **极端斜视**：yaw ≳65–70° 时环投影宽 10–17px；极难区分于其他红/蓝小物体，按参考边缘版同样漏检；
   `number==""` 门控会直接丢弃这类候选以避免 FP。
3. **白色混灯 / 默认 shader 过曝**：靠 G 通道与 loose 回退支持；whiteness=0.25 仍可正确识别
   （n3_red_whiteness25）；更强的白化或全白灯珠未系统验证。
4. **强 Bloom 下的角点语义**：输出为物理 `ring_outer`；参考视频 overlay 略大（≈1.05–1.10×），
   需要视觉对齐参考时加缩放即可（见 §2）。
5. **角点时间抖动** 未做时序滤波（detector-only，无 tracker）；连续帧二阶差分 RMS 见指标输出，
   典型 0.3–1.2px（前板）。如需更低抖动可加 tracker 或 3 帧中值。
6. **多板同框**：支持多候选 NMS 输出；但多块板相距很近/严重遮挡的场景未在实拍中验证。
7. **数字 1/3/4/7** 之外的编号不支持（官方附录 3 仅 4 种）；点阵模板由官方坐标程序生成
   （见 `DIGIT_PATTERNS`，来自 2027 规范手册附录 3 / `build_new_armor_assets.py`）。

## 6. 调参速查

| 现象 | 参数 |
|---|---|
| 漏检暗屏/稀疏 LED（native、低曝光） | `*_loose` 阈值、`close_kernels_loose`、`edge_min_contrast`、`min_ring_contrast` |
| 误检红桶/蓝贴纸/背景物体 | `no_number_min_contrast`、`no_number_min_ring_px`、`no_number_min_ring_cov`、`max_center_bright_ratio` |
| 数字误判/太低置信 | `digit_accept_corr`、`digit_accept_margin`、`digit_mask_thr`、`digit_pool_xy`、`digit_search_*` |
| 角点尺度/语义 | `corner_mode`（`ring_outer`/`halo`）、`small_plate_px`/`small_plate_corner_scale`、`ring_side_windows` |
| 速度 | `work_max_dim`（候选工作分辨率）、`close_kernels`、`max_candidates_per_color`、`--max-width`/`--workers` |
| 斜视板 | `quad_aspect_min`、`min_side_native`、`min_ring_inlier_frac`、`no_number_min_ring_px` |

参数均可用 `NewArmorDetector(**overrides)` 或 `detect(frame, **overrides)` 覆盖；`params_default.json`
为当前默认值快照。

## 7. 复现命令清单

```bash
cd tools/new_armor/detector
# 1) 单测/抽帧
python3 -c "import cv2; from new_armor_detector import detect; im=cv2.imread('/tmp/x.jpg'); print([d.to_dict() for d in detect(im)])"
# 2) 用户视频预览（0–6s）
python3 run_video.py --input /home/twy/下载/rm_pick_test.mp4 --output outputs/preview.mp4 \
  --json outputs/preview.json --stats outputs/preview_metrics.json --start 0 --end 6 --stride 4 --workers 1
# 3) 用户视频全片（4 进程）
python3 run_video.py --input /home/twy/下载/rm_pick_test.mp4 --output outputs/demo_720p.mp4 \
  --json outputs/detections.json --stats outputs/metrics.json --out-width 1280 --workers 4 \
  --debug-dir outputs/frames --save-png-times 0,4,10,18,26,34,38,42,46
# 3b) 全片 4K 输出已由 lead 生成：tools/new_armor/demo/（同 sha 模块，6 进程，stride=2）
# 4) 仿真评测（sim-harness 脚本）
python3 ../sim/eval_detector.py --data /tmp/new_armor_sim/full --detector new_armor_detector.py --out ../sim/results
# 5) 参考 480p 伪 GT（research/ref_gt.json + 样本图）
#    见 research/eval_ref.py（ref-analyst 提供）或自行遍历 ref_samples/*_inpaint.jpg
```

## 8. 数据与致谢

- 点阵数字/灯环几何：官方《RoboMaster 2027 制作规范手册 V1.1.0》附录 3，经
  `~/RM_auto_aim_sim/tools/build_new_armor_assets.py` 数字化（`DIGIT_PATTERNS`、灯环 64 颗坐标）。
- 仿真 GT：sim-harness `/tmp/new_armor_sim/full/<scenario>/gt.json`（`ring_outer` 主语义）。
- 参考视频伪 GT：ref-analyst `research/ref_gt.json`（187 样本，绿框/角点标定）。
- 用户实拍：`/home/twy/下载/rm_pick_test.mp4`（红 1 号车 + 红桶干扰）。
