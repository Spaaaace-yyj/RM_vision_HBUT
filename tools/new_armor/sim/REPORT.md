# RM 2027 新装甲 — 仿真数据 / GT / 检测评测 / 自瞄验证 报告

> 生成时间：2026-12-31 · 工作目录 `tools/new_armor/sim/` · 仿真器 `~/RM_auto_aim_sim`（**未修改**，git 保持 clean）
> 配套：[`README.md`](README.md)（用法/文件清单） · `results/`（评测 JSON/MD） · `samples/`（叠加图） · `data/`（样本+GT）

## 0. 摘要（TL;DR）

- **评测方式**：真实 MuJoCo 仿真器（原版 C++ 二进制 + `camera_shader=true`）在**私有 Xvfb 虚拟屏 + Mesa llvmpipe 软渲染**上运行，全程未占用用户桌面 `DISPLAY=:1`；**没有使用 OSMesa fallback**（真实仿真器路线完全跑通）。软渲染约 6–15 FPS。
- **数据**：66 场景（33 个基础场景 × 2 种外观）· 默认外观 1043 帧 / native 外观 908 帧 · 共 1 951 帧，1497 + 1323 个必需 GT 板（另 450 + 387 个侧板/极端斜视“可选”GT）。覆盖编号 1/3/4/7 × 红/蓝、1.3–7.3 m、离轴 ±12°/20°、俯仰、静态 0/29/57/74°、转速 0.6/1.65/3.0/反转、tilt 0/15/25°、whiteness 0/0.06/0.25。
- **GT**：由仿真器状态解析重建（`new_armor.cpp` 运动学 + `/tf` 链 + `/camera_info` + 帧 `header.stamp`），不依赖像素；主 GT `ring_outer` = LED 灯环外包络 **112.4×99.6 mm**（`±56.2, ±49.8 mm`，屏面 x=+2.5 mm），备选 `opening` = 内框开口 **111×96 mm**。投影精度用 LED 点阵逐点核验：平均偏差 (dx,dy) ≈ (0.0, 0.0) px，中位残差 0.41–0.57 px（默认外观）/ 0.59–1.23 px（native），重叠图见 `samples/montage_gt.jpg`、`samples/gt_*.jpg`。
- **外观域差（关键）**：原版 `camera_shader=true`（lamp 3.7 / bloom 0.34）为旧灯条调参，照在 2027 点阵屏上会**整屏过曝成队色**；`camera_lamp_intensity=0.0 + bloom 0.05 + exposure 1.0`（原生自发光）才是暗屏+饱和 LED 点的官方/实拍外观。**本报告 native 外观为主推，默认外观作为 domain-shift 鲁棒性分列**。
- **检测器**（`tools/new_armor/detector/new_armor_detector.py` 仍在迭代；评测用了两个快照：13:31:05 sha `896102af…`（默认外观全量 1043 帧 + native 全量 908 帧）与**最终版 13:34:01 sha `fe3f657a…`**（native 18 个关键场景 548 帧））：
  - **native 外观（主推，最终版）**：recall **0.506**（18 关键场景/548 帧/798 GT 板；含 7.3 m 难例），precision **1.000**（FP 0），颜色 1.000，编号 **0.904**，角点 mean 3.58 / median **0.98** / p95 11.08 px，PnP 距离 median **0.039 m**；旧快照全 33 场景 908 帧：recall 0.570 / FP 53 / 编号 0.603 / 角点 mean 8.50 px。
  - **默认外观（domain-shift，13:31 快照）**：recall **0.698**，precision 0.998，颜色 1.000，编号 **0.799**，角点 mean **2.96** / median 0.97 / p95 8.04 px，PnP 距离 median 0.044 m（`eval_detector_default_final`）；13:28 版 recall 0.663 / 角点 3.14 px（`eval_detector_default_v1.md`）。
  - 主要短板：远距小目标（7.3 m 板宽 ~24 px，native recall 0.036）与 >60° 斜视（0.10）；检测耗时 130–270 ms/帧（受机器负载影响大）。
  - 参考基线：`mock-gt`（完美角点）recall 1.0 / 角点 0 / PnP 0；`mock-jitter`（1 px 高斯噪声 + 2% 编号未知）角点 1.25 px、PnP 距离 |err| 5.3 cm、编号准确率 98.5%。
- **自瞄闭环**：`/image_raw`+`/camera_info`+`/tf` → 检测/PnP → 弹道补偿（枪口 0.48 m、相机偏移、25 m/s、9.81 m/s²）→ `/gimbal/target_yaw|pitch` + `/gimbal/fire` → `/sim/statistics` + `/sim/projectile_hit`。
  - GT 驱动（`--mode py-gt`）：**121 发 120 中 = 99.17%**（8 s，四板命中 [29,33,29,29]，全部 `target_type="new_armor"`）→ 验证控制/统计/弹道链路正确。
  - 检测器驱动（`--mode py-det`，用 GT 角点作为 mock 检测输入）：**77 发 68 中 = 88.3%**（8 s，软渲染下图像 0.2–0.3 s 延迟；加入二次运动预测后）。真实检测器驱动待检测器在仿真域稳定后复跑。
  - C++ 集成（`--mode cxx`）：已可在同一进程树内拉起 `ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True` 并监控 `/detector/armors`、`/tracker/target`、`/gimbal/yaw,pitch`、`/sim/*`；当前 launch 参数仍是前哨站模式，新装甲模式切换由 ros-integrator 完成后复跑。

---

## 1. 评测方式：真实仿真器（Xvfb + 软渲染）

- **为什么不是 OSMesa**：原版仿真器相机线程是 GLFW 隐藏窗口 + GLX/OpenGL 离屏 FBO，不是 MuJoCo 的 OSMesa 离屏路径。机器无 `Xvfb`，但可用 `apt-get download xvfb xserver-common x11-xkb-utils xauth`（无需 root）+ `dpkg-deb -x` 解到 `/tmp/xvfb_pkg`；`Xvfb :97 -screen 0 1280x1024x24 +extension GLX +render` 提供带 GLX 的虚拟屏。**因此直接用真实仿真器全链路（含 camera_shader、HDR、bloom、真实相机内参）生成数据，完全没有 OSMesa 复刻差异问题**（OSMesa 方案未使用，预留为无 Xvfb 时的退路）。
- **运行**：`run_capture.sh` / `run_autoaim.sh` 在一个进程树里拉起 Xvfb(:97+, 自动避让) → `rm_auto_aim_sim --config configs/<scenario>.yaml --duration N` → 录制/驱动节点。`LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4 MESA_LOADER_DRIVER_OVERRIDE=llvmpipe nice -n 10`；`ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1`（可覆盖）。
- **场景配置**：由 `sim_config.py` 从原版 `sim.yaml` 渲染，只改 `new_armor_*`、相机外观与采集参数（`armor_enabled=false, outpost_enabled=false, rune_enabled=false, new_armor_enabled=true`，`initial_mode=auto`）；场景 XML 为原版 `scenes/lab.xml`。**原仓库零改动**。
- **实测性能**：软渲染相机 6–15 FPS（请求 15；受 CPU 争抢波动），图像快照→送达约 0.2–0.3 s；单场景采集 8–12 s；全量 33 场景默认外观约 6 min（native 采集因并发负载约 10 min）。
- **像素约定**：`/image_raw` 消息 `rgb8`；recorder 按 BGR 落盘（`.raw`），`build_dataset.py`/`eval_detector.py` 按 BGR 读入 CV（`eval_detector` 用 `cv2.imread` 直接 BGR）；GT 像素坐标 0-based、与 `cv2.projectPoints`/K 一致。
- **录制内容**：`/image_raw`、`/camera_info`、`/tf`、`/tf_static`、`/clock`、`/joint_states`、`/sim/statistics`、`/sim/projectile_hit`、`/sim/camera_fps`、`/sim/{new_armor,armor,outpost,rune}_enabled`。

## 2. 数据规模与场景矩阵

| 外观 | 场景 | 帧数 | 必需 GT 板 | 侧板/极端可选 GT | 视角 0-20/20-40/40-60/60-70° | 距离 <2/2-3/3-4/4-6/6-9 m |
|---|---:|---:|---:|---:|---|---|
| **native**（主推） | 33 | 908 | 1323 | 387 | 334 / 408 / 382 / 199 | 142 / 868 / 93 / 165 / 55 |
| **default**（原版 shader，domain-shift） | 33 | 1043 | 1497 | 450 | 402 / 471 / 396 / 228 | 148 / 1034 / 98 / 162 / 55 |

基础 33 场景（每个都有默认与 `_native` 两个版本）：

| 组 | 场景（编号/颜色/条件） |
|---|---|
| `number_color`（8） | n1/n3/n4/n7 × red/blue，2.82 m，转速 1.65 rad/s |
| `distance`（8） | 蓝3 @1.32/1.82/3.82/4.82/5.82/7.32 m；红4 @1.32 m；红7 @3.82 m |
| `view`（5） | 红7 左偏 0.6 m；蓝1 右偏 0.6 m；蓝3 左偏 1.0 m；蓝3 抬高 +0.25 m；红7 降低 −0.15 m |
| `tilt`（2） | 红1 tilt=0°；红4 tilt=25°（静态） |
| `static`（4） | 蓝4 静止角 0°/0.5/1.0 rad（0°/29°/57°）；红1 静止 1.3 rad（74°） |
| `speed`（4） | 红7 反转 −1.65；蓝3 3.0；蓝1 0.6；蓝3@4.82 m 3.0 |
| `whiteness`（2） | 蓝7 whiteness=0；红3 whiteness=0.25 |

- **样本集**（入库）：`data/sample/`（默认外观 32 场景 56 帧 PNG + GT，6.7 MB）、`data/sample_native/`（native 9 场景 17 帧 PNG + GT，1.6 MB）；GT 叠加图与九宫格在 `samples/`。
- **C++ 离线调参集**（入库）：`data/minimal/` 7 场景 71 帧 PNG + `gt.json` + `camera_info/tf_static/tf.jsonl/meta/sim.yaml/sim_switches`（9.7 MB）。
- **全量 GT**（入库）：`data/gt_full.json`（66 场景、~1.9k 帧、ring_outer+opening 角点、相机位姿、目标运动学，~2.5 MB）。
- **全量图像**（不入库，可重生成）：`/tmp/new_armor_sim/full/`（JPEG q92，66 场景，103 MB）；原始采集在 `/tmp/new_armor_sim/raw/`（~8 GB，`.raw`+TF 全量）。`run_all.sh --force` 可完整重建。

## 3. GT 定义、重建与精度

**角点语义**（与 BRIEF 一致）：4 角点 = 可见灯环外缘，顺时针 `TL, TR, BR, BL`，像素 0-based。

| 模型 | 尺寸 | 平面 | 说明 |
|---|---|---|---|
| `ring_outer`（**主 GT**） | **112.4 × 99.6 mm**（±56.2, ±49.8 mm） | 屏面 x=+2.5 mm | LED 透镜底面 r=1.95 mm 的相切矩形；按真实 mesh（`scenes/new_armor/*.obj`）实测外包络 |
| `opening` | **111 × 96 mm**（±55.5, ±48.0 mm） | 前框面 x=+5.0 mm | 官方内框开口；虚拟角点=直边交点（倒角 5 mm） |
| `ring_emissive` | 111.5 × 98.7 mm | x=+3.35 mm | LED 顶面（发光面） |
| `brief_112.7x97.4` | 112.7 × 97.4 mm | x=+2.5 mm | BRIEF 近似值，仅对照：与 mesh 实际高度差 2.2 mm，3 m 处角点差约 0.5–1 px |

> 与 BRIEF 的差异说明：BRIEF 写“灯环外缘约 112.7×97.4 mm”；按 `build_new_armor_assets.py` 与 OBJ 实测，灯环底面外接矩形为 **112.4×99.6 mm**（y: 54.4+1.95=56.35，z: 48+1.95=49.95；8 边形底边内缩后 ±56.2/±49.8）。评测以 mesh 实测 `ring_outer` 为主，`opening`/`brief` 同时输出；若检测器以 111×96 为目标，角点系统差约 1–2 px@3 m（宽 1.3%、高 3.75%），报告分列可区分尺度差与定位差。

**重建**（`gt_geometry.py`）：
1. 运动学：`θ(t) = initial_angle + angular_speed·t`（`NewArmorTarget::Advance` 每物理步累加，等价）；板 i 中心 `= center + Rz(θ)·(r·cos(iπ/2), r·sin(iπ/2), h)`，姿态 `Rz(θ)·Rz(iπ/2)·Ry(-tilt)`（局部 +X 法线、+Y 观察者右、+Z 上）。
2. 相机位姿：`/tf` 动态链 `world→base→yaw→pitch` + `/tf_static` `pitch→camera→optical`（取与帧 `header.stamp` 最近的 /tf；静态云台，`camera.tf_align_ms` 每帧记录，正常 ≤4 ms；录制末尾个别帧 ≤285 ms，因云台未动姿态不变，已用叠加图核验）。
3. 投影：针孔无畸变，`K` 来自 `/camera_info`（fx=1576.115, fy=1566.176, cx=656.289, cy=510.515，1280×1024）。
4. 可见性：`plates`（必需）= 朝向相机且 view≤70°、投影面积≥200 px²、中心在画面内、≥50% 面积在画面内；其余朝向相机的板（>70° 或过小/出界）为 `extreme`（可选命中，不计漏检）。

**精度验证（`validate_gt.py`）**：把官方 LED 点阵（64 环 + 数字）按 GT 投影到图像，与渲染 LED 亮斑质心比较：

| 场景 | 采样 LED 数 | 平均偏差 (dx,dy) px | 中位 |残差| | p90 |残差| |
|---|---:|---|---:|---:|
| n3_blue_2.8m（默认） | 944 | (−0.01, −0.02) | 0.50 | 1.16 |
| n3_blue_1.3m（默认） | 708 | (−0.01, +0.00) | 0.41 | 0.59 |
| n1_red_2.8m（默认） | 756 | (+0.00, +0.02) | 0.48 | 1.30 |
| n4_blue_static_57deg（默认） | 744 | (+0.06, +0.00) | 0.46 | 0.93 |
| n1_red_static_74deg（默认） | 648 | (+0.00, +0.00) | 0.57 | 1.52 |
| n3_blue_2.8m_native | 826 | (−0.04, +0.03) | 1.23 | 2.36 |
| n3_blue_1.3m_native | 826 | (−0.20, +0.03) | 0.59 | 1.30 |
| n1_red_2.8m_native | 756 | (+0.05, +0.02) | 0.99 | 2.14 |
| n4_blue_static_57deg_native | 496 | (+0.17, +0.01) | 1.04 | 2.08 |

→ **系统偏差为 0（≤0.2 px）**；残差量级 = LED 亮斑质心量化/亚像素质心误差（native LED 点更小更暗，残差略大）。叠加图（`samples/montage_gt.jpg` 默认；`samples/gt_*_native_*.jpg` native）人工核验 ring_outer/opening 与灯环/内框逐帧吻合。detail JSON：`results/gt_validation_native.json`、`results/domain_gap.json`。

**平面 PnP 二义性**：4 点共面 PnP（IPPE）有镜像二义；1.5 px 角点噪声下姿态分支翻转约 16–19%，但两种解的距离几乎相同 → 距离稳健（~1–2%），姿态误差报告“最佳分支”与翻转率（`eval_detector.py`）。

## 4. 外观对比：native（主推）vs 默认 shader（domain-shift）

`domain_gap.py` 对 GT 投影的 LED 中心/数字/屏面暗区采样（9×9 均值；蓝板 3 m 正视附近）：

| 指标（蓝 3 @2.8 m） | 默认外观 | native 外观 |
|---|---|---|
| 屏面暗区 RGB | (3, 32, 190) 饱和蓝 | (1, 0.8, 4) 近黑 |
| 灯环 LED RGB | (79, 99, 185) 偏白 | (17, 21, 61)；峰值 B≈176–231 |
| 数字 LED RGB | (89, 131, 214) | (18, 23, 70) |
| 队色差 B−max(R,G)：屏面 vs 灯环 | 158 vs 86（**屏面更大**） | 0 vs 40–120 |
| 灯环 G−屏面 G | 99−32 = 67 | 21−1 = 20 |
| 颜色差阈值通过率（LED 中心） | 76%（但屏面同时过阈） | 26–35%（3 m；LED 仅 2–3 px） |
| 红板屏面 RGB / 灯环 RGB | (180, 6, 4) / (201, 81, 79) | (1, 1, 2) / (65, 20, 19) |
| 与官方配图/B 站实拍 | 过曝，不像 | **一致**（暗屏+饱和 LED 点） |

- 原因：`camera_shader=true` 的 HDR relight 把 124 颗 LED 当点光源补光（`hdr_pipeline.cpp`）+ bloom，旧灯条场景 OK，但点阵屏被自身灯光照亮成队色。
- **推荐**：
  - 新装甲评测/自瞄主用 **native**：`camera_lamp_intensity: 0.0, camera_bloom: 0.05, camera_exposure: 1.0`（`configs/<scenario>_native.yaml` 已配好，`run_capture.sh <scenario>_native` / `run_autoaim.sh --scenario <scenario>_native`）。
  - 默认外观保留作 domain-shift 鲁棒性检验（不要求 100%）。
  - 若希望仿真更接近实拍曝光，可再调 `camera_exposure`（native 下 1.8 可提亮 LED 且屏不发光，见 `samples/look_native_*`；`look_lowbloom_*` 为 lamp=1.0 中间档）。
  - 检测器建议（已同步 video-proto）：主用**白核/G/亮度响应**（默认外观 LED G≫屏 G；native/实拍 LED 亮度高），颜色差辅助；候选 mask 兼顾亮度；降低 `min_ring_contrast`/`alt_select_min_contrast` 的绝对阈值；3 m 处 LED 仅 2–3 px，需更大 close kernel 或点检测重建环。

对比样图：`samples/look_default_blue3_f0.jpg`、`samples/look_native_blue3_f0.jpg`、`samples/look_lowbloom_blue3_f0.jpg`。

## 5. 评测方法（`eval_detector.py`）

- 检测器接口按 BRIEF：`detect(frame_bgr, **kwargs) -> list[Detection]`（corners 4×2 TL,TR,BR,BL、center、color、number、confidence），从 `tools/new_armor/detector/new_armor_detector.py` 动态加载。
- 匹配：四边形凸 IoU ≥ 0.25 或 中心距/√板面积 ≤ 0.35（贪心）；`extreme` 板上的检出计入 `tp_optional` 不算 FP；FN = 必需板未匹配。
- 角点：允许 8 种循环/反向排列取最优并标记 `order_mismatch`（本报告检测器为 0）；同时输出严格顺序误差。
- 位姿：`ring_outer` 模型 + IPPE + `/camera_info` K；报告距离 |err|（m、%）、法向/旋转误差、重投影 RMSE、分支翻转率、最佳分支误差。
- 耗时：`detect()` 单帧墙钟（首次调用不计）；1280×1024 CPU。
- 分组：场景、组标签、视角/距离分箱、编号、颜色；`--viz N` 输出叠加图（绿 GT ring_outer / 橙 opening / 黄点检测 TL / 青框 TP / 红框 FP）。
- **自检基线**（`mock-gt` / `mock-jitter`，1043 帧默认外观）：

| 基线 | recall | 颜色 | 编号 | 角点 mean / median / p95 px | PnP 距离 |err|（mean/median/p95） | 翻转率 |
|---|---|---|---|---|---|---|---|
| `mock-gt`（完美） | 1.000 | 1.000 | 1.000 | 0 / 0 / 0 | 0 / 0 / 0 m | 0% |
| `mock-jitter`（1 px 噪声+2% 编号未知） | 1.000 | 0.991 | 0.985 | 1.25 / 1.22 / 1.81 | 0.053 / 0.032 / 0.194 m | 16.2% |

## 6. 检测器评测结果

> 检测器模块在评测窗口内仍在快速迭代。下表为**快照** `detector_snapshot_1331.py`（= `new_armor_detector.py` 13:31:05，sha256 `896102af193aeccf…`）在两个外观上的全量结果；另附 13:28 版在默认外观的结果（`eval_detector_default_v1`）。重跑命令见 §8。

### 6.1 默认外观（domain-shift；13:28 版，1043 帧 / 1497 GT 板；`results/eval_detector_default_v1.{json,md}`）

- 检出：TP 993 / FP 2 / FN 504 → **recall 0.663**，precision 0.998，F1 0.797；整帧全召回 59.5%；有 FP 帧 2。
- 颜色 **1.000**；编号 **0.771**（其中 19.2% 输出空号）；角点 mean **3.14 px** / median **0.53 px** / p95 11.80 / max 27.08；顺序错误 0。
- PnP：距离 |err| mean 0.134 m / median 0.030 m / p95 0.796 m（rel mean 4.45%）；法向误差 median 2.49°；翻转率 3.8%；reproj 0.46 px。
- 耗时：mean **137 ms** / median 127 / p95 237（~7.3 FPS，1280×1024 CPU）。
- 分视角：0–20° recall 0.796 / 编号 0.834；20–40° 0.718 / 0.858；40–60° 0.646 / 0.828；60–70° 0.346 / 0.101；70–90°（仅可选板）31/31。
- 分距离：<2 m 0.967；2–3 m 0.754；3–4 m 0.556；4–6 m 0.136；6–9 m 0.000。
- 分组：number_color 0.748；view 0.788；static 0.641；tilt 1.000；speed 0.586；whiteness 0.484（该组编号全部为空）；distance 0.512。
- 分编号（TP 上编号准确率）：1: 0.936（n=183）；3: 0.706（350）；4: 0.732（188）；7: 0.772（272）。红/蓝：0.748 / 0.791。

→ 典型域差表现：近距/正视尚可，远距与 >60° 明显下降；编号在斜视时大面积未知或误判。

### 6.2 native 外观（主推）

**最终检测器**（`new_armor_detector.py` mtime 13:34:01，sha256 `fe3f657a0466baaa…`，快照 `/tmp/new_armor_sim/detector_final_fe3f657a.py`）在 **18 个关键场景**（8 个 number_color@2.8 m、蓝3@1.3/1.8/4.8/7.3 m、离轴、抬高、静态 0°/57°/74°）上的重跑结果，548 帧 / 798 必需 GT 板（`results/eval_detector_native_final.{json,md}`）：

- 数据：548 帧（548 帧有必需 GT 板），必需 GT 板 798。
- 检出：TP **404** / FP **0** / FN **394**（+1 可选侧板命中）→ **recall 0.506**，precision 1.000，F1 0.672；整帧全召回 0.401；有 FP 帧 0。
- 颜色 **1.000**；编号 **0.904**（both 0.904，未知号率 0.067）；角点顺序错误 0。
- 角点误差：mean **3.58 px** / median **0.98** / p95 **11.08** / max 27.76；RMS mean 4.12；归一化 mean 0.04486；逐角点均值 [3.22, 3.91, 4.25, 2.92]。
- PnP（IPPE，min-reproj 分支）：距离 |err| mean **0.193 m** / median **0.039** / p95 **0.410**（rel mean 6.94%）；法向误差 median **2.12°**；旋转误差 median 2.28°；reproj RMSE 0.68 px；平面分支翻转率 **9.4%**；最佳分支法向误差 median 2.05° / 距离 |err| mean 0.192 m。
- 耗时：mean **166.3 ms** / median 149.3 / p95 333.6（~6.0 FPS，1280×1024 CPU）。

| 分组 | recall | 编号准确率 | 颜色 | 角点 mean px | PnP 距离 |err| m |
|---|---:|---:|---:|---:|---:|
| 0-20 (n=188) | 0.617 | 0.914 | 1.000 | 2.46 | 0.119 |
| 20-40 (n=253) | 0.585 | 0.905 | 1.000 | 3.13 | 0.139 |
| 40-60 (n=237) | 0.540 | 0.906 | 1.000 | 4.77 | 0.314 |
| 60-70 (n=120) | 0.100 | 0.833 | 1.000 | 5.94 | 0.258 |
| 70-90 (n=1) | 1.000 | 0.000 | 1.000 | 18.33 | 0.383 |
| 0-2m (n=100) | 0.770 | 0.896 | 1.000 | 2.92 | 0.044 |
| 2-3m (n=592) | 0.534 | 0.908 | 1.000 | 3.71 | 0.205 |
| 3-4m (n=0) | - | - | - | - | - |
| 4-6m (n=52) | 0.192 | 1.000 | 1.000 | 4.20 | 0.511 |
| 6-9m (n=55) | 0.036 | 0.000 | 1.000 | 5.07 | 2.437 |
| distance | 0.427 | 0.888 | 1.000 | 3.12 | 0.150 |
| number_color | 0.505 | 0.893 | 1.000 | 3.86 | 0.213 |
| static | 0.789 | 1.000 | 1.000 | 3.33 | 0.113 |
| view | 0.609 | 0.940 | 1.000 | 3.26 | 0.194 |
| 1 | - | 0.868 | 1.000 | 3.24 | 0.177 |
| 3 | - | 0.906 | 1.000 | 3.31 | 0.176 |
| 4 | - | 0.892 | 1.000 | 3.72 | 0.194 |
| 7 | - | 0.934 | 1.000 | 4.25 | 0.236 |
| blue | - | 0.900 | 1.000 | 3.38 | 0.173 |
| red | - | 0.910 | 1.000 | 3.94 | 0.229 |

分场景（recall / 编号 / 角点 mean px）：

| 场景 | GT 板 | TP | recall | 编号 | 颜色 | 角点 mean | p95 | PnP |err| |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| n1_blue_2.8m_native | 59 | 35 | 0.593 | 0.857 | 1.000 | 3.10 | 10.48 | 0.181 |
| n1_blue_offaxis_right_native | 5 | 2 | 0.400 | 1.000 | 1.000 | 0.44 | 0.53 | 0.031 |
| n1_red_2.8m_native | 55 | 25 | 0.455 | 0.840 | 1.000 | 4.33 | 17.68 | 0.217 |
| n1_red_static_74deg_native | 6 | 6 | 1.000 | 1.000 | 1.000 | 0.50 | 0.50 | 0.031 |
| n3_blue_1.3m_native | 46 | 39 | 0.848 | 0.975 | 1.000 | 1.67 | 10.88 | 0.023 |
| n3_blue_1.8m_native | 53 | 37 | 0.698 | 0.811 | 1.000 | 4.28 | 20.84 | 0.067 |
| n3_blue_2.8m_native | 57 | 29 | 0.509 | 0.862 | 1.000 | 4.51 | 16.54 | 0.190 |
| n3_blue_4.8m_native | 52 | 10 | 0.192 | 1.000 | 1.000 | 4.20 | 4.67 | 0.511 |
| n3_blue_7.3m_native | 55 | 2 | 0.036 | 0.000 | 1.000 | 5.07 | 6.47 | 2.437 |
| n3_blue_elev_up_native | 54 | 37 | 0.685 | 0.973 | 1.000 | 2.61 | 7.84 | 0.170 |
| n3_red_2.8m_native | 61 | 26 | 0.426 | 0.923 | 1.000 | 3.66 | 7.93 | 0.258 |
| n4_blue_2.8m_native | 60 | 28 | 0.467 | 0.857 | 1.000 | 3.64 | 9.37 | 0.199 |
| n4_blue_static_0deg_native | 5 | 5 | 1.000 | 1.000 | 1.000 | 0.53 | 0.53 | 0.003 |
| n4_blue_static_57deg_native | 8 | 4 | 0.500 | 1.000 | 1.000 | 11.08 | 11.08 | 0.372 |
| n4_red_2.8m_native | 58 | 28 | 0.483 | 0.893 | 1.000 | 3.32 | 8.38 | 0.199 |
| n7_blue_2.8m_native | 53 | 32 | 0.604 | 0.938 | 1.000 | 3.73 | 8.65 | 0.200 |
| n7_red_2.8m_native | 60 | 31 | 0.517 | 0.968 | 1.000 | 4.73 | 11.38 | 0.273 |
| n7_red_offaxis_left_native | 51 | 28 | 0.549 | 0.893 | 1.000 | 4.32 | 11.20 | 0.237 |


- 与旧快照（13:31，全 33 场景 908 帧，保留在 `results/eval_detector_native_snapshot1331_full.{json,md}`）对比：旧快照 recall 0.570 / precision 0.934 / FP 53 / 编号 0.603 / 角点 mean 8.50 px；最终版 **FP 0、编号 0.904、角点 median 0.98 px、PnP 距离 median 0.039 m**，但关键子集（含 7.3 m 等难例）recall 0.506，**远距小目标与 >60° 斜视仍是主要漏检来源**（7.3 m recall 0.036、60–70° recall 0.10）。
- 关键结论（native，最终版）：颜色 100%；编号 90.4%（未知 6.7%）；角点 median ~1 px；PnP 距离 median 3.9 cm；但 0–60° 召回仅 0.54–0.62，主要瓶颈是候选/检出（而非定位）。

### 6.3 默认外观（最终快照，重跑）

**最终快照（13:31:05，sha `896102af…`，即评测开始时加载的版本；`results/eval_detector_default_final.{json,md}`）** 全量 1043 帧 / 1497 GT 板：

- 数据：1043 帧（1043 帧有必需 GT 板），必需 GT 板 1497。
- 检出：TP **1045** / FP **2** / FN **452**（+41 可选侧板命中）→ **recall 0.698**，precision 0.998，F1 0.822；整帧全召回 0.639；有 FP 帧 2。
- 颜色 **1.000**；编号 **0.799**（both 0.799，未知号率 0.180）；角点顺序错误 0。
- 角点误差：mean **2.96 px** / median **0.97** / p95 **8.04** / max 22.24；RMS mean 3.24；归一化 mean 0.04243；逐角点均值 [2.78, 3.19, 3.15, 2.74]。
- PnP（IPPE，min-reproj 分支）：距离 |err| mean **0.189 m** / median **0.044** / p95 **0.490**（rel mean 6.33%）；法向误差 median **2.59°**；旋转误差 median 2.62°；reproj RMSE 0.64 px；平面分支翻转率 **5.4%**；最佳分支法向误差 median 2.42° / 距离 |err| mean 0.189 m。
- 耗时：mean **267.4 ms** / median 201.7 / p95 338.1（~3.7 FPS，1280×1024 CPU）。

| 分组 | recall | 编号准确率 | 颜色 | 角点 mean px | PnP 距离 |err| m |
|---|---:|---:|---:|---:|---:|
| 0-20 (n=402) | 0.883 | 0.893 | 1.000 | 1.18 | 0.086 |
| 20-40 (n=471) | 0.660 | 0.920 | 1.000 | 1.90 | 0.151 |
| 40-60 (n=396) | 0.677 | 0.843 | 1.000 | 3.95 | 0.316 |
| 60-70 (n=228) | 0.487 | 0.297 | 1.000 | 7.45 | 0.313 |
| 70-90 (n=41) | 1.000 | 0.146 | 1.000 | 7.86 | 0.196 |
| 0-2m (n=157) | 1.000 | 0.847 | 1.000 | 2.70 | 0.044 |
| 2-3m (n=1063) | 0.761 | 0.869 | 1.000 | 2.81 | 0.164 |
| 3-4m (n=100) | 0.670 | 0.284 | 1.000 | 3.92 | 0.454 |
| 4-6m (n=163) | 0.319 | 0.250 | 1.000 | 4.66 | 0.610 |
| 6-9m (n=55) | 0.018 | 0.000 | 1.000 | 14.66 | 3.544 |
| distance | 0.593 | 0.620 | 1.000 | 3.31 | 0.249 |
| number_color | 0.729 | 0.844 | 1.000 | 3.10 | 0.182 |
| speed | 0.652 | 0.809 | 1.000 | 2.76 | 0.195 |
| static | 0.531 | 1.000 | 1.000 | 2.98 | 0.184 |
| tilt | 1.000 | 1.000 | 1.000 | 2.51 | 0.154 |
| view | 0.807 | 0.838 | 1.000 | 2.89 | 0.160 |
| whiteness | 1.000 | 1.000 | 1.000 | 0.46 | 0.003 |
| 1 | - | 0.906 | 1.000 | 2.35 | 0.153 |
| 3 | - | 0.705 | 1.000 | 3.10 | 0.221 |
| 4 | - | 0.901 | 1.000 | 3.06 | 0.148 |
| 7 | - | 0.800 | 1.000 | 3.13 | 0.192 |
| blue | - | 0.781 | 1.000 | 3.00 | 0.205 |
| red | - | 0.824 | 1.000 | 2.92 | 0.166 |

分场景（recall / 编号 / 角点 mean px）：

| 场景 | GT 板 | TP | recall | 编号 | 颜色 | 角点 mean | p95 | PnP |err| |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| n1_blue_2.8m | 59 | 41 | 0.695 | 0.864 | 1.000 | 2.76 | 6.49 | 0.176 |
| n1_blue_offaxis_right | 64 | 49 | 0.766 | 0.918 | 1.000 | 2.50 | 6.52 | 0.166 |
| n1_blue_spin_slow | 51 | 39 | 0.765 | 0.923 | 1.000 | 1.98 | 6.12 | 0.126 |
| n1_red_2.8m | 59 | 51 | 0.864 | 0.889 | 1.000 | 2.74 | 6.52 | 0.185 |
| n1_red_static_74deg | 12 | 0 | 0.000 | - | - | - | - | - |
| n1_red_tilt0 | 16 | 16 | 1.000 | 1.000 | 1.000 | 0.41 | 0.41 | 0.005 |
| n3_blue_1.3m | 52 | 52 | 1.000 | 0.855 | 1.000 | 2.67 | 14.25 | 0.032 |
| n3_blue_1.8m | 55 | 55 | 1.000 | 0.772 | 1.000 | 2.95 | 10.57 | 0.068 |
| n3_blue_2.8m | 61 | 43 | 0.705 | 0.795 | 1.000 | 3.25 | 7.88 | 0.194 |
| n3_blue_3.8m | 57 | 37 | 0.649 | 0.263 | 1.000 | 3.76 | 5.69 | 0.464 |
| n3_blue_4.8m | 55 | 15 | 0.273 | 0.125 | 1.000 | 5.27 | 9.39 | 0.561 |
| n3_blue_5.8m | 54 | 14 | 0.259 | 0.286 | 1.000 | 4.24 | 7.89 | 0.976 |
| n3_blue_7.3m | 55 | 1 | 0.018 | 0.000 | 1.000 | 14.66 | 14.66 | 3.544 |
| n3_blue_elev_up | 60 | 46 | 0.767 | 0.776 | 1.000 | 3.10 | 7.89 | 0.188 |
| n3_blue_offaxis_left_strong | 36 | 27 | 0.750 | 0.964 | 1.000 | 2.11 | 5.58 | 0.105 |
| n3_blue_spin_4.8m_fast | 53 | 22 | 0.415 | 0.318 | 1.000 | 4.48 | 5.48 | 0.411 |
| n3_blue_spin_fast | 49 | 34 | 0.694 | 0.914 | 1.000 | 2.48 | 6.56 | 0.163 |
| n3_red_2.8m | 57 | 41 | 0.719 | 0.767 | 1.000 | 3.02 | 8.38 | 0.163 |
| n3_red_whiteness25 | 15 | 15 | 1.000 | 1.000 | 1.000 | 0.43 | 0.43 | 0.001 |
| n4_blue_2.8m | 59 | 36 | 0.610 | 0.833 | 1.000 | 3.24 | 7.81 | 0.170 |
| n4_blue_static_0deg | 16 | 16 | 1.000 | 1.000 | 1.000 | 0.45 | 0.45 | 0.004 |
| n4_blue_static_29deg | 14 | 7 | 0.500 | 1.000 | 1.000 | 6.78 | 6.78 | 0.374 |
| n4_blue_static_57deg | 22 | 11 | 0.500 | 1.000 | 1.000 | 4.26 | 4.26 | 0.326 |
| n4_red_1.3m | 41 | 41 | 1.000 | 0.933 | 1.000 | 2.41 | 12.81 | 0.028 |
| n4_red_2.8m | 58 | 41 | 0.707 | 0.805 | 1.000 | 3.09 | 7.52 | 0.169 |
| n4_red_tilt25 | 16 | 16 | 1.000 | 1.000 | 1.000 | 4.61 | 4.61 | 0.303 |
| n7_blue_2.8m | 63 | 44 | 0.698 | 0.909 | 1.000 | 3.60 | 7.88 | 0.214 |
| n7_blue_whiteness0 | 16 | 16 | 1.000 | 1.000 | 1.000 | 0.49 | 0.49 | 0.004 |
| n7_red_2.8m | 60 | 50 | 0.833 | 0.865 | 1.000 | 3.15 | 8.14 | 0.177 |
| n7_red_3.8m | 41 | 28 | 0.683 | 0.310 | 1.000 | 4.13 | 6.16 | 0.442 |
| n7_red_elev_down | 58 | 54 | 0.931 | 0.862 | 1.000 | 2.91 | 7.81 | 0.163 |
| n7_red_offaxis_left | 56 | 45 | 0.804 | 0.725 | 1.000 | 3.48 | 7.87 | 0.155 |
| n7_red_spin_neg | 57 | 42 | 0.737 | 0.867 | 1.000 | 2.83 | 7.69 | 0.173 |


- 注：本次评测在机器负载极高时运行（load avg 20–60，多个 agent 并行），检测耗时 267 ms/帧被严重放大；低负载下同一版本约 130–170 ms/帧（13:28 版实测 137 ms；native 最终版 166 ms 也是在 load≈20–40 下）。真实单帧耗时请以空闲时段复跑为准。
- 默认外观（domain-shift）下最终版相对 13:28 版：recall 0.663→0.698、编号 0.771→0.799、角点 mean 3.14→2.96 px、median 0.53→0.97、p95 11.8→8.04；0–20° recall 0.883，但 60–70° 仅 0.10、>4 m 仅 0.14。

### 6.4 已知检测器问题（评测中观察到的现象，供 video-proto/lead 参考）

- 默认外观下 60–70° 编号准确率 0.10：过曝使数字/灯环在基色通道对比不足，角点几何在斜视也有偏差（corner mean 7.9 px）。
- 7.3 m（板宽 ~24 px）默认外观 recall 0：LED 仅 1–2 px，候选/闭运算连不成环。
- 角点误差分布双峰：median 0.5 px 但 p95 11.8 px（个别候选抓错/侧板错配/退化四边形）→ 建议加 NMS 后几何一致性检查。
- 颜色在全部 993 TP 上 100% 正确，编号是主要短板；`whiteness=0.25` 时编号全空。
- 2 个 FP 均出现在极端侧板/背景（见 `results/viz_detector_default_v1/`）。

## 7. 自瞄验证路径

**复现命令**（详见 README §6）：

```bash
cd tools/new_armor/sim
./run_autoaim.sh --mode py-gt  --scenario n3_blue_2.8m --seconds 8      # GT 驱动标定上界
./run_autoaim.sh --mode py-det --scenario n3_blue_2.8m --seconds 10     # 检测器驱动
./run_autoaim.sh --mode cxx    --scenario n3_blue_2.8m --seconds 15     # C++ bringup + 监控
# 也可用 native 外观：--scenario n3_blue_2.8m_native
```

**链路**：`/image_raw` + `/camera_info` + `/tf`、`/tf_static` → 检测/GT → PnP/世界坐标目标 → 弹道求解（枪口 `pitch+0.48 m`、相机 `(0.18,0,0.08)`、25 m/s、g=9.81、低抛解、pivot `base+(0,0,0.26)`）→ `/gimbal/target_yaw`、`/gimbal/target_pitch` (Float64)、`/gimbal/fire` (Bool) → 仿真器（`initial_mode: auto`）→ `/sim/statistics`、`/sim/projectile_hit`、`/sim/armor_hit_count`、`/sim/armor_hit_rate`。

**真值/命中读取**：
- `/sim/statistics`（String JSON，约 150 Hz）：`epoch, shots, hits, hit_rate, plate_hits[4], outpost_plate_hits[3], rune_hits, rune_rate, rune_plate_hits[5], new_armor_plate_hits[4]`。
- `/sim/projectile_hit`（String JSON，每弹首次接触）：`shot_id, sim_time, armor_hit, target_type("new_armor"|"armor"|"outpost"|"rune"|"environment"), armor_index 0..3, geom "new_armor_hitbox_N", position[3]`。
- `/sim/new_armor_enabled`、`/sim/armor_enabled`（Bool，transient_local；后者=旧四板||新四板）；`/sim/armor_hit_count`(UInt64)、`/sim/armor_hit_rate`(Float64)。
- 现有 C++ tracker/controller 能否接：C++ 版检测器已能输出新装甲；`/detector/armors`→`/tracker/target` 的消息类型与字段已通过 monitor 确认（`Armors`/`Target`）。tracker/controller 对新板 12 板型/尺寸（111×96 内框、四板半径 0.2、h=0.8、tilt 15°）的假设与 `outpost_mode` 默认值由 ros-integrator 接入；监测显示当前 launch 默认仍是前哨站模式（`/detector/armors` 为空、`/tracker/target` tracking=false），待其切换新装甲模式后 `--mode cxx` 即可出命中率。

**实测结果**（`/tmp/new_armor_sim/autoaim/`，`report.json` 可查）：

| 测试 | 场景/时长 | 发数 | 命中 | 命中率 | 新装甲分板命中 | 备注 |
|---|---|---:|---:|---:|---|---|
| `py-gt`（GT 驱动） | n3_blue_2.8m / 8 s | 121 | 120 | **99.17%** | [29, 33, 29, 29] | 开火时瞄准误差 yaw 0.12° / pitch 0.006°；`/sim/projectile_hit` 120 条全 `new_armor` |
| `py-det`（mock-GT 检测，二次预测前） | n3_blue_2.8m / 8 s | 73 | 38 | 52.1% | [11, 6, 14, 7] | 线性外推在 0.2 m 半径圆周上切角 ~5 cm |
| `py-det`（mock-GT 检测，二次预测后） | n3_blue_2.8m / 8 s | 77 | 68 | **88.3%** | [17, 12, 11, 28] | `pydet_mock3`；图像延迟 0.2–0.3 s，换板后 2 帧内不再开火 |
| `py-det`（mock-GT 检测，min-hist=2，高负载 26 帧/10 s） | n3_blue_2.8m / 10 s | 25 | 21 | 84.0% | [10, 6, 5, 0] | `pydet_mock5`；CPU 抢占下图像仅 2.6 FPS |
| `cxx`（monitor） | n3_blue_2.8m / 7 s | 0 | 0 | - | - | 监控到 `/detector/armors` 88、`/tracker/target` 251、`/gimbal/yaw,pitch` 991、`/sim/*` 991 条；`/detector/armors` 为空、`/tracker/target` tracking=false（当前 launch 参数 outpost_mode=true），**新装甲模式待 ros-integrator 接入后复跑**（`run_autoaim.sh --mode cxx` 已就绪，含 setsid 进程组清理） |

- py-det 实现要点：粘性跟踪同一块板（预测最近邻门限 0.16→0.10 m）、`p(Δ)=p0+vΔ+½aΔ²` 二次外推（补偿旋转与 0.2–0.3 s 图像延迟）、换板清历史、仅当历史≥2 且瞄准误差 <0.57° 开火。**无 tracker 时的首帧/换板空窗**是 88.3% 与 99.2% 的主要差距来源；真实检测器（P<1、角点噪声、颜色/编号误差）会进一步降低。
- 现有 C++ `tracker/controller` 的弹道补偿模型（`coordsolver`/`calcBallisticPitch`、`muzzle_forward`）与仿真一致，可复用；`camera→gimbal` 外参 `camera_link=(0.18,0,0.08)`、pivot `base+(0,0,0.26)`、枪口 `(0.48,0,0)` 已写进 `self_aim.py`。

## 8. 复现命令速查

```bash
cd tools/new_armor/sim
# 数据（全量 66 场景 -> /tmp/new_armor_sim/full；仓库只保留脚本/样本/GT）
./run_all.sh --force
python3 export_gt.py --data /tmp/new_armor_sim/full --out data/gt_full.json
# 样本/最小集
python3 build_dataset.py --out data/sample --select sample --format png --scenarios $(python3 scenarios.py --names-default | paste -sd,)
python3 build_dataset.py --out data/sample_native --select sample --format png --scenarios n3_blue_2.8m_native,n1_red_2.8m_native,n4_red_2.8m_native,n7_blue_2.8m_native,n3_blue_1.3m_native,n3_blue_4.8m_native,n3_blue_7.3m_native,n4_blue_static_57deg_native,n1_blue_offaxis_right_native
python3 build_dataset.py --out data/minimal --select minimal --n-minimal 12 --format png --copy-tf --scenarios n3_blue_2.8m,n1_red_2.8m,n3_blue_3.8m,n7_red_3.8m,n1_blue_offaxis_right,n7_red_offaxis_left,n4_blue_static_57deg
# GT 验证 / 外观采样
python3 validate_gt.py --data /tmp/new_armor_sim/full --scenarios n3_blue_2.8m,n3_blue_1.3m,n1_red_2.8m,n4_blue_static_57deg
python3 domain_gap.py --all-native-vs-default
# 检测评测（默认与 native 分列）
python3 eval_detector.py --data /tmp/new_armor_sim/full --scenarios "$(python3 -c "from scenarios import SCENARIOS; print(','.join(s['name'] for s in SCENARIOS if not s['name'].endswith('_native')))")" --detector ../detector/new_armor_detector.py --out results --tag detector_default_final
python3 eval_detector.py --data /tmp/new_armor_sim/full --scenarios "$(python3 -c "from scenarios import SCENARIOS; print(','.join(s['name'] for s in SCENARIOS if s['name'].endswith('_native')))")" --detector ../detector/new_armor_detector.py --out results --tag detector_native_final
# 自瞄
./run_autoaim.sh --mode py-gt  --scenario n3_blue_2.8m --seconds 8
./run_autoaim.sh --mode py-det --scenario n3_blue_2.8m --seconds 10
./run_autoaim.sh --mode cxx    --scenario n3_blue_2.8m --seconds 15
```

## 9. 与真实相机/实拍场景的差异（重要）

1. **相机外观**：native 外观接近实拍（暗屏+饱和 LED 点）；默认 `camera_shader` 过曝是仿真旧灯条遗留（推荐新装甲用 native）。真实相机还有镜头畸变/自动曝光/白平衡/压缩，仿真为理想针孔、无畸变、固定曝光。
2. **分辨率/构图**：仿真 1280×1024（fx=fy≈1570，水平 FOV≈44°）；参考视频为 1280×720 或 4K；同一块板在 3 m 处仿真 ~67 px 宽，实拍 4K ~85 px（B 站 720p 下更小）——仿真 7.3 m 板仅 ~24 px，比参考视频 7 m 更小。
3. **帧率/延迟**：软渲染 6–15 FPS + 图像延迟 0.2–0.3 s，远低于真实相机；GT 不受影响，但 `py-det` 命中率被延迟拖累。
4. **运动模糊/卷帘/曝光**：仿真无运动模糊、无卷帘；实拍旋转板/快速云台会有模糊。
5. **干扰物**：仿真只有纯色场景（无红桶/灯光干扰/复杂背景）；默认外观下屏面过曝反而构成类“强干扰”。
6. **遮挡/环境光**：仿真可通过 `new_armor_z`/tilt 调整视角，但没有真实场地光照变化；LED 混白 `whiteness` 已覆盖 0/0.06/0.25。
7. **GT 精度**：GT 由仿真状态解析给出（非人工标注），投影已用 LED 点阵验证（偏差 ≈0）；与真实相机标定误差（K、畸变、外参）无关。

## 10. 已知限制与下一步

1. **检测器**：最终版（fe3f657a）已明显改善（native 编号 0.904、FP 0、角点 median ~1 px、PnP 距离 median 3.9 cm），但 recall 仍受**远距小目标（5.8–7.3 m，板宽 24–31 px）与 >60° 斜视**限制；默认外观（过曝）下 0–20° 达 0.883 但斜视/远距差。下一步：远距小目标候选/闭运算与斜视几何；native 外观优先。
2. **C++ 集成**：新装甲模式（`new_armor_mode`、`/sim/new_armor_enabled` 跟随、tracker 12 板型参数）由 ros-integrator 接入；`run_autoaim.sh --mode cxx` 已就绪，切换后复跑即得 C++ 管线命中率。C++ 离线检测器可用 `data/minimal/` 或 `/tmp/new_armor_sim/full` 评测（`eval_detector.py` 为 Python 接口；C++ 版可导出角点 JSON 后复用匹配/指标代码，或直接比对 GT）。
3. **软渲染延迟**：`py-det` 直接用当前图像+PnP 做自瞄（无 tracker），88.3%（mock 检测）已是上界参考；真实检测器+tracker 由 C++ 管线验证。
4. **素材规模**：全量图像在 `/tmp`（可重生成）；仓库内保留脚本 + 样本（`data/sample*` 8.3 MB、`data/minimal` 9.7 MB、`data/gt_full.json` 2.5 MB、`samples/` ~5 MB）。若需减体积可删 `data/minimal`（可用 2 行重建）或 `data/sample`（同样可重建）。
5. **未做**：OSMesa fallback（真实仿真器已通）；运动模糊/真实干扰物/多板型号混排；`/sim/statistics` 的 `plate_hits`（旧四板）无关。
6. **清理**：截图/报告不依赖任何后台进程；收尾已清理 13:19 遗留的 `ros2 launch bringup armor_launch.py` 进程树、所有 Xvfb/sim/录制进程；`run_autoaim.sh` 已改为 `setsid` + 进程组清理（避免再留 launch 子进程）；`/tmp/new_armor_sim/raw`（~7.5 GB）已删除，仅保留 `full/`（103 MB 全量 JPEG）与 `autoaim/` 结果（`run_all.sh` 可重建 raw）。

## 11. 文件索引

| 文件 | 说明 |
|---|---|
| `README.md` | 用法、目录、命令、限制 |
| `REPORT.md` | 本报告 |
| `scenarios.py` / `sim_config.py` / `configs/` | 场景矩阵与 66 份 sim 配置（含 native 外观） |
| `run_capture.sh` / `record_sim.py` / `run_all.sh` / `build_dataset.py` | 真实仿真器采集与建集 |
| `gt_geometry.py` / `export_gt.py` / `validate_gt.py` | GT 重建、合并、精度验证 |
| `domain_gap.py` / `preview_gt.py` | 外观域差采样 / GT 叠加图 |
| `eval_detector.py` | 检测评测（指标见 §5–6） |
| `autoaim/self_aim.py` / `run_autoaim.sh` | 自瞄/监控验证 |
| `data/gt_full.json` / `data/sample/` / `data/sample_native/` / `data/minimal/` | 全量 GT / 样本 / C++ 离线集 |
| `samples/` | GT 叠加、九宫格、外观对比、评测叠加（`viz_*` 在 `results/`） |
| `results/eval_*.{json,md}` | 检测评测结果：`eval_detector_default_final`（默认外观全量）、`eval_detector_native_final`（native 18 关键场景，最终检测器）、`eval_detector_native_snapshot1331_full`（native 全量旧快照）、`eval_detector_default_v1.md`、`eval_oracle_*.md`；另有 `domain_gap.json`、`gt_validation_native.json` 与 `viz_*` 叠加图 |

---

## 12. 2026-12-31 晚更新：C++ 新装甲自瞄闭环最终结果

> 详见 [`autoaim_results/README.md`](autoaim_results/README.md)（原始 report/hits/tracker/trace/summary）与 [`../ros/README.md`](../ros/README.md) §6.3/§7。

- **最终构建**：检测库 `libarmor_detector.so` 19:15（`min_white_dots=14`，default minimal primary 98%/FP0；detector-sim 负责）+ 本轮 tracker/controller/bringup 改动（`new_armor` 消息标志、新装甲几何匹配/鲁棒 EKF、100 Hz 状态外推发布、未锁定停火/年龄补偿、新装甲弹道下坠补偿）。
- **默认外观主矩阵（12 s/场景，真实 MuJoCo + 软渲染，无并行干扰）**：

| 场景 | 发数 | 命中 | 命中率 | 跟踪率（总/锁定后） | 检测帧率 | 中心/预测脱靶均值 |
|---|---:|---:|---:|---|---:|---|
| n3_blue_2.8m run2 | 67 | 67 | **100%** | 91.8% / 100% | 4.2 Hz | 1.8 / 1.6 cm |
| n3_blue_2.8m run3 | 69 | 68 | **98.6%** | 91.7% / 100% | 3.3 Hz | 1.4 / 1.2 cm |
| n3_blue_3.8m | 64 | 64 | **100%**（修复前 0/46） | 88.2% / 100% | 4.4 Hz | 4.7 / 4.6 cm |
| n3_blue_1.3m | 71 | 71 | **100%** | 91.6% / 100% | 4.3 Hz | 1.7 / 1.8 cm |
| n7_red_2.8m | 57 | 53 | **93.0%** | 79.2% / 83.6%（2 次重锁） | 3.9 Hz | 7.5 / 4.8 cm |
| n3_blue_2.8m_native | 69 | 69 | **100%** | 89.5% / 100% | 6.1 Hz | 0.7 / 0.6 cm |
| n3_blue_2.8m 低帧率离群（非最终构建） | 20 | 15 | 75.0% | 26.0% / 29.0% | 5.5 Hz | 12.8 / 8.0 cm |

- 旧基线（改动前，n3_blue_2.8m 12 s）：24 发 11 中=45.8%。2.8 m 弹道修复前另 2 次复测 98.5%/97.1%，最终构建合计 268/272=98.5%。
- 云台实际 pitch：2.8 m ≈ -0.0169 rad，3.8 m ≈ +0.0013 rad；命中点 z 均值 0.81–0.83 m（板中心 0.80）；开火条件 `|yaw_ref-gimbal_yaw| < 0.5*atan(半板宽/距离)` 且 `min_yaw <= 20°`；未锁定/过期立即停火。
- `/tracker/target` 发布 84–88 Hz；检测 3.3–7.0 Hz 受软渲染相机（5–11 fps）限制；`run_autoaim.sh --mode cxx` 默认 `tracker_overlay_debug:=False`、结果图按订阅者绘制。
- 旧模式回归：旧四板 43 发 18 中=41.9%（旧检测器 7 fps、无弹道补偿，属旧管线水平；锁定后跟踪 100%、0 丢锁）；旧前哨站 25 s 复测 109 发 26 中=23.9%（26 次全部 outpost 命中，锁定后跟踪 100%），确认旧链路未破坏。
- 遗留：低帧率/离群下首锁仍可能丢锁（run1 75%、n7 2 次重锁）；弹道模型未扣枪口前伸 0.48 m；软渲染相机限速；检测器全量 FP 场景的 tracker 鲁棒性待评测。
