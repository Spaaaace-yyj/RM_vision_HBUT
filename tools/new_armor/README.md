# RM 2027 新装甲板（点阵屏）纯传统视觉检测器

> **运行路径全部是 C++**（OpenCV，无 DNN/无预训练模型）：`NewArmorDetector` 检测 → `PnPSolver` 位姿 → 跟踪/弹道瞄准 → 视频输出 → ROS2 `armor_detector` 接入。
> 已产出 C++ 自瞄演示视频：`demo/rm_pick_test_aim_720p.mp4`（用 `/home/twy/下载/rm_pick_test.mp4` 跑 检测→跟踪→瞄准→FIRE→模拟云台视角）。
> 按用户要求没有写 tracker 节点、未改现有 tracker/controller 逻辑；ROS 端到端自瞄只是复用现有 tracker 做验证。
> Python 原型保留在 `detector/` 仅作离线研究/评测参考（不参与 C++ 自瞄与 ROS 运行，可按需删除）。

---

## 0. 结论速览

| 测试 | 结果（最终检测器 `fe3f657a…`） |
|---|---|
| **用户 4K 实拍全片**（1460 帧，stride=2，30fps 有效） | 帧检出率 **99.93%**（1459/1460）；红 1 帧率 **98.77%**；81 帧多板；红桶/蓝箱/背景物体 5 个干扰区仅 1 次命中（蓝贴纸→blue 7）；置信度均值 0.95；前板中位 63×56 px；4K 单进程约 0.18–0.33 s/帧（`/usr/bin/python3` 0.18s、平台 Python 0.33s；C++ 95–180 ms/帧），1080p 约 40–80 ms/帧 |
| **仿真默认外观**（1043 帧 / 1497 GT 板，domain-shift） | recall **0.698**、precision 0.998、颜色 **1.000**、编号 0.799、角点均值 **2.96 px**（中位 0.97、p95 8.04）、PnP 距离中位 0.044 m |
| **仿真 native 外观**（主推，18 关键场景 548 帧 / 798 GT 板） | recall **0.506**、precision **1.000**（FP=0）、颜色 **1.000**、编号 **0.904**、角点均值 **3.58 px**（中位 0.98、p95 11.08）、PnP 距离中位 **0.039 m**、法向中位 2.1° |
| **参考视频 480p 伪 GT**（187 样本 / 240 quad，inpaint@4x） | recall **0.396**、颜色 **1.000**、非空编号准确率 **0.879**、角点均值 **5.59 px**（中位 4.96）；5m 场景 recall 0.625；raw（带参考 overlay）0.650（overlay 有“借用”乐观偏差，主口径看 inpaint） |
| **C++ 接入 + 现有 tracker 自瞄**（真实 MuJoCo + 软渲染） | `new_armor_mode` / `/sim/new_armor_enabled` 自动切换正常；tracker `tracking=True`；默认外观 11 发 4 中（36.4%）、native 16 发 8 中（50.0%，全部 `new_armor` 命中）；软渲染仅 1–2 fps 是主要限制。GT 驱动上界 121 发 120 中（99.2%） |
| **C++ 离线检测器**（sim minimal 7 场景，128 GT 板） | primary 66/99=66.7%，颜色 100%，编号 98.6%，FP=0，角点均值 2.03 px（中位 1.18） |
| **C++ 实拍视频检测**（改进后，1s 抽样 49 帧） | 48/49 帧检出红 1（98%）；实拍 38s 角点 73.7×71.2 px、46s 65.2×64.2 px；4K 约 70 ms/帧（~14 fps） |
| **C++ 自瞄视频演示**（全片 1460 帧，stride=2） | 跟踪覆盖 **1266/1460（86.7%）**、FIRE **1160 帧（79.5% 全片 / 91.6% 跟踪帧）**、平均检测 74 ms/帧；输出 720p H.264 15 MB + 逐帧 JSON（`demo/rm_pick_test_aim_720p.mp4`、`rm_pick_test_aim.json`） |

**已知短板**（详见 §5）：① 1↔7 在斜视侧板/远帧会混淆（实拍全片 27/1542，前板稳定）；② 小目标/远距：仿真 ≥5.8 m、参考 480p <~30 px 漏检；③ 极端斜视（>60–70°）主动丢弃以防误检；④ 4K 60fps 实时性不足（建议 1080p 或 ROI/下采样）；⑤ 未做 tracker/时序多数投票，编号抖动和远距漏检需 tracker 补齐。

---

## 1. 2027 新装甲关键规格（检测器依据）

- 点阵屏：**外圈 64 颗 LED 灯环** + 内部 **12 行 × 笔画宽 3 灯**点阵数字；官方编号 **1（重装）/3（步兵）/4（步兵）/7（哨兵）**；红/蓝队色。
- 灯珠间距 6.4 mm；灯环中心线 ±54.4 mm（左右列）/ ±48 mm（上下排）；灯环外包络 **112.4 × 99.6 mm**（mesh 实测；机身 135×125 mm、内框开口 111×96 mm、上仰 15°）。
- **角点语义**：灯环可见外缘（≈内框开口）四角，顺序 **TL, TR, BR, BL**；标注样式对齐参考视频：**绿四边形 + 左上角黄点 + 其余三角白点 + “红 1 号/蓝 7 号”**。
- 参考视频作者（Harkerbest，北师香港浸会大学算法组）标题/简介称：边缘版纯传统视觉正确率 99.69%、32 块手工标注板平均角点误差约 0.75 px（**这些数字不在视频画面里**；画面只有逐帧标签/镜头距离/平台/图例）；其边缘版主要漏斜视侧板（×2 仅 98/2850 帧，PlateNet 1046 帧）。详见 `research/RESEARCH.md`。

---

## 2. 快速开始

### 2.1 C++ 自瞄视频演示（主推，全 C++）

```bash
cd ~/RM_vision_HBUT && source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select armor_detector bringup
source install/setup.bash

# 检测 -> PnP(112.4x99.6) -> 速度跟踪 -> 提前量+弹道下坠 -> 模拟云台限速 -> FIRE + 模拟云台视角
install/armor_detector/lib/armor_detector/new_armor_aim_video \
  --input /home/twy/下载/rm_pick_test.mp4 \
  --output tools/new_armor/demo/rm_pick_test_aim_720p.mp4 \
  --json   tools/new_armor/demo/rm_pick_test_aim.json \
  --out-width 1280 --stride 2

# 只看 36–42s 片段 / 换标定 / 调云台速率
install/armor_detector/lib/armor_detector/new_armor_aim_video --start 36 --end 42 \
  --fx 2304 --fy 2304 --cx 1920 --cy 1080 --gimbal-rate-deg 90 --fire-deg 0.6
```

- 该视频 4K 输入、1280×720@30fps 输出（stride=2，保持 48.66s 时长）；顶层 HUD 显示状态/目标/距离/提前量/云台角/误差，目标上画青色跟踪框、黄色预测提前点、准星；右下角为跟随虚拟云台指向的模拟云台视角。
- **视频无真实云台/相机内参**：默认按 4K 近似针孔 `fx=fy=2304, cx=1920, cy=1080` 做 PnP（距离/角度为近似值，可用 `--fx/--fy/--cx/--cy` 传标定值）；“云台/开火”是按 `--gimbal-rate-deg`、`--bullet-speed`、`--fire-deg` 仿真的效果，不是实车硬件。
- 检测框只画绿框+黄/白角点；跟踪目标高亮青色；编号在 HUD 用稳定多数投票（避免逐帧 1/7 抖动）。
- 另有纯检测离线工具：`new_armor_offline`（图片/目录/视频 → 标注视频 + JSON + 指标，带“红 1 号”中文标签）。

### 2.1b Python 离线原型（legacy，可选；C++ 主路径不依赖）

```bash
cd ~/RM_vision_HBUT/tools/new_armor/detector

# 全片 4K（4 进程，720p H.264 标注视频 + 逐帧 JSON + 指标 + 代表帧）
python3 run_video.py --input /home/twy/下载/rm_pick_test.mp4 \
  --output outputs/demo_720p.mp4 --json outputs/detections.json --stats outputs/metrics.json \
  --out-width 1280 --workers 4 --debug-dir outputs/frames --save-png-times 0,4,10,18,26,34,38,42,46

# 快速预览 0–6s
python3 run_video.py --input /home/twy/下载/rm_pick_test.mp4 --output outputs/preview.mp4 \
  --json outputs/preview.json --stats outputs/preview_metrics.json --start 0 --end 6 --stride 4 --workers 1

# 直接调用接口
python3 - <<'PY'
import sys, cv2; sys.path.insert(0, 'tools/new_armor/detector')
from new_armor_detector import detect
for d in detect(cv2.imread('/tmp/na_frames/f_38.png')):
    print(d.color, d.number, d.confidence, d.corners.tolist())
PY
```

- 接口：`detect(frame_bgr, **params) -> list[Detection]`；`Detection.corners` (4×2, TL/TR/BR/BL, 原图像素)、`center`、`color`、`number`（`"1"/"3"/"4"/"7"/""`）、`confidence`、`scores`。
- 兼容默认 `python3`（cv2 5.0 / numpy 2.2）与 ROS 的 `/usr/bin/python3`（cv2 4.5 / numpy 1.21）。
- 参数快照：`params_default.json`；算法/移植说明：`ALGORITHM.md`；用法/指标/局限：`README.md`。

### 2.2 仿真评测（真实 MuJoCo 新装甲四板）

数据在 `/tmp/new_armor_sim/full`（脚本可重建；仓库内保留 `data/` 样本/GT）；已采集 66 场景 = 33 基础 × 2 外观
（默认 `camera_shader` / `_native` 原生自发光），默认 1043 帧、native 908 帧，GT 主语义 `ring_outer` 112.4×99.6 mm。

```bash
cd ~/RM_vision_HBUT/tools/new_armor/sim

# 数据采集（私有 Xvfb，不占用户桌面；单场景约 8–12s）
./run_capture.sh n3_blue_2.8m_native
./run_all.sh            # 66 场景（默认约 6 min、native 约 10 min，软渲染）

# 检测器评测（分别对默认/native）
python3 eval_detector.py --data /tmp/new_armor_sim/full \
  --scenarios "$(python3 -c "from scenarios import SCENARIOS; print(','.join(s['name'] for s in SCENARIOS if s['name'].endswith('_native')))")" \
  --detector ../detector/new_armor_detector.py --out results --tag detector_native_final --pnp --viz 8
python3 eval_detector.py --data /tmp/new_armor_sim/full --detector ../detector/new_armor_detector.py \
  --out results --tag detector_default_final --pnp --viz 8

# 自瞄闭环（py-gt 为控制/弹道上界；py-det 用检测/GT 驱动；cxx 走 C++ 管线）
./run_autoaim.sh --mode py-gt  --scenario n3_blue_2.8m_native --seconds 8
./run_autoaim.sh --mode py-det --scenario n3_blue_2.8m_native --seconds 10
./run_autoaim.sh --mode cxx    --scenario n3_blue_2.8m_native --seconds 14 --domain 87
```

> **外观域差（重要）**：仿真默认 `camera_shader=true` 的 HDR 补光是为旧灯条调的，照在 2027 点阵屏上会把整屏
> 过曝成饱和队色（蓝屏 RGB≈(3,32,190)，LED 反而偏白）；`camera_lamp_intensity: 0.0 + camera_bloom: 0.05 +
> camera_exposure: 1.0`（native）才是官方配图/B 站实拍的“暗屏 + 饱和 LED 点”。**新装甲评测/自瞄以 native 为主**，
> 默认外观作为 domain-shift 鲁棒性分列；未修改 `~/RM_auto_aim_sim` 仓库，仅用我们自己的 config 覆盖。

### 2.3 ROS2/C++ 接入（`armor_detector` 新装甲模式）

```bash
cd ~/RM_vision_HBUT && source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select armor_detector bringup
source install/setup.bash

# 离线 C++ 工具（图片/目录/视频 → 标注图/视频 + JSON）
install/armor_detector/lib/armor_detector/new_armor_offline \
  --input /home/twy/下载/rm_pick_test.mp4 --max-width 1920 --stride 15 --json /tmp/seg.json

# 仿真：勾选 NEW ARMOR 后 /sim/new_armor_enabled 自动切 NEW_ARMOR
cd tools/new_armor/sim && ./run_autoaim.sh --mode cxx --scenario n3_blue_2.8m_native --seconds 14
# 或手动切：ros2 param set /armor_detector new_armor_mode true
```

- 默认 `new_armor_mode: false`，旧四板/前哨站逻辑与参数未改；`/sim/new_armor_enabled=true` → NEW_ARMOR（旧/新同时开时优先 NEW 并 WARN）。
- 发布：`/detector/armors`（`type="small"`、`number=1/3/4/7`、新 PnP pose 112.4×99.6 mm + yaw）、`/detector/result_img`（绿框+黄/白点+中文标签）、`/detector/marker`。
- 详见 `ros/README.md`（改动/启动/验证结果/旧模式回归/局限）；样例 `ros/samples/`。

---

## 3. 检测算法（纯传统视觉）

1. **双响应图**：颜色超量 `resp = max(R-max(G,B), B-max(R,G))`（实拍饱和 LED）与白核 `white = min(R,G,B)`（仿真/白点灯环）；stric 无带编号检出时自动 loose 阈值 + 大闭运算回退（暗屏/稀疏 LED）。
2. **候选**：多尺度闭运算连接 64 LED → 连通域 → 凸包极值粗四边形（不一致时 `minAreaRect` 回退）；尺寸/长宽比/面积过滤；NMS。
3. **角点精修**：沿四边法向采样，在 **50% 峰值** 处找亚像素外缘 → Huber IRLS 直线拟合 → 相邻边求交（迭代 3 次）；重投影/边长/内角/移动量校验。
4. **灯环几何 → 物理角点**：正视图（225×200，2 px/mm）上由环带剖面（上下避开数字的环列）估计环芯/环外框（±56.2, ±49.8 mm，112.4×99.6 mm）；逆 homography 输出角点，消除 4K Bloom 10–15% 偏大；实拍再按参考伪 GT 做 bloom 收缩（0.90/0.94）。
5. **数字**：官方 1/3/4/7 点阵模板（12 行、列数 6/8/10/8、pitch 6.4 mm），环几何先验下对 ON/OFF 灯格做 point-biserial 相关，`corr≥0.52 & margin≥0.10` 才给编号，否则 `number=""`（角点仍输出）。
6. **拒桶/拒背景**：环带/屏面对比度、队色 R/B、中心亮占比、环覆盖；**无编号检测强门控**（`geom_valid & ring_px≥24 & ring_cov≥0.78 & contrast≥70`）。
7. **输出**：`corners` (TL,TR,BR,BL)、`center`、`color`、`number`、`confidence`；标注风格对齐参考视频。

**不做**：DNN/ONNX/TensorRT、新 tracker、时序滤波、多帧编号投票、非 1/3/4/7 数字。

---

## 4. 文件索引

| 路径 | 内容 |
|---|---|
| `detector/new_armor_detector.py` | 最终检测器（sha256 `fe3f657a…`），纯 OpenCV/NumPy |
| `detector/run_video.py` | 视频 CLI：标注视频 + 逐帧 JSON（原图坐标）+ 指标 |
| `detector/{README.md,ALGORITHM.md,params_default.json}` | 用法/指标/局限、算法与 C++ 移植要点、参数快照 |
| `demo/` | **C++ 自瞄全片 720p 演示** `rm_pick_test_aim_720p.mp4`（15 MB，H.264）、逐帧自瞄 JSON `rm_pick_test_aim.json`、代表帧 `aim_*.jpg`、GIF `aim_36-42s.gif`、九宫格 `aim_contact_sheet.jpg` |
| `sim/` | 真实 MuJoCo 采集/GT/评测/自瞄脚本、`REPORT.md`、`README.md`、`data/`（样本+GT）、`results/` |
| `research/` | 参考视频解析、`ref_gt.json`（187 样本/240 quad）、`ref_samples/`、`RESEARCH.md`、`ref_eval_report.md`、角点语义证据 |
| `ros/` | C++ 接入说明 `README.md`、`eval_sim_cpp.py`、`samples/`、`eval_sim_minimal.json` |
| `BRIEF.md` | 任务简报（历史规划记录；最终结果以本 README 与各子目录报告为准） |
| `src/rm_auto_aim/armor_detector/` | C++ `NewArmorDetector`、PnP 新装甲分支、节点 `new_armor_mode`、`new_armor_offline` 检测工具、`new_armor_aim_video` 自瞄视频工具（`tools/new_armor_aim_video.cpp`） |
| `src/bringup/{config/params.yaml,launch/armor_launch.py}` | `new_armor_mode:false` + `new_armor.*` 参数（默认不影响旧四板/前哨站） |

---

## 5. 已知局限与下一步

1. **编号 1↔7 混淆**：实拍全片 27/1542（多在斜视侧板/远帧；前板 corr 1:0.86–0.98 vs 7:0.2–0.5 稳定）；蓝贴纸误判 blue 7（1/1460 帧）。建议 tracker/多帧多数投票。
2. **小目标/远距**：仿真 ≥5.8 m（板宽 <25 px）、参考 480p <30 px、实拍 10s 远处漏检或降级；7.3 m 基本不可用。需要更高分辨率/ROI/ROI 局部放大或点阵检测专门优化。
3. **极端斜视**：yaw≳65–70° 主动丢弃防 FP（参考边缘版同样漏）；×2 侧板 recall 低。
4. **实时性**：C++ 4K 约 70–75 ms/帧（~14 fps，单线程）；4K60 仍不实时，建议下采样/ROI/多线程。Python 原型 4K 约 0.18–0.33 s/帧（legacy）。
   **C++ 自瞄视频是离线仿真演示**：相机内参未标定（默认近似值）、距离/角度为近似；云台与 FIRE 是限速+角度阈值仿真，不是实车闭环；真实机器人仍需标定内参并在 ROS/实车验证。
5. **实拍角点尺度**：用参考伪 GT 标定（参考绿框≈亮带外接 0.91×w/0.94×h；当前 pred/GT≈1.05×1.00，与参考语义基本一致）；物理尺度仍需真实相机内参与人工 GT 标定，PnP 默认 112.4×99.6 mm（可参数化 111×96）。
6. **仿真域**：默认 shader 过曝（domain-shift）；native 更接近实拍但更暗，C++ 版 native 召回仍低（仅单场景验证）；软渲染 1–2 fps 使自瞄命中率被延迟限制。
7. **旧模式回归**：C++ 默认 `new_armor_mode=false`，旧检测/PnP/参数未改，构建通过；但未在本次改后完整重跑旧四板/前哨站实车/仿真回归（建议合并前用原 `outpost_mode:true` 配置跑一次）。
8. **参考指标不可直接复算**：B 站 99.69%/0.75 px 基于作者 32 块手工标注 720p 板，未开源/未公开数据集；我们以参考视频自身 overlay 抽出的 480p 伪 GT 做补充回归，数值不可与 0.75 px 直接对比。

---

## 6. 复现/验证命令汇总

```bash
# 1) 实拍 4K 全片 demo（本目录 demo 即由等价脚本生成）
cd tools/new_armor/detector && python3 run_video.py --input /home/twy/下载/rm_pick_test.mp4 \
  --output outputs/demo_720p.mp4 --json outputs/detections.json --stats outputs/metrics.json --workers 4

# 2) 参考伪 GT 评测
cd tools/new_armor/research && python3 eval_ref.py

# 3) 仿真 GT 评测（见 §2.2）；自瞄（见 §2.2）
# 4) C++ 构建 + 离线检测 + 自瞄视频 + ROS 自瞄（见 §2.1 / §2.3 / ros/README.md）
#    自瞄视频：new_armor_aim_video --input ... --output tools/new_armor/demo/rm_pick_test_aim_720p.mp4 --stride 2
```

环境备注：无需 GPU（本机 nvidia 驱动不匹配，仿真用私有 Xvfb + Mesa llvmpipe）；`~/RM_auto_aim_sim` 仓库未改动。
