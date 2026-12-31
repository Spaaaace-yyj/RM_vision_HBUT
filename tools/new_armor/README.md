# RM 2027 新装甲板（点阵屏）纯传统视觉检测 + C++ 自瞄闭环

> **运行路径全部是 C++**（OpenCV，无 DNN/无预训练模型）：`NewArmorDetector` 检测 → `PnPSolver` 位姿 → `armor_tracker` 11D EKF（100 Hz 外推发布）→ `gimbal_controller`（弹道下坠/时间戳年龄补偿/开火门控）→ MuJoCo 仿真命中统计；另提供离线视频自瞄演示 `new_armor_aim_video`。
> 已接入真实 MuJoCo 新装甲四板仿真完成自瞄打靶：默认外观 2.8 m **100% / 98.6%**（弹道修复后 135/136=99.3%，旧基线 45.8%）、3.8 m **100%**（弹道修复前 0/46）、1.3 m 与 native 2.8 m **100%**、n7_red 93%；旧四板/前哨站回归见 `sim/autoaim_results/README.md` §5。
> 完整报告：[`sim/autoaim_results/README.md`](sim/autoaim_results/README.md)、[`ros/README.md`](ros/README.md) §6.3、[`ros/DETECTOR_SIM_TUNING.md`](ros/DETECTOR_SIM_TUNING.md)；官方手册尺寸核对见 §4b。
> Python 原型保留在 `detector/` 仅作离线研究/评测参考（不参与 C++ 自瞄与 ROS 运行，可按需删除）。

---

## 0. 结论速览（C++ 主路径，2026-12-31 最终构建）

| 测试 | 结果 |
|---|---|
| **C++ 检测器 · 仿真 default minimal**（7 场景 / 128 GT） | primary **97/99 = 98.0%**（基线 66.7%）；hit 118/128；颜色 100%；编号 98.3%；FP=0；角点 mean **0.58 px**（median 0.25 / p95 2.21）；~13 ms/帧 |
| **C++ 检测器 · 仿真 default 全量**（33 场景 / 1497 GT） | hit 1149；primary **928/1099 = 84.4%**；颜色 100%；编号 91.6%；FP=28；角点 mean 1.67 px（median 0.34） |
| **C++ 检测器 · native**（sample 26 GT / 全量 1323 GT） | sample：hit 22/26、primary **19/19**、颜色/编号 100%、FP=0、角点 0.39 px；全量：primary **384/954 = 40.2%**（JPEG 弱项）、FP=5 |
| **C++ 实拍 4K 回归**（1 s 抽样 49 帧） | **48/49 帧检出红 1**，编号分布 1=28/3=1/7=5（与基线逐帧一致）；38 s 角点 74.6×71.8 px、46 s 66.3×64.5 px；4K 59–62 ms/帧 |
| **C++ ROS 仿真自瞄**（MuJoCo + 软渲染，默认外观） | 2.8 m **67/67=100%**、**68/69=98.6%**（旧基线 45.8%）；3.8 m **64/64=100%**（修复前 0/46）；1.3 m **71/71=100%**；n7_red **53/57=93.0%**；native 2.8 m **69/69=100%**；分板命中均衡 |
| **C++ 自瞄视频演示**（实拍 4K，全片 1460 帧，stride=2） | 跟踪覆盖 **1266/1460（86.7%）**、FIRE **1160 帧（79.5% 全片 / 91.6% 跟踪帧）**、平均检测 74 ms/帧；输出 `demo/rm_pick_test_aim_720p.mp4`（15 MB） |
| **旧模式回归**（旧四板 / 旧前哨站） | 旧四板 43 发 18 中=41.9%（旧灯条检测器+旧直瞄，非本次引入）；旧前哨站 25 s：109 发 26 中=23.9%（0 号板 0 中为旧管线已知问题）；链路功能未破坏 |
| **官方手册尺寸核对** | 已下载官方 V1.1.0 原件逐项核对；核心尺寸/灯效一致，发现仿真 111×96 开口语义问题（见 §4b） |

**Python 原型（legacy 离线研究/评测，不参与运行）**：4K 实拍全片帧检出率 99.93%（1459/1460）；仿真 default 全量 recall 0.698 / native 0.506；参考 480p 伪 GT recall 0.396；评测脚本与数据见 `detector/`、`sim/results/`。

**已知短板**：① 检测器 native 全量弱（JPEG 4:2:0）、default 远距/大斜视漏检与 FP=28；② 自瞄依赖 0.7 s 首锁 warmup，低帧率/离群仍可能丢锁（一次高负载 75%，n7 2 次重锁）；③ 弹道模型未扣枪口前伸 0.48 m；④ 仿真软渲染相机 5–11 fps 限制检测 3.3–7.0 Hz；⑤ 旧管线命中率（旧四板 41.9%、旧前哨站 23.9%）未在新装甲路径下改动；⑥ 实拍角点尺度仍按伪 GT 经验标定。

---

## 1. 2027 新装甲关键规格（检测器依据）

- 点阵屏：**外圈 64 颗 LED 灯环** + 内部 **12 行 × 笔画宽 3 灯**点阵数字；官方编号 **1（重装）/3（步兵）/4（步兵）/7（哨兵）**；红/蓝队色。
- 灯珠间距 6.4 mm；灯环中心线 ±54.4 mm（左右列）/ ±48 mm（上下排）；灯环外包络 **112.4 × 99.6 mm**（mesh 实测；机身 135×125 mm、官方有效检测区域 111×96 mm、上仰 15°；仿真当前把 111×96 当作物理开口，见 §4b）。
- **角点语义**：灯环可见外缘（≈内框开口）四角，顺序 **TL, TR, BR, BL**；标注样式对齐参考视频：**绿四边形 + 左上角黄点 + 其余三角白点 + “红 1 号/蓝 7 号”**。
- 参考视频作者（Harkerbest，北师香港浸会大学算法组）标题/简介称：边缘版纯传统视觉正确率 99.69%、32 块手工标注板平均角点误差约 0.75 px（**这些数字不在视频画面里**；画面只有逐帧标签/镜头距离/平台/图例）；其边缘版主要漏斜视侧板（×2 仅 98/2850 帧，PlateNet 1046 帧）。详见 `research/RESEARCH.md`。

---

## 2. 快速开始

### 2.0 桌面实时看效果（三条命令，和旧版一致）

```bash
# 终端 1：2027 新装甲仿真（默认 2.8m 蓝 3；优先 4060，viewer 60fps / 相机 60fps）
~/RM_vision_HBUT/run_sim_gpu.sh
# 换场景 / 第一人称：
#   ~/RM_vision_HBUT/run_sim_gpu.sh n3_blue_3.8m
#   ~/RM_vision_HBUT/run_sim_gpu.sh n3_blue_2.8m --view gimbal

# 终端 2：自瞄管线（检测 -> 跟踪 -> 云台/开火）
~/RM_vision_HBUT/run_vision.sh
# 等价于：
cd ~/RM_vision_HBUT && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True

# 终端 3（可选）：新装甲命中率基准（命中率 + 95%CI + 四板分布 + 落点分析，追加 CSV）
python3 ~/RM_vision_HBUT/tools/new_armor/sim/autoaim/benchmark.py --seconds 60 --tag "我的测试"
```

- 三个终端默认都在 `ROS_DOMAIN_ID=10`、`ROS_LOCALHOST_ONLY=0`（`run_sim_gpu.sh` / `run_vision.sh` / `benchmark.py` 均已强制；若手动 `ros2 topic hz` 看不到话题，先 `export ROS_LOCALHOST_ONLY=0`）；启动顺序**先仿真器、再自瞄**。
- 若窗口在转但不开火：先看终端 2 有没有 `检测模式已切换为 NEW_ARMOR`；若没有，检查两个终端的 `ROS_DOMAIN_ID`/`ROS_LOCALHOST_ONLY` 是否一致（19:54 现场就是 sim=0、bringup=1 导致 `/image_raw` 无人订阅、0 帧、不开火，现已由脚本统一为 0）。
- 窗口里：`Control mode` 应为 `AUTO (ROS2)`；`Camera view` 切 `Gimbal`（或按 `F`）；左侧 `Armor hit rate [%]` 曲线看命中率。
- `run_sim_gpu.sh` 渲染策略（**不改系统显卡模式**）：优先 4060 PRIME offload；若 `nvidia-smi` 不可用（例如驱动升级后尚未重启），自动尝试 `~/.cache/rm_vision/nvidia-<内核模块版本>/` 中与内核匹配的旧版 GL 库；都没有则回退 Mesa/Intel 核显。**不会**强制 llvmpipe 软件渲染。
- 实测（RTX 4060，viewer 60fps / 相机 60fps，overlay 开）：2.8m 12s **91 发 90 中 = 98.9%**（95%CI 94.0–99.8%），四板 [21,27,21,21]，检测 20–36Hz；核显（相机 30fps）实测 98.4–100%、检测约 9–13Hz。
- 不要同时运行 `run_autoaim.sh`（私有 Xvfb，domain 87）；GUI 脚本用 domain 10。

### 2.1 C++ 自瞄视频演示（主推，全 C++）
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
| `sim/` | 真实 MuJoCo 采集/GT/评测/自瞄脚本、`REPORT.md`（§12 最终自瞄）、`README.md`、`data/`（样本+GT）、`results/`、**`autoaim_results/`（本轮自瞄完整报告+原始数据 + `benchmark.py` 基准测试）** |
| `run_sim_gpu.sh` / `run_vision.sh`（仓库根目录） | 桌面实时观看：终端 1 启动 2027 新装甲仿真（4060/核显自动，viewer 60fps）；终端 2 启动自瞄管线（domain 10） |
| `research/` | 参考视频解析、`ref_gt.json`（187 样本/240 quad）、`ref_samples/`、`RESEARCH.md`、`ref_eval_report.md`、角点语义证据、**官方手册尺寸核对 `MANUAL_DIMENSIONS_CHECK.md` + `manual_check_assets/`** |
| `ros/` | C++ 接入说明 `README.md`、`eval_sim_cpp.py`、`samples/`、`eval_sim_minimal.json`、最终评测 `eval_sim_cpp_*_final.json`、**检测器打磨记录 `DETECTOR_SIM_TUNING.md`** |
| `BRIEF.md` | 任务简报（历史规划记录；最终结果以本 README 与各子目录报告为准） |
| `src/rm_auto_aim/armor_detector/` | C++ `NewArmorDetector`、PnP 新装甲分支、节点 `new_armor_mode`、`new_armor_offline` 检测工具、`new_armor_aim_video` 自瞄视频工具（`tools/new_armor_aim_video.cpp`） |
| `src/rm_auto_aim/{auto_aim_interfaces,armor_tracker,gimbal_controller}/` | `Armor/Target.new_armor` 字段；tracker 新装甲几何匹配/鲁棒 EKF/100 Hz 外推发布；controller 弹道下坠/年龄补偿/停火门控（旧模式默认不变） |
| `src/bringup/{config/params.yaml,launch/armor_launch.py}` | `new_armor_mode:false` + `new_armor.*` 参数（默认不影响旧四板/前哨站） |

---

## 4b. 官方手册尺寸核对（`research/MANUAL_DIMENSIONS_CHECK.md`）

已从 RoboMaster 官方规则/资料中心下载到 **《RoboMaster 2027 机甲大师高校系列赛机器人制作规范手册 V1.1.0（20261230）》原件**
（101 页，MD5 `940cbeedd43439d0af8d55fb8a5be5a2`，与官网附件一致），并与仿真 `new_armor` / 检测器 / GT 逐项核对：

- **一致**：主板体 135×125、倒角 7.5、侧耳总宽 141、含卡扣总高 136、**有效检测区域 111×96**（直边 101/86、倒角 5）、屏面内凹 2.5、上仰 15°、LED 间距 6.4、外圈 64 颗（16+16+14+14+4）、数字 12 行/笔画 3 灯/1·3·4·7 灯珠数 108/118/124/115、红/蓝、2027 无大装甲；附录 3 的 8 张官方图逐灯复核 **8/8 命中仿真模板，0 多余灯位**。
- **发现 1 个真实建模问题**：官方图 3-16 的 **111×96 是“有效检测区域”（命中判定区）**，不是物理内框开口（按图量开口约 **115×102**）。仿真把 111×96 当物理开口做内斜边，导致上/下排 LED 灯罩被前框**削平约 2.24 mm**：mesh LED 底座真实外包络 112.40×99.60（= GT `ring_outer`），但正面可见灯环只有约 **111.8×97.4 mm**。检测器按可见灯环拟合，而 PnP/GT 用 112.4×99.6 → **PnP 距离系统性偏大 ~2.2%**（2.8 m 约 +6 cm），与当前 PnP 中位误差同量级。
- **建议**（未改 `~/RM_auto_aim_sim`）：P1 把 111×96 恢复为有效检测区、物理开口放大到约 115×102 并同步屏幕/`opening`（LED 网格与 GT `ring_outer` 不动）；P2 保留 `ring_outer=112.4×99.6` 为角点/PnP 默认，不要默认改 111×96；P3 命中盒目前仍是旧四板 135×125 且前表面前移约 10.8 mm，只影响命中统计、不影响自瞄；细则/证据/行号见报告。

## 5. 已知局限与下一步

1. **编号 1↔7 混淆**：detector 在斜视侧板/远帧仍会混淆（实拍全片 27/1542，前板稳定）；ROS 自瞄已改为按几何匹配、编号仅多数投票显示，因此不再因误读丢锁；纯检测场景仍需时序投票。
2. **检测器全量域**：default 全量 primary 84.4%、FP=28（1.3/1.8 m 近距粘连与 7.3 m 极限）；native 全量仅 40.2%（JPEG 色度模糊 + 远距/侧板）；`n4_red_tilt25`、`n4_blue_static_29deg` 仍漏；`whiteness25` 检出但编号空。全量 FP 场景下的 tracker 鲁棒性尚未覆盖。
3. **小目标/远距**：仿真 ≥5.8 m、参考 480p <30 px、实拍 10 s 远处漏检或降级；7.3 m 基本不可用。
4. **极端斜视**：yaw≳65–70° 主动丢弃防 FP；×2 侧板 recall 低。
5. **自瞄低帧率/离群**：首锁依赖 0.7 s warmup；一次并行负载下（detector 3–5 fps）跟踪率仅 26%、20 发 15 中；n7_red 2 次重锁。后续可加多帧初始化/圆拟合与检测端时序投票。
6. **弹道模型近似**：`calcBallisticPitch` 以云台枢轴为原点、未扣枪口前伸 0.48 m；3.8 m 实测 100%（命中点 z≈0.83，板中心 0.80）；真实弹丸有空气阻力/初速标定，实车需重标 `shoot_speed` 与枪口偏移。
7. **帧率/实时性**：仿真软渲染相机 5–11 fps 限制检测 3.3–7.0 Hz（tracker 目标发布仍 84–88 Hz）；实拍 4K C++ 检测 59–62 ms/帧（~10 fps），4K60 不实时，建议 1080p/ROI/下采样。
8. **实拍角点尺度**：参考伪 GT 经验收缩（0.90/0.94）；物理尺度需真实相机内参与人工 GT 标定；PnP 默认 112.4×99.6 mm（可参数化 111×96）。
9. **官方尺寸核对发现**：仿真把 111×96（有效检测区）当物理内框开口，可见灯环约 111.8×97.4 vs GT 112.4×99.6 → PnP 距离偏大约 2.2%（详见 §4b）；未修改 `~/RM_auto_aim_sim`。
10. **旧模式**：旧四板 41.9%、旧前哨站 25 s 23.9%（0 号板 0 中）属旧管线/旧参数水平（旧检测器 ~7 fps、无弹道补偿、旧前哨站算法），非本次引入；10 s 短测未完成方向锁定。新路径默认 `new_armor_mode:false`，旧四板/前哨站逻辑与参数未改。
11. **参考指标不可直接复算**：B 站 99.69%/0.75 px 基于作者 32 块手工标注 720p 板，未开源/未公开数据集；我们以参考视频 overlay 抽出的 480p 伪 GT 做补充回归，数值不可与 0.75 px 直接对比。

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

# 5) C++ 检测器仿真评测（默认外观 minimal；全量/native 见 ros/README.md §6.2）
cd tools/new_armor && python3 ros/eval_sim_cpp.py --data-root sim/data/minimal \
  --out ros/eval_sim_cpp_minimal_final.json

# 6) C++ 自瞄仿真闭环（真实 MuJoCo + 私有 Xvfb；默认 overlay 关）
cd tools/new_armor/sim
./run_autoaim.sh --mode cxx --scenario n3_blue_2.8m --seconds 12 --out /tmp/na_28
./run_autoaim.sh --mode cxx --scenario n3_blue_3.8m --seconds 12 --out /tmp/na_38
./run_autoaim.sh --mode cxx --scenario n3_blue_1.3m --seconds 12 --out /tmp/na_13
./run_autoaim.sh --mode cxx --scenario n7_red_2.8m  --seconds 12 --out /tmp/na_n7
# 旧模式回归（旧四板 / 旧前哨站）
./run_autoaim.sh --mode cxx --scenario old_armor_n3_blue_2.8m --seconds 10 --out /tmp/na_old_armor
./run_autoaim.sh --mode cxx --scenario old_outpost_red --seconds 25 --out /tmp/na_old_outpost
```

环境备注：无需 GPU（本机 nvidia 驱动不匹配，仿真用私有 Xvfb + Mesa llvmpipe）；`~/RM_auto_aim_sim` 仓库未改动。
