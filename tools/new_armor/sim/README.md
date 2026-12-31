# RM 2027 新装甲 — 仿真数据 / GT / 检测评测 / 自瞄验证

本目录只用**真实 MuJoCo 仿真器**（`~/RM_auto_aim_sim` 未修改的 C++ 二进制）生成数据，
在私有 Xvfb 虚拟屏上以 Mesa llvmpipe 软渲染运行，**不占用用户桌面 `DISPLAY=:1`**。
所有 GT 由仿真器发布的状态重建，不依赖像素。

> **桌面实时看效果**：用仓库根目录 `run_sim_gpu.sh`（终端 1，4060/核显自动，viewer 60fps）+ `run_vision.sh`（终端 2），见 [`../README.md`](../README.md) §2.0 与本仓库 `autoaim_results/README.md` §3.1；本目录的 `run_autoaim.sh` 继续用私有 Xvfb/domain 87 做可复现矩阵评测。

> 结果与指标见 [`REPORT.md`](REPORT.md)。评测结论与已知限制都在那里。

---

## 1. 环境依赖

| 项 | 说明 |
|---|---|
| 仿真器 | `~/RM_auto_aim_sim/build/rm_auto_aim_sim/rm_auto_aim_sim`（已构建，含 NEW ARMOR 4 PLATES；**不修改该仓库**） |
| Xvfb | 系统未安装；`prepare_xvfb.sh` 用 `apt-get download xvfb xserver-common x11-xkb-utils xauth` + `dpkg-deb -x` 装到 `/tmp/xvfb_pkg`（无需 root、无需网络之外权限）；首次运行 `run_capture.sh` 会自动准备 |
| ROS 2 | `/opt/ros/humble`（`source` 在脚本内完成）；`ROS_DOMAIN_ID` 默认 **87**（可用 `SIM_ROS_DOMAIN_ID` / `--domain` 覆盖，避免和用户/其他 agent 的 domain 冲突） |
| Python | 录制/自瞄用 `/usr/bin/python3`（rclpy + cv2 4.5.4）；评测/GT/转图用默认 `python3`（cv2 5.0 + numpy 2.2） |
| 显示 | 私有 `:97` 起自动选空闲显示；`LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4 MESA_LOADER_DRIVER_OVERRIDE=llvmpipe nice -n 10` |

## 2. 3 行跑法

```bash
cd tools/new_armor/sim

# 1) 采一个场景（私有 Xvfb + 原版 sim + 录制；输出 /tmp/new_armor_sim/raw/<scenario>/）
./run_capture.sh n3_blue_2.8m                       # 约 8–12 s

# 2) 转图 + 算 GT（PNG 无损 / JPEG 全量）
python3 build_dataset.py --raw-root /tmp/new_armor_sim/raw --out data/minimal \
  --select minimal --n-minimal 12 --format png --copy-tf \
  --scenarios n3_blue_2.8m,n1_red_2.8m,n3_blue_3.8m,n7_red_3.8m,n1_blue_offaxis_right,n7_red_offaxis_left,n4_blue_static_57deg

# 3) 端到端自瞄（默认 GT 驱动；--mode py-det / cxx 见 §5）
./run_autoaim.sh --mode py-gt --scenario n3_blue_2.8m --seconds 8
```

全量复现（33 场景 × 默认外观 + 33 场景 × native 外观 = 66 场景，约 10–15 分钟）：

```bash
./run_all.sh --force                       # 采全部 66 场景 -> /tmp/new_armor_sim/full（JPEG+GT）
python3 export_gt.py --data /tmp/new_armor_sim/full --out data/gt_full.json
```

> **外观约定（重要）**：原版 `camera_shader=true`（lamp 3.7 / bloom 0.34）是为旧灯条调的，对 2027 点阵屏会整屏过曝成队色；
> **新装甲评测/自瞄主推 native 外观**（`<scenario>_native`，`camera_lamp_intensity=0.0, bloom=0.05, exposure=1.0`，与官方配图/B 站实拍一致），
> 默认外观保留作 domain-shift 鲁棒性对照。详见 [`REPORT.md`](REPORT.md) §4。
> 例：`./run_capture.sh n3_blue_2.8m_native`、`./run_autoaim.sh --mode py-gt --scenario n3_blue_2.8m_native`。

## 3. 目录 / 产物

| 路径 | 内容 |
|---|---|
| `scenarios.py` | 33 个基础场景 × 2 种外观（默认 / `_native`）。目标参数：编号 1/3/4/7、红/蓝、距离 1.3–7.3 m、离轴 ±12°/20°、俯仰 ±0.15/0.25 m、静态 0/29/57/74°、转速 0.6/1.65/3.0/反转、tilt 0/15/25°、whiteness 0/0.06/0.25 |
| `sim_config.py` | 从原版 `sim.yaml` 渲染 `configs/<scenario>.yaml`（只改 new_armor_*、相机外观与采集参数；原仓库零改动） |
| `run_capture.sh` | Xvfb + sim + `record_sim.py` 同一进程树；`--out/--frames/--seconds/--format/--duration` |
| `record_sim.py` | rclpy 录制：`/image_raw`、`/camera_info`、`/tf`、`/tf_static`、`/clock`、`/joint_states`、`/sim/statistics`、`/sim/projectile_hit`、`/sim/camera_fps`、`/sim/new_armor_enabled`、`/sim/armor_enabled`、`/sim/outpost_enabled`、`/sim/rune_enabled`；图像落盘为 **BGR** 原始字节（`.raw`，1280×1024×3） |
| `gt_geometry.py` | GT 重建：`new_armor.cpp` 运动学 + TF 链 + 针孔投影；`compute_frame_gt()` |
| `build_dataset.py` | raw → 图像（jpg/png）+ `gt.json` + 溯源文件；`--select all/minimal/sample` |
| `export_gt.py` | 合并全量 GT → `data/gt_full.json`（~2.5 MB，66 场景 1951 帧，ring_outer+opening） |
| `preview_gt.py` | GT 叠加图 / 九宫格 `samples/montage_gt.jpg` |
| `domain_gap.py` | 投影 LED 点阵采样 RGB，量化仿真 vs 实拍外观差（见 §7） |
| `eval_detector.py` | 检测器评测（见 §4）；`--detector mock-gt/mock-jitter` 可自检框架 |
| `autoaim/self_aim.py` | 自瞄/监控节点（GT 驱动 / 检测器驱动 / 仅监控） |
| `run_autoaim.sh` | Xvfb + sim + 自瞄/launch 同进程树 |
| `data/sample/` | 默认外观：32 场景 56 帧 PNG + GT（~6.7 MB，入库样本） |
| `data/sample_native/` | native 外观：9 场景 17 帧 PNG + GT（~1.6 MB，入库样本） |
| `data/minimal/` | 给 C++ 离线调参的 7 场景 71 帧 PNG + GT + 原始 TF/相机内参（~9.7 MB） |
| `data/gt_full.json` | 全量 GT（66 场景 / 1951 帧，~2.5 MB） |
| `samples/` | GT 叠加图、九宫格、外观对比图（`look_default_*` / `look_native_*` / `look_lowbloom_*`） |
| `results/` | 评测结果（`eval_<tag>.json/.md`） |
| `/tmp/new_armor_sim/` | 完整原始采集与全量 JPEG 数据集（66 场景、103 MB；可随时用 `run_all.sh` 重生成，不入库） |

## 4. GT 定义与验证

- **角点语义**（与 `BRIEF.md` 一致）：4 角点 = 灯环可见外缘，顺时针 `TL, TR, BR, BL`，像素 0-based。
- **主 GT `ring_outer`**：LED 灯环外包络（LED 透镜底面 r=1.95 mm 的相切矩形）
  = `±56.2 mm (y) × ±49.8 mm (z)`，位于屏面 `x=+2.5 mm`，即 **112.4 × 99.6 mm**。
  这是按真实 mesh（`scenes/new_armor/*.obj`）算出的物理外包络。
- **备选 `opening`**：内框开口 **111 × 96 mm**（`±55.5, ±48.0 mm`，前框面 `x=+5.0 mm`；虚拟角点=直边交点）。
  另有 `ring_emissive`（LED 顶面 111.5×98.7 mm）与 `brief_112.7x97.4`（BRIEF 近似值，仅供对照）。
- 说明：BRIEF 写的 112.7×97.4 与 mesh 实际 112.4×99.6 高度差 2.2 mm；两者在 3 m 处角点差约 0.5–1 px。
  评测主用 `ring_outer`，同时输出 `opening` 口径（`--gt-model` 可切换）。
- **重建方法**（`gt_geometry.py`）：
  1. 靶标：`θ(t)=initial_angle + angular_speed·t`（`new_armor.cpp::Advance` 逐步累加，与 `t=sim_time` 一致）；
     板 i 中心 `= center + Rz(θ)·(r·cos(iπ/2), r·sin(iπ/2), h)`，姿态 `Rz(θ)·Rz(iπ/2)·Ry(-tilt)`，
     局部 `+X` 法线、`+Y` 观察者右、`+Z` 上；
  2. 相机：`/tf` 的 `world→base→yaw→pitch` 与 `/tf_static` 的 `pitch→camera→optical` 链接（取与帧
     `header.stamp` 最近的 /tf，静态云台，`camera.tf_align_ms` 每帧记录，正常 ≤4 ms）；
  3. 投影：针孔，无畸变，`K` 来自 `/camera_info`（fx=1576.115, fy=1566.176, cx=656.289, cy=510.515）。
- **验证**：把 `ring_outer`/`opening` 投影叠到实拍渲染帧上，与渲染的 LED 灯环/内框逐帧吻合
  （`samples/montage_gt.jpg`、`samples/gt_*.jpg`；native 外观下 `samples/gt_native_*` 同样吻合）。
- 可见性（评测用）：相机朝向（法线·视线 > 0）且 `view_deg ≤ 70°`、投影面积 ≥ 200 px²、中心在画面内、
  至少 50% 面积在画面内的板计入 `plates`（必需召回）；其余朝向相机的板（≥70° 或过小/出界）放 `extreme`（可选命中，不计漏检）。

## 5. 检测评测 `eval_detector.py`

```bash
# 需要 tools/new_armor/detector/new_armor_detector.py 提供 BRIEF 接口 detect(frame_bgr, **kw) -> list[Detection]
python3 eval_detector.py --data /tmp/new_armor_sim/full \
  --detector ../detector/new_armor_detector.py --out results --tag detector_default --viz 12
# 只跑样本子集 / 指定场景：
python3 eval_detector.py --data data/sample --scenarios n3_blue_2.8m,n1_red_2.8m --tag detector_sample
# 框架自检（不需要检测器）：
python3 eval_detector.py --data /tmp/new_armor_sim/full --detector mock-gt --tag oracle_gt
python3 eval_detector.py --data /tmp/new_armor_sim/full --detector mock-jitter --tag oracle_jitter1px
```

**指标**（输出 `results/eval_<tag>.json` + `.md`）：
- 检出：TP/FP/FN、recall、precision、F1、整帧全召回率、有 FP 的帧数、FP/帧；匹配规则：四边形 IoU 或中心距/板尺寸（默认 IoU≥0.25 或归一化中心距≤0.35，贪心匹配；`extreme` 板上的检出不计 FP）。
- 颜色/编号准确率（TP 上）、编号未知率 `""`、角点顺序错误数（默认对 8 种循环/反向排列取最优并标记顺序错误，同时给出严格顺序误差）。
- 角点误差（px）：mean/median/p95/max、RMS、按对角线归一化、逐角点均值。
- 位姿（IPPE，`ring_outer` 模型 + `/camera_info` K）：距离 |err|（m & %）、法向误差、旋转误差、重投影 RMSE、平面 PnP 二义分支翻转率、最佳分支误差（4 点共面 PnP 姿态存在镜像二义，距离稳健）。
- 耗时：`detect()` mean/median/p95 ms（1280×1024，CPU；首次调用不计入）。
- 分组：按场景、`group` 标签（number_color/distance/view/tilt/static/speed/whiteness）、视角分箱（0-20/20-40/40-60/60-70/70-90°）、距离分箱（<2/2-3/3-4/4-6/6-9 m）、编号、颜色。
- `--viz N` 输出叠加图（绿=GT ring_outer，橙=opening，黄点=检测 TL，青/绿框=TP 检测，红框=FP，标签=颜色+编号+置信度）。

### 匹配 / 参数量说明
- 检测器输出 `opening`（111×96）而 GT 用 `ring_outer`（112.4×99.6）时系统性角点差约 1–2 px@3 m，仍能匹配；报告分列两套口径可判断是尺度定义差还是定位误差。
- `mock-jitter`（1 px 高斯噪声角点 + 2% 编号未知）作为评测框架的噪声基准：约 corner 1.2 px、PnP 距离 |err| 5.3 cm（见 REPORT）。

## 6. 自瞄验证路径

```bash
./run_autoaim.sh --mode py-gt  --scenario n3_blue_2.8m --seconds 8   # GT 驱动（上界）
./run_autoaim.sh --mode py-det --scenario n3_blue_2.8m --seconds 10  # 检测器驱动
./run_autoaim.sh --mode cxx    --scenario n3_blue_2.8m --seconds 15  # C++ bringup 集成
# 可选：--detector mock-gt  --no-fire  --domain 87  --out DIR  --scenario n3_blue_2.8m_native
# C++ 命令可覆盖：CXX_LAUNCH="ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True" ./run_autoaim.sh --mode cxx ...
```

- **链路**：`/image_raw` (rgb8 1280×1024) + `/camera_info` + `/tf`、`/tf_static` → 检测 → PnP/GT → 弹道瞄准
  （枪口 `pitch+0.48 m`、相机 `(0.18,0,0.08)`、弹速 25 m/s、重力 9.81、云台 pivot `base+(0,0,0.26)`）
  → 发布 `/gimbal/target_yaw`、`/gimbal/target_pitch` (Float64)、`/gimbal/fire` (Bool)
  → 仿真器（`initial_mode: auto`）→ `/sim/statistics`、`/sim/projectile_hit`、`/sim/armor_hit_count`、`/sim/armor_hit_rate`。
- **命中统计**：`/sim/statistics`（std_msgs/String JSON，150 Hz）字段：
  `epoch, shots, hits, hit_rate, plate_hits[4], outpost_plate_hits[3], rune_hits, rune_rate, rune_plate_hits[5], new_armor_plate_hits[4]`；
  `/sim/projectile_hit`（String JSON，每弹首次接触）：
  `shot_id, sim_time, armor_hit, target_type("new_armor"/"armor"/"outpost"/"rune"/"environment"), armor_index, geom("new_armor_hitbox_N"), position[3]`。
- **输出**：`<out>/report.json`（shots/hits/hit_rate、new_armor_plate_hits、projectile_hit 按类型/板、瞄准误差、检测耗时、监听到的外部话题计数与最新消息）、`trace.jsonl`、`hits.jsonl`、`sim.log`。
- **检测器驱动（py-det）**：粘性跟踪同一块板（预测最近邻关联 0.16→0.10 m），用二次运动拟合
  `p(Δ)=p0+vΔ+½aΔ²` 外推到弹着时刻（软渲染下图像约 0.2–0.3 s 旧，线性外推会因 0.2 m 半径圆周运动切角约 5 cm），
  仅当跟踪历史 ≥2 且瞄准误差 <0.57° 时开火（`--min-hist` 可调）。**尚无 tracker**：换板/首帧有短暂停火，命中率低于 GT 驱动是预期。
- **C++ 集成（cxx）**：同一进程树内启动 sim + `ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True` + monitor 节点（自动解析 `/detector/armors`、`/tracker/target` 等话题类型并记录消息计数/样例）。注意 launch 默认参数当前是前哨站模式；新装甲模式由 ros-integrator 接入后即可验证。
- **自瞄验证前置条件**：仿真 `initial_mode: auto`（`configs/*.yaml` 已设）；gimbal 指令 topic 为 reliable/volatile depth 1；`angle_command_timeout=0` 保持上次指令；`fire_command_timeout=0`。

## 7. 外观域差（重要，详见 REPORT §）

- **默认外观**（原版 `camera_shader=true`，lamp 3.7 / bloom 0.34 / exposure 1.17）：HDR relight 把 124 颗点阵 LED
  当点光源照亮屏幕 → 整块屏饱和队色（蓝屏 RGB≈(3,32,190)），LED 灯珠反而偏白；队色差落在屏面而非 LED。
- **native 外观**（`camera_lamp_intensity: 0.0` 原生自发光 + `camera_bloom: 0.05` + `camera_exposure: 1.0`）：
  暗屏 + 饱和彩色 LED 点，与官方 `docs/images/new_armor_digits.png` 和 B 站实拍参考一致。
- 数据集同时提供两套：`<scenario>`（默认）与 `<scenario>_native`（实拍风），`configs/` 内各自 YAML。
- **推荐**：新装甲评测/自瞄主用 native 外观（`configs/<scenario>_native.yaml`，等价于 `camera_lamp_intensity: 0.0, camera_bloom: 0.05, camera_exposure: 1.0`）；默认外观仅作 domain-shift 对照（`REPORT.md` §4/§6）。
- `domain_gap.py` 可对任意帧量化 LED/数字/屏面 RGB 与颜色差响应（用于给检测器调参）。

## 8. 已知限制 / 注意

1. 软渲染下相机实际约 6–15 FPS（请求 15），图像从快照到送达约 0.2–0.3 s；这与真实相机（高帧率、低延迟）不同，py-det 命中率会低于真实系统；GT 不受影响（每帧带精确 stamp）。
2. 采集时云台静止；GT 用最近 /tf（静态姿态），`camera.tf_align_ms` 正常 ≤4 ms；个别录制末尾帧因录制器先退出出现 ~80–285 ms 的 /tf 间隙（云台未动，姿态仍精确，已用叠加图核验）。
3. 平面 4 点 PnP 存在镜像二义：1.5 px 角点噪声下分支翻转约 16–19%，距离误差仍稳健（~1–2%）；评测同时报告翻转率与最佳分支误差。
4. 场景中只开新装甲四板（旧 ARMOR / OUTPOST / RUNE 关闭），`new_armor_x=-2` 等比默认；未引入额外背景干扰物（真实视频中的红桶等干扰不在仿真里）。
5. 未使用 OSMesa fallback：真实仿真器 + Xvfb 路线已完全跑通（含 camera_shader）。
6. 运行自瞄时 `ROS_DOMAIN_ID` 用 87；若同时有别的进程占同一 domain，请改 `SIM_ROS_DOMAIN_ID`/`--domain`；Xvfb 显示号自动避开已占用的 `:9x`。
