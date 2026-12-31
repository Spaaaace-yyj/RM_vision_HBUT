# 2027 新装甲 C++ 自瞄闭环实测结果（tracker/EKF + 云台/开火）

> 运行环境：真实 MuJoCo 仿真器 + 私有 Xvfb + Mesa llvmpipe 软渲染（`run_autoaim.sh --mode cxx`），
> 检测器 `libarmor_detector.so` 为 2026-12-31 19:15 最终构建（`min_white_dots=14`），
> tracker/controller 为本轮改动后的最终构建。默认外观为主指标；native 为补充。
> 每个场景 12 s（旧模式 10 s），均在无并行构建/测试干扰下运行（个别注明除外）。
> 原始数据：本目录 `*.report.json`（含 monitor 统计）、`*.hits.jsonl`（逐发命中）、`*.tracker.jsonl`（逐条 target 与 GT 对比）、`*.trace.jsonl`、`summary.json`。

## 1. 结论速览（主表 = 最终构建：检测库 19:15 + 弹道修复后的 tracker/controller）

| 场景（默认外观） | 发数 | 命中 | 命中率 | 分板命中 | 跟踪率（总 / 锁定后） | 检测帧率 | 中心误差均值 | 预测脱靶均值 | 命中点 z 均值 | 备注 |
|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---|
| **n3_blue_2.8m run2** | 67 | 67 | **100%** | [13,18,22,14] | 91.8% / 100% | 4.2 Hz | 1.8 cm | 1.6 cm | 0.820 | 0 丢锁；弹道修复后 |
| **n3_blue_2.8m run3** | 69 | 68 | **98.6%** | [14,16,24,14] | 91.7% / 100% | 3.3 Hz | 1.4 cm | 1.2 cm | 0.818 | 0 丢锁；弹道修复后 |
| **n3_blue_3.8m** | 64 | 64 | **100%** | [14,21,16,13] | 88.2% / 100% | 4.4 Hz | 4.7 cm | 4.6 cm | 0.826 | 修复前 0/46；弹道补偿后弹着回板中心 |
| **n3_blue_1.3m** | 71 | 71 | **100%** | [14,22,21,14] | 91.6% / 100% | 4.3 Hz | 1.7 cm | 1.8 cm | 0.808 | 近距 |
| **n7_red_2.8m** | 57 | 53 | **93.0%** | [14,17,13,9] | 79.2% / 83.6% | 3.9 Hz | 7.5 cm | 4.8 cm | 0.820 | 2 次丢锁后重锁；编号 1↔7 误读不再丢锁 |
| **n3_blue_2.8m_native** | 69 | 69 | **100%** | [14,21,20,14] | 89.5% / 100% | 6.1 Hz | 0.7 cm | 0.6 cm | 0.819 | 补充指标 |
| n3_blue_2.8m 低帧率离群（run1） | 20 | 15 | 75.0% | [1,7,6,1] | 26.0% / 29.0% | 5.5 Hz | 12.8 cm | 8.0 cm | 0.760 | **非最终构建**：19:10 检测库 + 并行构建/评测干扰，detector 3-5fps，首锁后丢锁未重锁；不计入主指标 |

- **主指标**：默认外观 2.8 m 最终构建 2 次复测 67/67=100%、68/69=98.6%（合计 135/136=99.3%，0 丢锁）；
  旧基线（改动前）24 发 11 中 = 45.8%。
- **3.8 m**：弹道下坠补偿修复后 64/64 = 100%（修复前 0/46，全部 floor）；2.8 m 两次弹道修复前复测 67/68=98.5%、66/68=97.1%（当时仅擦下沿，已由弹道修复替代）。
- **1.3 m / native**：均 100%；**n7_red** 93.0%（2 次丢锁损失窗口，非编号问题）。
- **弹道/开火**：云台实际 pitch：2.8 m 约 **-0.0169 rad**（-0.015~-0.017）、3.8 m 约 **+0.0013 rad**（+0.0011~+0.0017）；
  新装甲命中点 z 均值 0.81–0.83 m（板中心 0.80 m、板高 99.6 mm → 半高 49.8 mm；hitbox 125 mm）。
  开火条件：`|yaw_ref_-gimbal_yaw| < fire_angle_threshold(0.5) * atan(半板宽/距离)`，且最近板偏离相机-圆心方向 `min_yaw <= max_move_yaw(20°)`；未锁定/目标过期/armors_num=0 立即 `fire=false`。
- **FPS**：检测发布 3.3–7.0 Hz（软渲染相机实际 5–11 fps，`/image_raw` 帧率≈`armors` 消息率，检测器跟得上相机）；
  `/tracker/target` 固定 84–88 Hz（~85 Hz）；云台状态反馈 ~100 Hz；
  `run_autoaim.sh --mode cxx` 默认 `tracker_overlay_debug:=False`，且 `result_img` 仅在有人订阅时才绘制/发布。
- **预测脱靶量**（monitor 复现控制器"弹丸到达时刻"瞄准点 vs GT 板中心）：成功锁定段均值 0.6–4.8 cm（板半宽 6.75 cm / 半高 6.25 cm），与命中率一致；
  跟踪量：中心误差 0.7–7.5 cm、朝向误差（模 90°）0.5–8°、v_yaw 误差 0.01–0.15 rad/s。
- **日志**：本目录 `n3_blue_3.8m.log` 已由 64/64 运行（`/tmp/verify2_38`）的 self_aim+bringup+sim 日志重新合并生成，与 `report.json/trace.jsonl` 一致（此前误放过修复前 0 中日志）。

## 2. 本轮改动（仅新装甲路径生效；旧四板/前哨站默认行为不变）

### 2.1 消息与检测节点
- `auto_aim_interfaces/msg/Armor.msg`：新增 `bool new_armor`（默认 false）。
- `auto_aim_interfaces/msg/Target.msg`：新增 `bool new_armor`（默认 false）。
- `detector_node.cpp`：`armor_msg.new_armor = armor.is_new_armor`；新装甲 `result_img` 仅在**有订阅者**时绘制/编码发布（无订阅者时整段跳过，省 CPU）。未改 `NewArmorDetector` 算法。
- `params.yaml`：`new_armor.min_white_dots: 30 → 14`（检测器点阵拟合需要）。

### 2.2 Tracker（`armor_tracker`）
- 新装甲模式（`new_armor_mode`，仿真 `/sim/new_armor_enabled` 自动跟随，默认 false）：
  - **几何匹配**：忽略 `number` 空/误读，按预测板位置 + 朝向 + 方位角给 4 块模型板打分选 id（位置主导、yaw 轻加权），不再因 1↔3↔7 误读丢锁；`tracked_id` 用最近 9 个非空编号多数投票，仅作显示/上报。
  - **门限与鲁棒更新**：位置/朝向门限（`max_match_distance 0.40 m`、`max_match_yaw_diff 2.6 rad`）；横向/俯仰残差 > `robust.lateral_gate 0.15 m` 整帧拒绝；径向（距离）残差 > 0.25 m 仅平滑降权距离分量；yaw 残差 > 0.35 rad 平滑 Huber 降权（>2 rad 基本忽略）；位置残差 > 0.15 m 时方位/俯仰/距离一起强降权。
  - **固定半径/等高**：新装甲四板 r=0.2 m、l=h=0（`fixed_radius` 可关），圆心只由 EKF 估位置/速度/角速度；初值 v_yaw 方差收紧（std 1.5 rad/s），过程噪声 `sigma2_q_xyz=1.0, sigma2_q_yaw=0.5`，速度状态限幅。
  - **锁定稳定性**：进入 TRACKING 需连续匹配 > `tracking_thres(2)` 帧且连续稳定观测 ≥ `min_detect_time(0.7 s)`；DETECTING 漏检允许短暂容忍，连续漏检超 `lost_time_thres(1.5 s)` 才 LOST；LOST 后下一帧重新 init（不再一次性锁死）。
  - **固定频率发布**：新增 100 Hz 定时器把 EKF 状态（在最近图像时间戳）用常速度模型外推到当前时刻再发 `/tracker/target`（`header.stamp = now`），补偿 4–10 fps 检测间隔与 ~0.2 s 图像延迟；检测断流超 1.5 s 主动判丢。
  - 诊断：`/tracker/info` 与节流日志（匹配失败时的 armors 数/位置/朝向残差/状态）。
- 旧路径（`new_armor_mode=false`）：`matchArmorId`/number 匹配/状态机/旧参数全部保留。

### 2.3 云台/开火（`gimbal_controller`）
- 按 `Target.new_armor` 自动启用新装甲路径（`new_armor_mode` 仅用于强制）：
  - 未锁定 / `armors_num==0` / 时间戳年龄 > 0.5 s：**立即发 `/gimbal/fire=false` 并保持当前瞄准**（旧代码在 LOST 时会沿用上次 fire=true 连射，基线 5 发打地板即此因）。
  - 时间戳年龄补偿：`delay = fly_time + (now - stamp) + new_armor.extra_delay`，同时用于位置提前量与旋转相位；`target_yaw` 选板也计入。
  - **弹道下坠补偿**：新装甲在 `calcAimReferenceAtTime`（轨迹/瞄准参考，最终覆盖 send_pitch）和 `send_pitch` 两处都改用 `calcBallisticPitch(25 m/s, 水平距离, z)`；旧四板仍走 `is_pitch_gain=false` 直瞄不变。参数 `new_armor.ballistic_pitch`（默认 true）。修复后弹着点落在板中心（3.8 m 命中点 z≈0.83，板中心 0.80；此前直瞄落点低于板下沿）。
  - 其余：`max_move_yaw=20°` 开火窗口、`fire_angle_threshold=0.5`、弹速/延迟等沿用原参数。

### 2.4 运行脚本与评测
- `run_autoaim.sh`：`--mode cxx` 默认传 `tracker_overlay_debug:=False`（monitor 不看 overlay 图；需要时用 `CXX_LAUNCH=...` 显式开）。
- `autoaim/self_aim.py`（monitor 模式）：新增跟踪/检测质量诊断：
  - `/tracker/target` 逐条记录到 `tracker.jsonl`：与仿真 GT 对比的中心误差、朝向误差（模 90°）、v_yaw 误差、板位置误差、**预测脱靶量**（复现控制器弹丸到达时刻瞄准点 vs GT 板中心，分横向/径向/垂向）；
  - 跟踪率（总/锁定后）、丢锁次数、锁定间隔；检测消息率/空检率/图像年龄；全部写入 `report.json.monitor` 并打印。
- 新增旧模式回归配置：`configs/old_armor_n3_blue_2.8m.yaml`（旧四板）、`configs/old_outpost_red.yaml`（前哨站）。

## 3. 复现命令

```bash
cd ~/RM_vision_HBUT && source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select auto_aim_interfaces armor_tracker gimbal_controller armor_detector bringup
source install/setup.bash
cd tools/new_armor/sim
# 新装甲主矩阵（默认外观）
./run_autoaim.sh --mode cxx --scenario n3_blue_2.8m --seconds 12 --out /tmp/na_28
./run_autoaim.sh --mode cxx --scenario n3_blue_3.8m --seconds 12 --out /tmp/na_38
./run_autoaim.sh --mode cxx --scenario n3_blue_1.3m --seconds 12 --out /tmp/na_13
./run_autoaim.sh --mode cxx --scenario n7_red_2.8m  --seconds 12 --out /tmp/na_n7
./run_autoaim.sh --mode cxx --scenario n3_blue_2.8m_native --seconds 12 --out /tmp/na_native
# 旧模式短回归
./run_autoaim.sh --mode cxx --scenario old_armor_n3_blue_2.8m --seconds 10 --out /tmp/na_old_armor
./run_autoaim.sh --mode cxx --scenario old_outpost_red --seconds 10 --out /tmp/na_old_outpost
```
`report.json` 中的 `monitor` 字段给出跟踪率/误差/帧率；`summary.json` 为本目录所有场景汇总。

### 3.1 桌面实时看效果（4060 / 核显，三条命令）

```bash
# 终端 1：仿真（默认 n3_blue_2.8m；4060 优先，viewer 60fps / 相机 60fps）
~/RM_vision_HBUT/run_sim_gpu.sh
# 终端 2：自瞄管线
~/RM_vision_HBUT/run_vision.sh
# 终端 3：命中率基准（自动追加到 tools/new_armor/sim/autoaim_results/benchmark_results.csv）
python3 ~/RM_vision_HBUT/tools/new_armor/sim/autoaim/benchmark.py --seconds 60 --tag "我的测试"
```

- 三个终端默认 `ROS_DOMAIN_ID=10`、`ROS_LOCALHOST_ONLY=0`（三个脚本均已强制；手动 `ros2 topic hz` 时也要 `export ROS_LOCALHOST_ONLY=0`）；不要与上面的 `run_autoaim.sh`（私有 Xvfb，domain 87）同时跑。
- 窗口在转但不开火时：先看终端 2 有没有 `检测模式已切换为 NEW_ARMOR`；若没有，检查 `ROS_LOCALHOST_ONLY` 是否一致（不一致会导致 `/image_raw` 订阅数为 0、检测 0 帧、不开火）。
- `run_sim_gpu.sh` 不改系统显卡模式：优先 4060 PRIME offload；若驱动升级后未重启导致 `nvidia-smi` 失败，会自动使用 `~/.cache/rm_vision/nvidia-<内核模块版本>/` 匹配内核的 GL 库；否则用 Mesa 核显。重启后自动走系统驱动。
- 实测（RTX 4060，viewer 60fps / 相机 60fps，overlay 开，12 s）：**91 发 90 中 = 98.9%**（95%CI 94.0–99.8%），四板 [21,27,21,21]，检测 20–36Hz；核显（相机 30fps）2.8m 10 s 55/55=100%（overlay 关）/ 64 发 63 中=98.4%（overlay 开）。
- 窗口里：`Control mode = AUTO (ROS2)`，`Camera view` 可切 `Gimbal`（或按 `F`），左侧 `Armor hit rate` 曲线看命中率；`rqt_image_view /detector/result_img` 可看第一人称检测框。
- 首次 4060 GUI 实测已写入 `benchmark_results.csv`（tag `4060_gui_12s`：12 s / 91 发 / 90 中 / 98.9% / 四板 [21,27,21,21]）。

## 4. 低帧率/异常离群说明

- **run1（75%，20 发 15 中，非最终构建）**：19:10 检测库、且当时有并行构建/测试干扰；检测仅 5.5 Hz 且跟踪只占 26%
  （首锁后中心漂移 → 丢锁，检测未再稳定给出目标；gimbal 追错位置把目标带出视野后检测空检增多）。
  最终库 + 无干扰下同场景：弹道修复后 2 次复测 100%/98.6%，弹道修复前 2 次复测 98.5%/97.1%（合计 268/272=98.5%）。该次暴露的残余风险见 §6。
- 最终库下 n7_red 仍出现 2 次丢锁（跟踪率 83.6%），命中 93.0%；均为检测短暂空检/离群后重锁造成，
  重锁后追踪与命中正常。多帧空检时 tracker 会按 1.5 s 容忍预测，不会立即开火乱打（控制器按 tracking/时间戳停火）。

## 5. 旧模式回归

| 模式 | 命令/场景 | 结果 | 结论 |
|---|---|---|---|
| 旧四板 ARMOR | `old_armor_n3_blue_2.8m` 10 s | 检测 7.0 Hz（空检 14/39）；tracker id=`2`，锁定后跟踪率 **100%**，0 丢锁；发射 43 发命中 18 发（41.9%） | 18/43 属**旧管线**（旧灯条检测器 ~7 fps、`is_pitch_gain=false` 无弹道补偿、2.8 m 擦下沿），**非本次改动引入**；模式自动切换 `NEW_ARMOR→ARMOR` 正常，旧检测/编号匹配/跟踪状态机/云台直瞄逻辑未被新路径影响，持续开火、命中有效 |
| 旧前哨站 OUTPOST（10 s 短测） | `old_outpost_red` 10 s | 检测 5.3 Hz；`outpost_tracker` 在 TRACKING/TEMP_LOST 间正常切换；10 s 内未完成方向锁定（`directionLocked=false`），按原逻辑不发目标/不开火，0 发 | 前哨站代码/参数本轮未改；旧 `outpost_tracker` 方向锁定需要多次换板投票（原逻辑），10 s 内未完成属旧逻辑特性；检测/跟踪/模式切换未报错 |
| **旧前哨站 OUTPOST（25 s 复测）** | `old_outpost_red_25s` 25 s | 检测 7.1 Hz；锁定后跟踪率 **100%**、0 丢锁；方向锁定后正常开火：**109 发 26 中 = 23.9%**，26 次命中全部 `target_type="outpost"`（旧前哨站管线/旧参数） | 旧前哨站链路完整可用（检测→outpost_tracker→controller→开火→命中 outpost）；命中率属旧管线参数水平，非本次改动引入；新装甲路径完全未介入 |

## 6. 遗留风险 / 后续

1. **首次锁定/离群鲁棒性**：默认外观下 tracker 依赖多帧 yaw 收敛（0.7 s warmup）；若首锁恰逢 PnP yaw/位置离群或检测长时间空检，可能丢锁并在目标被带出视野后难以重锁（#0、n7 2 次丢锁）。后续可加：多帧初始化最小二乘/圆拟合、自适应丢失门限、检测端时序多数投票。
2. **径向距离漂移**：已用固定半径 + 距离鲁棒降权 + 横向拒绝抑制（最终库中心误差 0.7–7.5 cm）；长时运行/移动目标仍需调 `new_armor.ekf.r_distance_base` 与 `robust.*`。
3. **弹道模型近似**：`calcBallisticPitch` 以云台枢轴为原点、未扣枪口前伸 0.48 m；远距略偏保守但已在 3.8 m 命中（弹着 z≈0.83）。真实弹丸有空气阻力/初速标定，实车需重标 `shoot_speed` 与枪口偏移。
4. **帧率上限**：软渲染相机 5–11 fps；检测 3.3–7.0 Hz 受相机限制（overlay 已关、结果图按订阅者绘制）。真实相机 60+ fps 时 tracker 100 Hz 发布与 EKF 参数需按实际噪声重标（`new_armor.*` 均可调）。
5. **检测器全量域**：detector-sim 报告 default 全量 primary 84.4%/FP 28、native 全量 40.2%；本自瞄矩阵为 2.8/1.3/3.8 m 单目标关键场景，FP 场景下的跟踪鲁棒性待全量评测。
6. **旧前哨站**：10 s 短回归未完成转向锁定（0 发）；建议合并前用原 `outpost_mode:true` 配置跑长时（≥20 s）或实车确认。
7. **实车**：新装甲默认 `new_armor_mode:false`；实车启用可 `ros2 param set /armor_detector new_armor_mode true`（tracker/controller 会自动跟随 `Armor.new_armor`/`Target.new_armor`；也可设 `new_armor_mode:=true` 强制）。相机内参/外参、枪口偏移、弹速需按实车标定。
