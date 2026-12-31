# 2027 新装甲板（点阵屏）ROS2/C++ 接入

本目录是 ROS2/C++ 接入的验证脚本、样例与说明；核心实现位于
`src/rm_auto_aim/armor_detector/`，`bringup` 参数/launch 已同步更新。
旧四板 / 前哨站行为默认不变：`new_armor_mode: false`。

## 1. 改动文件

| 文件 | 说明 |
|---|---|
| `src/rm_auto_aim/armor_detector/include/armor_detector/armor.hpp` | `Armor` 新增 `is_new_armor`、`color`、`corners[4]`（TL,TR,BR,BL） |
| `.../include/armor_detector/new_armor_detector.hpp` + `src/new_armor_detector.cpp` | `NewArmorDetector`：纯传统视觉（OpenCV，无 DNN）新装甲检测器 + 中文标签绘制 |
| `.../include/armor_detector/new_armor_glyphs.hpp` | 自动生成的 26px 位图字形（红/蓝/号/1/3/4/7），用于标签“红 1 号 / 蓝 7 号” |
| `.../include/armor_detector/pnp_solver.hpp` + `src/pnp_solver.cpp` | 新装甲 PnP（默认 112.4×99.6 mm ring_outer，可参数化为 111×96）；旧 SMALL/LARGE 路径不变；无 TF 时回退相机坐标系（离线工具/视频用） |
| `.../include/armor_detector/detector_node.hpp` + `src/detector_node.cpp` | `new_armor_mode` 参数、`/sim/new_armor_enabled` 自动切换（三模式：NEW_ARMOR/OUTPOST/ARMOR）、新装甲发布 `/detector/armors`、`/detector/result_img`、`/detector/marker`；new 模式不访问旧 detector 调试数据 |
| `.../tools/new_armor_offline.cpp` + `CMakeLists.txt` | C++ 离线检测工具 `new_armor_offline`（图片/目录/视频 → 标注图/视频 + JSON + 汇总） |
| `.../tools/new_armor_aim_video.cpp` + `CMakeLists.txt` | **C++ 自瞄视频工具 `new_armor_aim_video`**：检测 → PnP → 速度跟踪 → 提前量+弹道下坠 → 模拟云台限速/FIRE → 720p 标注视频 + 逐帧 JSON（全 C++，用测评视频直接看自瞄效果） |
| `src/bringup/config/params.yaml` | 新增 `new_armor_mode: false` 与 `new_armor.*` 参数段；旧四板/前哨站参数未改 |
| `src/bringup/launch/armor_launch.py` | 仅把 `emulate_tty=True` 改为 `False`（本沙箱 pty 兼容，不影响逻辑） |
| `tools/new_armor/ros/eval_sim_cpp.py` | 用仿真 GT 评测 C++ 检测器（召回/颜色/编号/角点/误检/漏检原因） |
| `tools/new_armor/ros/samples/` | 实拍/仿真标注样例图 |

新装甲自瞄闭环（2026-12-31 晚，本轮）新增/修改：
- `auto_aim_interfaces/msg/{Armor,Target}.msg`：新增 `bool new_armor`。
- `armor_tracker/{tracker,tracker_node}.{hpp,cpp}`：新装甲几何匹配（忽略 number 误读/空）、鲁棒门限与平滑降权、固定半径/等高、warmup 锁定、100 Hz 外推发布 `/tracker/target`；旧四板/前哨站路径不变。
- `gimbal_controller`：按 `Target.new_armor` 启用新装甲瞄准（未锁定停火、时间戳年龄补偿、弹道下坠补偿 `new_armor.ballistic_pitch`）；旧模式 `is_pitch_gain=false` 直瞄不变。
- `detector_node.cpp`：填 `new_armor`；`result_img` 仅在无订阅者时跳过绘制/发布。
- `bringup/config/params.yaml`：新增 `/armor_tracker.new_armor.*`、`/gimbal_controller.new_armor.*` 参数段；`new_armor.min_white_dots: 14`。
- `tools/new_armor/sim/run_autoaim.sh`（cxx 默认 `tracker_overlay_debug:=False`）、`autoaim/self_aim.py`（monitor 跟踪/脱靶诊断）、`configs/old_armor_*.yaml`、`configs/old_outpost_red.yaml`、`autoaim_results/`（本轮实测报告）。
未修改：`tools/new_armor/detector`（Python 原型）、`new_armor_detector.cpp/hpp`（由 detector-sim 负责）、`~/RM_auto_aim_sim`。

## 2. 构建

```bash
cd /home/twy/RM_vision_HBUT
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select armor_detector bringup
source install/setup.bash
```
（`-Wall -Werror` 通过；`new_armor_offline` 安装到 `install/armor_detector/lib/armor_detector/`。）

## 3. 启动与模式切换

> 桌面实时看效果（4060/核显，推荐）：终端 1 运行 `~/RM_vision_HBUT/run_sim_gpu.sh`，终端 2 运行 `~/RM_vision_HBUT/run_vision.sh`（默认 `ROS_DOMAIN_ID=10`、`ROS_LOCALHOST_ONLY=0`，脚本已统一）；详见 `tools/new_armor/README.md` §2.0。
> 下面的 `run_autoaim.sh` 是私有 Xvfb 上的自动评测（domain 87），两者不要同时运行。

```bash
# 自动评测（私有 Xvfb 由 sim-harness 脚本管理，不占用桌面 DISPLAY=:1）
cd tools/new_armor/sim
./run_autoaim.sh --mode cxx --scenario n3_blue_2.8m_native --seconds 14 --domain 87
```
`run_autoaim.sh --mode cxx` 内部启动 `ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True`。

模式规则（`ArmorDetectorNode::applyTargetMode`，订阅 latched Bool）：
- `/sim/new_armor_enabled = true` → **NEW_ARMOR**（优先；若 `/sim/armor_enabled` 也为 true（旧四板或新四板），会 WARN “NEW ARMOR 与旧 ARMOR 同时启用，优先使用新装甲模式”）。
- `/sim/armor_enabled = true && /sim/outpost_enabled = false` → **ARMOR**（旧四板）。
- `/sim/outpost_enabled = true && /sim/armor_enabled = false` → **OUTPOST**。
- 都不勾 / 同时勾 → 保持当前模式。
- 注意 `/sim/armor_enabled = 旧四板 || 新四板`，不能单独用于区分新旧，必须看 `/sim/new_armor_enabled`。
- 手动切换：`ros2 param set /armor_detector new_armor_mode true`（或 `outpost_mode`），三模式互斥。
- 默认：`new_armor_mode: false`、现有 `outpost_mode: true`（params.yaml）完全保留。

新装甲输出：
- `/detector/armors`：`type="small"`，`number="1/3/4/7"`，`pose` 来自新 PnP（112.4×99.6 mm 模型），`yaw_raw/yaw_best` 由 15° 上仰 yaw 优化填充。
- `/detector/result_img`：绿色四边形 + 左上角黄点/其余白点 + “红 1 号 / 蓝 7 号”标签（new 模式即使 `debug=false` 也发布）。
- `/detector/marker`：RViz CUBE + TEXT（文本 `new red 1` 等 ASCII）。
- new 模式下不发布/不读取旧 `binary_img`、`debug_lights`、`debug_armors`、`number_img`，避免访问旧 detector 空数据。

## 4. 算法概要

1. **双特征图**：颜色超量 `resp=max(R-max(G,B), B-max(R,G))`（实拍饱和 LED）与白点 `white=min(R,G,B)`（仿真 HDR/白点灯环）。
2. **候选**：`resp` 基础阈值 + 高阈值（0.55·max，收缩 bloom 防相邻板粘连）双通道；闭运算 → 外部轮廓 → 凸包/四边形近似；重叠候选去重（保留更紧者）。
3. **角点精修**：沿四边法向找“局部峰值×`edge_peak_frac`（0.5）”亚像素等值线 → Huber 鲁棒直线拟合 → 求交。
4. **灯环网格拟合**：
   - 白点灯环（仿真）：white 图白点连通域质心外接范围初始化（LED 中心外接 108.8×96 mm）→ 迭代最近邻 + 仿射最小二乘 → 固定种子 RANSAC 单应精修（带仿射回退与合理性校验）。
   - 连续亮环（实拍）：在 `resp` 正视图上搜索 (scale,dx,dy) 最大化 `ring_mean - outside_mean`（惩罚缩小退化解）。
5. **最终角点**：把物理灯环外缘 (±56.2, ±49.8 mm) 经拟合网格 + 粗四边形单应逆映射回原图；实拍路径再乘经验 bloom 收缩（`resp_scale_corr_x=0.90, y=0.94`，按参考视频伪 GT 标定）。
6. **数字**：官方附录 3 点阵模板（1/3/4/7，12 行、列数 6/8/10/8、间距 6.4 mm），在灯环网格上采样 ON/OFF cells 的 max 响应，取 contrast 最大者；输出 score/margin/coverage 做验收。
7. **验证与拒桶**：内区（±38 mm）亮占比与中位数（红桶/白块 solid 亮物 `bright≈1.0, median≈ring_peak` 被拒）、灯环覆盖率、白点环 ring-gap 对比度、数字得分/间隔/coverage、几何尺寸/长宽比；NMS。
8. **性能优化**：特征图 8U 饱和减法（SIMD）、拟合阶段窄窗口 (3×3)、先粗糙后精细网格搜索、双阈值候选去重、暗场景（native/无 Bloom）自动降阈值+加大闭运算核。

## 5. 离线工具 `new_armor_offline`

```bash
source install/setup.bash
BIN=install/armor_detector/lib/armor_detector/new_armor_offline

# 单帧
$BIN --input /tmp/na_frames/f_38.png --output /tmp/ann.png --json /tmp/det.json
# 视频片段（4K 全片建议 stride/max-width；1920 下 ~24 fps）
$BIN --input /home/twy/下载/rm_pick_test.mp4 --stride 15 --max-width 1920 --json /tmp/seg.json
# 图片目录（仿真帧）
$BIN --input tools/new_armor/sim/data/minimal/n3_blue_2.8m/frames --json /tmp/dets.json --include-rejected
# 调参示例
$BIN --input frame.png --response-thres 30 --close-ksize 9 --edge-frac 0.6 ...
```
常用参数：`--response-thres`、`--close-ksize`、`--edge-frac`、`--ring-scale-min/max`、`--min-digit-score`、`--min-digit-margin`、`--max-interior-bright`、`--cell-radius`、`--max-width`、`--stride`、`--max-frames`、`--save-rectified <dir>`、`--include-rejected`。

## 6. 验证结果

### 6.1 实拍 4K 视频（`/home/twy/下载/rm_pick_test.mp4`）

> 2026-12-31 14:00 更新：把实拍 bloom 收缩（0.90/0.94）提前到灯环采样/内区/数字之前以后，实拍远帧漏检基本修复；
> 1s 抽样 49 帧：**48/49 帧检出红 1**（此前 11/49）；38s 角点 73.7×71.2 px、46s 65.2×64.2 px、10s 55.3×59.3 px。

| 帧 | 结果 | 角点尺寸 | 置信度 |
|---|---|---|---|
| 38 s | red 1 | 73.7×71.2 px（目标≈76×74；未修正前 84×76） | 0.20 |
| 42 s | red 1 | 73.0×75.6 px | 0.21 |
| 46 s | red 1 | 65.2×64.2 px | 0.21 |
| 10 s | red 1 | 55.3×59.3 px | 0.12 |
| 48 s | red 1 | ~66×62 px | 0.24 |

- 4K 单帧：约 60–75 ms（C++ 多线程/8U 优化后，原 345 ms）；1080p/1920 约 40–80 ms；仿真 1280×1024 约 14–55 ms。
- **C++ 自瞄视频演示**（`new_armor_aim_video`，全片 1460 帧，stride=2）：
  跟踪覆盖 1266/1460（86.7%）、FIRE 1160 帧（79.5% 全片，91.6% 跟踪帧）、检测均值 74 ms/帧；
  输出 `tools/new_armor/demo/rm_pick_test_aim_720p.mp4`（15 MB，H.264）、`rm_pick_test_aim.json`。
  注：视频无真实云台/相机内参，PnP 默认 fx=fy=2304、cx=1920、cy=1080 近似；云台与 FIRE 为限速+误差阈值仿真，
  目标编号在 HUD 用稳定多数投票；真实部署需标定内参并在实车闭环验证。
- 参考视频 187 样本（inpaint，伪 GT）标定：修正前 pred/GT 尺寸比 1.19w/1.17h；修正后对角点收缩约 0.90/0.94（仍有 ~1.07/1.10 偏大；小目标 22–53 px 召回低，属已知局限）。
- 样例：`samples/real_f38_red1.jpg`、`samples/real_f46_red1.jpg`。

### 6.2 仿真 GT 评测（C++，`eval_sim_cpp.py`；2026-12-31 19:15 最终检测库）

> 完整改动/根因/指标见 [`DETECTOR_SIM_TUNING.md`](DETECTOR_SIM_TUNING.md)，最终 JSON 为本目录 `eval_sim_cpp_*_final.json`。

```bash
# default minimal（7 场景 / 128 GT）、native sample（9 场景 / 26 GT）
python3 tools/new_armor/ros/eval_sim_cpp.py --data-root tools/new_armor/sim/data/minimal \
  --out tools/new_armor/ros/eval_sim_cpp_minimal_final.json
python3 tools/new_armor/ros/eval_sim_cpp.py --data-root tools/new_armor/sim/data/sample_native \
  --out tools/new_armor/ros/eval_sim_cpp_native_sample_final.json
# 全量 33 场景（/tmp/new_armor_sim/full，按目录名 _native 分 default/native）
```

| 测试 | 基线（94c0dda） | 最终检测库 |
|---|---|---|
| default minimal primary | 66/99 = 66.7% | **97/99 = 98.0%**（hit 118/128；color 100%；num 98.3%；FP=0；corner mean 0.58 px，median 0.25 / p95 2.21；~13 ms/帧） |
| default 全量 33 场景 / 1497 GT | 未测（Python 0.698） | hit 1149；primary **928/1099 = 84.4%**；color 100%；num 91.6%；FP=28；corner mean 1.67 px（median 0.34 / p95 6.59） |
| native sample（9 场景 / 26 GT） | 0/26 | hit 22/26；primary **19/19**；color/num 100%；FP=0；corner 0.39 px |
| native 全量 33 场景 / 1323 GT | 未测（Python 0.506） | hit 427；primary **384/954 = 40.2%**（JPEG 弱项）；color 100%；num 96.7%；FP=5；corner 2.22 px |
| 实拍 4K samples49 | 48/49 帧检出，52 检测 | **与基线逐帧完全一致**（48/49，编号 1=28/3=1/7=5；38s 角点 74.6×71.8、46s 66.3×64.5 px；4K 59–62 ms/帧） |

- 算法要点：6.4 mm 物理点阵网格 + 凸包单应初始化 + 互近邻/RANSAC 单应；default 点阵域候选外扩 1.28（失败重试 1.80），实拍域保持原 1.0 + `fitRingResp`；native 暗屏膨胀(9) 替代闭运算(11)、跳过等值线 refineQuad；点阵域失败不回退亮环拟合（消 FP/坏拟合）。
- 已知漏检/FP：`n4_red_tilt25` 0/16、`n4_blue_static_29deg` 0/7、3.8–5.8 m 远距/高转速部分漏；`whiteness25` 检出 15/15 但编号空；FP 28 集中 1.3/1.8 m 近距粘连与 7.3 m 超远；native 全量偏弱。详见 `DETECTOR_SIM_TUNING.md`。

### 6.3 仿真自瞄端到端（真实 MuJoCo 仿真器 + C++ 管线，2026-12-31 19:15 最终检测库）

> 完整报告/原始数据见 `tools/new_armor/sim/autoaim_results/`（`README.md`、`summary.json`、`*.report.json`）。
> 命令：`cd tools/new_armor/sim && ./run_autoaim.sh --mode cxx --scenario <场景> --seconds 12 --out <dir>`。
> 默认外观为主指标；每场景 12 s；无并行构建/测试干扰。自瞄链路：`/image_raw`→NewArmorDetector(112.4×99.6 mm PnP)→tracker 11D EKF（100 Hz 外推发布）→gimbal_controller（弹道下坠 + 年龄补偿 + 停火门控）→`/gimbal/target_yaw|pitch`、`/gimbal/fire`→仿真。

| 场景（默认外观，最终构建） | 发数 | 命中 | 命中率 | 分板命中 | 跟踪率（总/锁定后） | 检测帧率 | 中心/预测脱靶均值 | 命中点 z 均值 |
|---|---:|---:|---:|---|---:|---:|---|---:|
| n3_blue_2.8m run2 | 67 | 67 | **100%** | [13,18,22,14] | 91.8% / 100% | 4.2 Hz | 1.8 / 1.6 cm | 0.820 |
| n3_blue_2.8m run3 | 69 | 68 | **98.6%** | [14,16,24,14] | 91.7% / 100% | 3.3 Hz | 1.4 / 1.2 cm | 0.818 |
| n3_blue_3.8m | 64 | 64 | **100%** | [14,21,16,13] | 88.2% / 100% | 4.4 Hz | 4.7 / 4.6 cm | 0.826 |
| n3_blue_1.3m | 71 | 71 | **100%** | [14,22,21,14] | 91.6% / 100% | 4.3 Hz | 1.7 / 1.8 cm | 0.808 |
| n7_red_2.8m | 57 | 53 | **93.0%** | [14,17,13,9] | 79.2% / 83.6%（2 次重锁） | 3.9 Hz | 7.5 / 4.8 cm | 0.820 |
| n3_blue_2.8m_native | 69 | 69 | **100%** | [14,21,20,14] | 89.5% / 100% | 6.1 Hz | 0.7 / 0.6 cm | 0.819 |
| n3_blue_2.8m 低帧率离群（run1，非最终构建） | 20 | 15 | 75.0% | [1,7,6,1] | 26.0% / 29.0% | 5.5 Hz | 12.8 / 8.0 cm | 0.760 |

- 旧基线（改动前，n3_blue_2.8m 12 s）：24 发 11 中 = **45.8%**；早期轨迹为「检测 4.7 Hz 只在检测帧发目标 + 无图像延迟补偿 + 按 number 匹配（1↔3↔7 误读丢锁）+ 丢锁后沿用上次 fire=true」，导致云台在两次检测之间持续瞄准旧点连射、丢锁后对地板连发。
- 关键修复：`Armor/Target.new_armor` + 新装甲几何匹配/鲁棒 EKF + 100 Hz 状态外推发布 + 未锁定停火/时间戳年龄补偿 + 新装甲弹道下坠补偿（`is_pitch_gain=false` 旧直瞄在 3.8 m 下坠 11.3 cm 超出板半高，修复前 0/46，修复后 64/64）。最终生效路径在 `calcAimReferenceAtTime`（轨迹参考会覆盖 `send_pitch`），参数 `new_armor.ballistic_pitch` 默认 true；云台实际 pitch 2.8 m ≈ **-0.0169 rad**、3.8 m ≈ **+0.0013 rad**，命中点 z 均值 0.81–0.83 m（板中心 0.80）。
- 开火条件：`|yaw_ref_-gimbal_yaw| < fire_angle_threshold(0.5) * atan(半板宽/距离)` 且最近板 `min_yaw <= max_move_yaw(20°)`；未锁定/目标过期/armors_num=0 立即停火。
- 检测帧率 3.3–7.0 Hz 受软渲染相机上限限制（`/image_raw` 实际 5–11 fps，armors 消息率≈相机帧率）；`/tracker/target` 固定 84–88 Hz（~85 Hz）；云台反馈 ~100 Hz；`run_autoaim.sh --mode cxx` 默认 `tracker_overlay_debug:=False`，`result_img` 仅在有订阅者时绘制/发布。
- 低帧率/同机干扰下仍有离群风险：run1（19:10 检测库 + 并行构建/评测干扰）仅 20 发 15 中（75%），当时 detector 3–5 fps、跟踪率 26%（首锁后中心漂移丢锁、目标被带出视野）；最终库无干扰下 2 次弹道修复后复测 100%/98.6%，另 2 次弹道修复前复测 98.5%/97.1%，合计 268/272=98.5%。详见 `autoaim_results/README.md §4–6`。`autoaim_results/n3_blue_3.8m.log` 已换为 64/64 运行的日志，与 report/trace 一致。
- 旧模式回归见下节；`new_armor.*` 参数、诊断指标与遗留风险见 `autoaim_results/README.md`。

## 7. 旧模式回归（2026-12-31 晚，本轮改动后）

- 新装甲路径全部由 `new_armor_mode` / `Target.new_armor` 门控：`new_armor_mode` 默认 `false`，旧四板/前哨站匹配、EKF、直瞄（`is_pitch_gain=false`）、参数均保持原行为；`applyTargetMode` 规则不变（`/sim/new_armor_enabled` 优先，其次旧四板/前哨站，都不勾保持）。
- 旧四板 `old_armor_n3_blue_2.8m`（10 s）：模式自动切到 ARMOR，tracker id=2、锁定后跟踪率 100%、0 丢锁，发射 43 发命中 18 发（41.9%）。18/43 属**旧管线**（旧灯条检测器 ~7 fps、`is_pitch_gain=false` 无弹道补偿、2.8 m 擦下沿），**非本次改动引入**；连续开火与命中正常。
- 旧前哨站 `old_outpost_red`（10 s）：`outpost_tracker` 在 TRACKING/TEMP_LOST 间正常切换；10 s 内未完成转向锁定（旧逻辑需多次换板投票定方向），0 发、未验证命中，仅验证检测/跟踪/模式切换未报错。
- 旧前哨站 `old_outpost_red_25s`（25 s 复测）：检测 7.1 Hz，锁定后跟踪率 100%、0 丢锁；方向锁定后正常开火 **109 发 26 中 = 23.9%**，26 次命中全部 `target_type="outpost"`（旧前哨站管线/旧参数）；确认旧前哨站链路未被破坏，命中率属旧管线水平。
- 前哨站代码与参数本轮未改；建议实车再确认。

## 8. 已知局限 / 后续

1. 检测器（detector-sim 负责）：default minimal primary 98%/FP0；default 全量 primary 84.4%/FP28；native 全量 40.2%（JPEG 弱项）。全量 FP 场景下的 tracker 鲁棒性待评测。
2. 新装甲自瞄低帧率/离群鲁棒性：首锁依赖 0.7 s warmup；偶发 PnP yaw/位置离群或长空检仍可能丢锁（弹道修复后 2 次 2.8m 复测 98.6–100%、135/136；加上修复前 2 次，4 次合计 98.5%；n7 93%、2 次重锁；一次高负载 75%）。后续可加多帧初始化/圆拟合与检测端时序投票。
3. 弹道：`calcBallisticPitch` 以云台枢轴为原点、未扣枪口前伸 0.48 m（3.8 m 实测仍 100%，弹着 z≈0.83）；实车需标定弹速/枪口偏移。
4. 帧率：软渲染相机 5–11 fps 限制检测 3.3–7.0 Hz；真车高帧率下需按实际噪声重标 `new_armor.*`（尤其 `ekf.*`、`robust.*`、`min_detect_time`）。
5. 旧前哨站 25 s 复测已完成转向锁定并开火（109 发 26 中=23.9%，全部命中 outpost；0 号板 0 中为旧管线已知问题，10 s 短测未锁定方向）；旧前哨站命中率属旧管线/旧参数水平，实车建议再确认。
6. 实拍角点按参考伪 GT 经验收缩（0.90/0.94），物理尺度仍需实拍 GT 标定；PnP 默认 112.4×99.6，改 111×96 需同步参数。
7. 4K 60 fps 实时性不足（~10 fps）；建议 1080p 或检测前下采样/ROI；中文标签用内嵌位图字形，仅支持 红/蓝/号/1/3/4/7。
