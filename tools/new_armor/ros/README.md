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

未修改：`armor_tracker`、`gimbal_controller`、`tools/new_armor/detector`、`tools/new_armor/sim`、`~/RM_auto_aim_sim`。

## 2. 构建

```bash
cd /home/twy/RM_vision_HBUT
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select armor_detector bringup
source install/setup.bash
```
（`-Wall -Werror` 通过；`new_armor_offline` 安装到 `install/armor_detector/lib/armor_detector/`。）

## 3. 启动与模式切换

```bash
# 仿真（私有 Xvfb 由 sim-harness 脚本管理，不占用桌面 DISPLAY=:1）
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

### 6.2 仿真 GT 评测（C++，`eval_sim_cpp.py`）

命令：
```bash
python3 tools/new_armor/ros/eval_sim_cpp.py --data-root tools/new_armor/sim/data/minimal --out tools/new_armor/ros/eval_sim_minimal.json
```
默认外观 minimal（7 场景，128 个 GT 板；含 extreme 侧板）：
- 检出 70/128（primary 66/99 = 66.7%，extreme 4/29）；颜色 100%（70/70）；编号 98.6%（69/70）；误检 FP=0；角点误差 mean 1.74 px / median 1.06 px / p95 5.24 px。
- 分场景：n4_blue_static_57deg 11/11（0.42 px）、n3_blue_2.8m 12/12、n1_blue_offaxis_right 13/18、n7_red_offaxis_left 14/17、n7_red_3.8m 7/16、n1_red_2.8m 7/17、n3_blue_3.8m 6/20。
- 额外距离：`n4_red_1.3m` 41/41（0.71 px，全中）；`n3_blue_7.3m` 0/55（7.3 m 时板宽 ≈18 px，LED 间距 ≈1.4 px，超出模板法分辨极限，漏检）。
- 漏检原因（`eval_sim_minimal.json` 的 `miss_reasons`）：① 仿真里相邻板 bloom 粘连，高阈值候选被另一块板/局部区域占据；② 白点匹配 <24 时回退 resp 路径，仿真屏幕整体过曝使 `bright≈0.95` 被拒；③ 大视角侧板/小目标。native 外观无白点（已加暗场景回退）。
- 实拍/仿真样例：`samples/sim_default_n3_blue_2.8m.png`、`samples/sim_native_n3_blue_2.8m.png`。

### 6.3 仿真自瞄端到端（真实 MuJoCo 仿真器 + C++ 管线，native 外观）

命令：
```bash
cd tools/new_armor/sim
./run_autoaim.sh --mode cxx --scenario n3_blue_2.8m_native --seconds 14 --domain 87 --out /tmp/na_autoaim_native2
```
结果（`/tmp/na_autoaim_native2/report.json`）：
- 自动切换日志：`检测模式已切换为 ARMOR` → `检测模式已切换为 NEW_ARMOR`（跟随 `/sim/new_armor_enabled`）；tracker/controller 同步切到 ARMOR。
- `/detector/armors` 11 条消息，末帧：`type=small, number=3`，pose 相机系 (x≈-0.17, z≈2.84 m)；`/tracker/target` tracking=True、id=3、armors_num=4、odom 位置 (3.16,-0.12)。
- 命中：`shots=16, hits=8, hit_rate=0.50`，`new_armor_plate_hits=[0,0,2,6]`，`projectile_hit` 中 `target_type="new_armor"` 8 次。
- 检测器 FPS 在软渲染 + 低优先级下仅 1–2 fps（每帧约 50 ms + 队列），命中率受限；native 外观下板更小更暗，检测帧数少。
- 默认外观（`n3_blue_2.8m`）离线/自动切换均正常；全链路自动切换已验证。

另一次默认外观（`n3_blue_2.8m`，8 s，`--out /tmp/na_autoaim_default`）：
`shots=11, hits=4, hit_rate=0.364, new_armor_plate_hits=[0,0,0,4]`；`/detector/armors` 27 条、
`/tracker/target` 23 条；末帧 `small/3`，tracker `tracking=True`。两次 run 均确认
`检测模式已切换为 ARMOR → NEW_ARMOR` 且无残留进程。

## 7. 旧模式回归

- `new_armor_mode` 默认 `false`；未收到 `/sim/new_armor_enabled=true` 时，`applyTargetMode` 走原 ARMOR/OUTPOST 逻辑；`params.yaml` 的旧四板/前哨站参数未改。
- 旧 `Detector`/`OutpostDetector` 检测、旧 PnP（135×55 / 225×55）与 yaw 优化代码未改动；`PnPSolver` 仅新增新装甲分支与无 TF 回退（有 TF 时路径与之前一致）。
- `armor_launch.py` 仅关闭 `emulate_tty`（输出格式），节点/话题/参数不变。
- 本次未改动 tracker/controller；自动切换日志显示旧 ARMOR 模式启动与切换正常。
- 建议最终由 lead 用原 `outpost_mode: true` 配置跑一次旧四板/前哨站仿真或实车确认（本次时间未覆盖旧四板实车回放）。

## 8. 已知局限 / 后续

1. 仿真默认外观红/蓝板因相邻板 bloom 粘连，primary 召回约 67%；需在候选生成阶段用白点聚类分板或更细的多尺度阈值。
2. native 外观依赖暗场景回退（阈值 12、闭运算 11），仅单场景验证；7.3 m 远距离不可用。
3. 实拍角点按参考伪 GT 经验收缩（0.90/0.94），物理尺度仍需实拍 GT 标定；PnP 默认 112.4×99.6，改 111×96 需同步参数。
4. 4K 60 fps 实时性不足（~10 fps）；建议 1080p 或检测前下采样/ROI。
5. 中文标签用内嵌位图字形，仅支持 红/蓝/号/1/3/4/7；marker 文本用 ASCII。
