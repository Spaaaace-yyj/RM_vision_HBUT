# C++ NewArmorDetector 仿真域打磨记录（2026-12-31）

改动文件（仅这两个源码 + 本目录产物）：
- `src/rm_auto_aim/armor_detector/include/armor_detector/new_armor_detector.hpp`
- `src/rm_auto_aim/armor_detector/src/new_armor_detector.cpp`

> 构建：`source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select armor_detector`
> （2026-12-31 19:15 构建安装；`build/armor_detector/libarmor_detector.so` + `new_armor_offline` 已更新）
> 评测脚本：`tools/new_armor/ros/eval_sim_cpp.py`（默认二进制即安装后的 `new_armor_offline`）。

## 1. 结论（改前 → 改后）

| 测试 | 指标 | 改前（基线 94c0dda） | 改后 |
|---|---|---|---|
| **default minimal**（7 场景/128 GT） | primary | 66/99 = 66.7% | **97/99 = 98.0%** |
| | 总检出 | 71/128 | **118/128** |
| | 颜色 / 编号 | 100% / 97.2% | **100% / 98.3%** |
| | FP | 0 | **0** |
| | 角点误差 mean / median / p95 | 2.03 / 1.18 / 5.31 px | **0.58 / 0.25 / 2.21 px** |
| | 单帧耗时（1280×1024） | ~14–18 ms | **~13 ms** |
| **native sample**（9 场景/26 GT，PNG） | primary | 0/19（总 0/26） | **19/19（总 22/26）** |
| | 颜色 / 编号 / FP | – | **100% / 100% / 0** |
| | 角点误差 mean / median / p95 | – | **0.39 / 0.28 / 0.58 px** |
| **default full**（33 场景/1497 GT，JPEG） | primary | 未测（Python 原型 recall 0.698） | **928/1099 = 84.4%** |
| | 总检出 / 颜色 / 编号 | – | 1149 / 100% / 91.6% |
| | FP / 角点 mean | – | **28 / 1.67 px**（median 0.34，p95 6.59） |
| **native full**（33 场景/1323 GT，JPEG） | primary | 未测（Python 原型 0.506） | **384/954 = 40.2%**（已知弱项） |
| | 总检出 / 颜色 / 编号 | – | 427 / 100% / 96.7% |
| | FP / 角点 mean | – | **5 / 2.22 px**（median 1.53，p95 5.48） |
| **实拍 4K samples49**（1s/帧） | 检出帧 | 48/49，52 检测，编号 1=28/3=1/7=5 | **与基线逐帧完全一致**（0 帧差异） |
| | 38s / 46s 角点 | 74.6×71.8 / 66.3×64.5 px | **74.6×71.8 / 66.3×64.5 px** |
| | 4K 单帧耗时 | 60.3 ms | **59–62 ms（空闲）**；机器有 sim 负载时 ~78 ms |
| **native 7.3m / default 7.3m** | – | 漏检 | 仍基本不可用（板宽 ~18 px，超分辨极限） |

复现 JSON（本目录）：
- `eval_sim_cpp_minimal_final.json`（default minimal）
- `eval_sim_cpp_native_sample_final.json`（native sample）
- `eval_sim_cpp_full_default_final.json`（default 全量 33 场景）
- `eval_sim_cpp_full_native_final.json`（native 全量 33 场景）

```bash
python3 tools/new_armor/ros/eval_sim_cpp.py --data-root tools/new_armor/sim/data/minimal \
  --out tools/new_armor/ros/eval_sim_cpp_minimal_final.json
python3 tools/new_armor/ros/eval_sim_cpp.py --data-root tools/new_armor/sim/data/sample_native \
  --out tools/new_armor/ros/eval_sim_cpp_native_sample_final.json
# 全量（/tmp/new_armor_sim/full，66 场景）：按目录名 _native 后缀分 default/native
```

## 2. 根因分析（改前漏检/误拒）

用 `new_armor_offline --include-rejected` + 独立探针（打印每个候选的 `used_white_map / used_resp_dots / dot_inliers / dot_count / rect_expand_used / quad`）定位：

1. **default 漏检主因不是候选，而是白点灯环拟合失败**：57 个漏检中 40 个走到 resp 回退（`map=False`），因为过曝屏的 resp 一整片高亮、内区 `bright≈0.9x / median≈ring_peak` 被拒；而 white 图明明有清晰白点灯环。
   - 旧 `fitRingByDots` 白点连通域过滤 `w,h≤40, area≤500` 把 3.8m 处粘成短条/成团的灯珠丢掉（3.8m 只剩 16–23 个有效点 < `min_white_dots=30`）。
   - 旧拟合只解“各向同性缩放+平移”并丢弃仿射交叉项；当候选四边形相对灯环有旋转/梯形/偏移（来自过曝 bloom、相邻板粘连、`refineQuad` 锁到屏幕边缘）时匹配失败或拟合偏斜：`sx/sy` 不匹配、`ring_coverage 0.5–0.7`、`digit_coverage` 刚好 <0.55，随后又被无编号门控（`cov≥0.80`）二次拒绝。
2. **native 全灭主因**：
   - 暗屏候选生成用 `MORPH_CLOSE(11)` 会把 1–2 px 的稀疏灯珠“闭运算腐蚀断”，灯环不连通，候选四边形只剩数字/侧边一小块（面积 ~560 而非 ~2500）。
   - 暗屏下 `fitRingResp` 在稀疏亮点上目标函数很尖，粗搜索 (s 步长 0.05 / dx,dy 4 px) 直接漏掉灯环；且 native 候选框紧贴灯环，正视图采样被边缘裁切，`outside` 采样落到画布边缘亮灯上（`outside_mean≈143`）。
   - 全量 native 是 **JPEG（4:2:0 色度模糊）**：灯珠 resp 峰值从 184 降到 ~128、p99.5 仅 ~75，旧自适应阈值 0.32×p99.5≈24 只能分出 10–11 个点（<14）；提高到 0.55×p99.5≈42 可分 36–45 个点。
3. **全量 error case**：点阵域候选拟合失败后回退 `fitRingResp` 会锁到局部亮区并偶发通过门控 → 角点误差 10–39 px 与 FP（尤其 native 全量 222 个 >5px 角点、FP=58；default 13 个坏回退命中、FP 26）。点阵域禁用回退后 native 角点 mean 5.98→2.22、FP 58→5；default FP 56→28、角点 1.95→1.67。

## 3. 算法改动摘要

1. **点阵灯环单应拟合（替换旧 `fitRingByDots`）**：
   - 亮点检测放宽（面积 2–900、w/h≤70；白点自适应阈值 `clamp(0.42·p99.5, 55, white_dot_thres)`；resp 自适应阈值 `clamp(0.55·p99.5, 20, 90)`），`min_white_dots 30→14`。
   - 已知物理先验：环+数字 LED 全在 6.4 mm 半整数网格（环角 4 颗在整数格），物理范围 ±54.4/±48 mm。点云凸包（`approxPolyDP` 4 边，失败退回 `minAreaRect`）初始化 `物理 LED 中心矩形 → 正视图` 单应；迭代“互近邻格点匹配（容差 0.36×当前 pitch）+ RANSAC 单应（重投影 1.5 px，固定 RNG 种子复现）”，取格点内点最多的单应。
   - 几何/尺度校验：环外缘投影在画布 ±50 px 内、尺寸 40–520 px、面积 0.08–2.6×画布、凸且同向、`sx/sy∈[0.25,1.42]`、内点 ≥ max(8, 0.42×亮点数)。不满足返回 invalid。
   - 全 affine/透视都能吸收候选框的旋转/剪切/梯形；对相邻板混入亮点、bloom 成团质心偏移（落在非格点半格点，被互近邻+内点比例剔除）鲁棒。
2. **场景分域 + 正视图外扩自适应重试**：
   - 新 `white_dot_domain`：全图白点采样 `max≥150 且 白点(>120)占比 ∈(1e-5, 0.05)` → 仿真 default（全图白点占比 ~0.02–0.05%）；实拍整幅画面偏亮（白点占比 ~55%）→ 不走点阵路径。
   - 点阵域（default / native）：候选正视图外扩 `rect_expand=1.28`，拟合失败再用 `rect_expand_retry=1.80` 重试一次，解决候选框相对灯环偏移/裁切（如 default 过曝屏候选框只有灯环 0.9× 且偏心）。
   - 实拍域：**保持原路径**（不外扩、直接 `fitRingResp` + 原 `resp_scale_corr 0.90/0.94` bloom 收缩），因此实拍与基线逐帧完全一致。
   - 点阵域拟合失败时**不再回退连续亮环拟合**（直接判负），消除坏拟合命中与 FP。
3. **native 暗屏候选生成**：`cnt(resp>50) ∈ (30, 0.3%×总像素)` 判暗屏（原 0.1% 对 native 1.3m 不够）；暗屏用 `MORPH_DILATE(9)` 连接稀疏灯珠（替代会腐蚀断灯环的 `CLOSE(11)`），并跳过基于等值线的 `refineQuad`（稀疏点环上会锁到局部）；粗四边形直接用于点阵拟合。
4. **native resp 点阵路径**：仅暗屏且正视图 resp 背景中位数 ≤45（排除 default 过曝屏/实拍）时尝试；验证 `wp≥32, cov≥0.6, ring_mean-gap≥0.25·ring_mean`。
5. **保留优化**：8U 响应图、双阈值候选+去重、NMS、实拍 bloom 收缩提前到采样前等均未改；新增参数全部放在 `NewArmorDetector::Params` 默认值。
6. **调试字段**（`DebugDetection`）：新增 `used_resp_dots / dot_count / dot_inliers / quad / rect_expand_used`，方便后续定位。

## 4. 参数/接口影响（给 aim-tracker / lead）

- **无需改 `detector_node.cpp`/msg**；新增参数（`rect_expand=1.28, rect_expand_retry=1.80, dot_white_rel=0.42, dot_white_min_level=55, dot_resp_rel=0.55, dot_resp_min_level=20, resp_dot_max_bg=45, dot_match_frac=0.36, dot_match_min_px=2.2, dot_match_max_px=4.2, dot_refine_iters=6`）不在 `detector_node` 的 declare 列表里，自动用 `Params` 默认值。
- **params.yaml 需要一处改动**（由 aim-tracker 负责）：`new_armor.min_white_dots: 30 → 14`（默认已 14；YAML 的 30 会覆盖默认值，导致 3.8m/侧板白点 <30 时 node 路径漏检）。`white_dot_thres: 140.0` 保持不变即可（现在是自适应阈值上限，141 附近无影响）。
- 实拍路径行为不变；`min_white_dots` 变小只影响白点/亮点拟合触发条件（白点路径另有 `p99.5≥45` 与环对比度校验，实拍不会误入）。

## 5. 已知弱项 / 遗留

1. **native 全量 primary 仅 40.2%**（sample PNG 19/19）：全量 native 是 JPEG 4:2:0，小目标（3.8–5.8 m、侧板/高转速）灯珠被色度模糊后点阵匹配失败率高；`n3_blue_3.8m_native`、`n1/n4_blue_2.8m_native`、`n3_red_whiteness25_native`、`n4_blue_static_0deg_native`、`n7_blue_whiteness0_native` 等场景偏弱。优先看 default 时该域可作 domain-shift 次要指标。
2. **default 全量**：primary 84.4%，`n4_red_tilt25` 0/16、`n4_blue_static_29deg` 0/7（倾角/斜视下点阵拟合未成功，点阵域又不回退）；3.8m/4.8m/5.8m 远距与高转速下仍有漏检；`n3_red_whiteness25` 检出 15/15 但编号全空（亮度/白化下点阵数字不可辨，按设计输出空编号，不误报）。
3. **default 全量 FP=28**（minimal FP=0）：集中在 1.3/1.8 m 近距（四板 bloom 粘连/重复候选，`n3_blue_1.3m`、`n4_red_1.3m`、`n3_blue_1.8m`）与 7.3 m 超远距（`n3_blue_7.3m` 10 个，板宽 ~18 px，越分辨极限）；NMS/候选去重对极高重叠大板仍可能留 1 个副检。
4. **角点误差**：minimal/native-sample mean <0.6 px；全量 default mean 1.67 px（median 0.34，p95 6.59），近距 1.3/1.8 m 与 74° 静态侧板个别 5–10 px（高覆盖但拟合略偏）；native 全量 mean 2.22 px（median 1.53，p95 5.48）。
5. **速度**：仿真 1280×1024 平均 ~13 ms/帧（点阵路径比原 `fitRingResp` 搜索更快）；实拍 4K 59–62 ms/帧（空闲，与原路径一致；机器满载 sim 时 ~78 ms）。未新增多线程/下采样。
6. **未改动**：`detector_node`、`params.yaml`、tracker/bringup、`tools/new_armor/sim/run_autoaim.sh`（由 aim-tracker 负责）；未 git commit/push（lead 统一提交）。全量数据在 `/tmp/new_armor_sim/full`，未入库。
