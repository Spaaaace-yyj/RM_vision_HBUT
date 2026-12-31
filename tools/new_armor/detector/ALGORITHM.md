# 算法细节 / C++ 移植参考（对应 `new_armor_detector.py`, sha256 `fe3f657a0466baaa…`）

> 本文件给 ros-integrator 做 C++ 移植与参数核对用；与 `new_armor_detector.py` 一一对应。
> 所有阈值默认值见 `params_default.json`；坐标单位：图像 px（8-bit 通道 0–255）。
> 纯 OpenCV + NumPy，无 scipy / 无 DL / 无外部模型文件；数字模板由官方点阵坐标程序生成。

## 0. 几何常量（官方 2027 点阵屏）

```
PITCH=6.4mm; 数字 12 行, 笔画宽 3 灯; 行 r 中心 z=(5.5-r)*p (r=0..11)
灯环: 上下直排各 16 颗 z=±7.5p=±48.0mm, x=(i-7.5)p, i=0..15
      左右直列各 14 颗 x=±8.5p=±54.4mm, z=(j-6.5)p, j=0..13
      倒角 4 颗 (±8.0p, ±7.0p)=(±51.2, ±44.8)mm
ring_outer 外接矩形 = ±56.2 x ±49.8 mm = 112.4 x 99.6 mm   ← 输出角点语义 (sim GT 主语义)
inner opening = 111 x 96 mm (±55.5, ±48.0)                 ← 比 ring_outer 小 1.3%w/3.75%h
规范视图: 2 px/mm over ring_outer → RECT_W=225, RECT_H=200; 中心 (112.0, 99.5)
  x_px = 112.0 + 2*s*x_mm*?  实际: x_px = RECT_CX + 2*s*x_mm + dx;  y_px = RECT_CY - 2*s*z_mm + dy
```
（代码中 `RECT_CX=(225-1)/2=112.0, RECT_CY=(200-1)/2=99.5`；`s` = 内容相对四边形的尺度。）

数字点阵（官方附录 3；`#`=亮灯）：
```
1: ...### / ..#### / .##### / ###### / ##.### / ...### ×7       col_offset=-3.5
3: .######. / ######## / ##....## / ......## / ......## / ..#####. / ..#####. / ......## / ......## / ##....## / ######## / .######.  (-3.5)
4: .......##. / ......###. / .....####. / ....#####. / ...##.###. / ..##..###. / .##...###. / ##....###. / ########## / ########## / ......###. / ......###.  (-4.5)
7: ######## ×3 / .....### ×9                                      col_offset=-3.5
```

## 1. 主流程（`_detect_impl`）

```
输入 BGR frame
scale = min(1, 1920/max(H,W)); work = resize(frame, scale)
r,g,b,red_diff=r-max(g,b),blue_diff=b-max(r,g)            # float32
# --- pass strict ---
masks.red  = (red_diff>48) & (r>105);  masks.blue = (blue_diff>40) & (b>95)
cands = propose(masks, work, close_kernels=(3,7,13))
dets  = [evaluate(frame, cand) for cand in cands]  # 原生分辨率 ROI 精修/验证/数字
NMS(dets, bbox IoU 0.25), 按 confidence 降序
# --- pass loose（仅当 strict 没有任何"带编号"检出时；暗屏稀疏 LED / native 外观）---
masks.red  = (red_diff>14) & (r>25);   masks.blue = (blue_diff>12) & (b>20)
close_kernels=(3,5,9,15,21); 合并 strict+loose 检出再 NMS
```

### 1.1 候选生成 `_propose_color`

```
for k in close_kernels:
    m = morphologyEx(mask, CLOSE, ellipse(k))
    cc 连通域; 对每个 comp:
        过滤: bw,bh>=9(work px), area>=90, area<=0.2*area(frame), bbox 长宽比∈[0.20,1.75]
        取外轮廓 cont, hull
        quad = extreme_quad(hull)    # TL=argmin(x+y), TR=argmax(x-y), BR=argmax(x+y), BL=argmin(x-y)
        若 (对边比>1.45 或 内角<56° 或 >124°) → 回退 minAreaRect(hull) 的 4 角
        再按 quad 边长/角度/长宽比过滤
去重: 同 bbox IoU>0.55 只留 k 小(更贴合)的; 每色最多 10 个; quad 换算回原生坐标
```

### 1.2 边缘精修 `_refine_quad(resp_map, quad)`（核心，迭代 3 次）

对 4 条边 i（a=q[i], b=q[i+1]，顺时针保证外法向 n=(u.y, -u.x)）：
```
e=b-a; L=|e|; u=e/L; n=(u.y,-u.x)                    # 外法向
ts = linspace(0.14, 0.86, 72) 沿边采样(避开倒角)
lin  = clip(0.28*L, 2.5, 26)                          # 向内搜索 (Bloom/光晕可能较宽)
lout = clip(0.12*L*0.8, 2.0, 9.0)                     # 向外搜索
lam  = -lin .. +lout step 0.25
prof[t,λ] = bilinear(resp, base[t] + λ*n)             # 沿法向亮度剖面
bg   = median(prof[λ>0.55*lout])                      # 外侧背景
peak = max(prof[λ∈[-0.85*lin, 0.15*lout]])            # 内侧灯环峰值
thr  = bg + 0.50*(peak-bg);  contrast=peak-bg
从最外侧 λ 向内侧扫，找第一个 prof>=thr 的 λ 区间并线性插值 → 亚像素边缘点
valid: contrast > edge_min_contrast(16)
每边 IRLS(Huber δ=0.6, 8 次) 全最小二乘直线拟合 (valid>=10 点)，rms=截断残差 RMS, inl=残差<1.3 比例
相邻边直线求交 → 4 角点; move=|新角-旧角|; 收敛 move.max()<0.02 提前结束
```
输出 `rinfo`: rms[4], ninl[4], ring_cov=mean(ninl/72), ok_sides, move。
**失败回退**：某边有效点<10 → 该边用粗四边形的边（不参与拟合）；`ok_sides<3` 丢候选。

## 2. 双响应通道 + 环几何（`_evaluate` → `_analyze_quad`）

```
base_map = R (red) / B (blue);   alt_map = G  （G=白核 LED 通道，仿真/高光/whiteness 更亮）
q_b, ri_b = refine(base_map, rough_quad)              # pass1
分析(q): Hm = homography(q → 225x200);  warp base & G; geom = measure_ring_geometry({base:G})
q_g, ri_g = refine(alt_map, rough_quad)               # pass2
若 q_g 有效且其几何满足 x_ok&y_ok&s_x,s_y∈[0.84,1.16] → use = q_g（q_g≈ring_outer；实拍/仿真都成立）
否则 use = q_b 或按几何有效性/对比度择优
```

### 2.1 环芯几何 `_measure_ring_geometry(maps)`（关键创新 → 角点语义校准）

四边形在 Bloom 外缘时（实拍 R/B 精修）比物理灯环大 10–15%；直接输出会偏大。改为测**环芯中心线**：
```
左右环列: 对 rows 55..146 求列均值剖面 → 在窗口 left=[0,50] / right=[174,224] 取峰值
          (只在中间行取：数字行不进入左右环列)
每个通道给 (x_left, prom_l, x_right, prom_r)；
score_x = min(prom_l,prom_r) - 1.5*(x_left + (W-1-x_right))    # 靠边先验，防数字/屏幕亮斑当环
选 score_x 最大的通道 → s_x=(x_right-x_left)/(4*54.4);  cx=(x_left+x_right)/2
上下环行: 用环列范围 [cx±2*s_x*48] 且避开数字列 |x-cx|>2*s_x*32+4 的列求行均值剖面
          → top=[0,46] / bottom=[154,199] 峰值 (同 score_y 选择通道) → s_y,cy
缺轴回退: default_content_scale=0.88 + 中心;  x_ok/y_ok 记录
ring_outer 矩形 (规范视图):
  x0 = cx - s_x*2*56.2;  x1 = cx + s_x*2*56.2
  y0 = cy - s_y*2*49.8;  y1 = cy + s_y*2*49.8
```
**输出角点**：把 `ring_outer` 四角经 `Hinv = inv(Hm)` 反投影回原图（`cv2.perspectiveTransform`）。
=> 实拍 4K：角点 = 物理灯环外缘（比 50% bloom 外接框小 ~10–14%）；仿真：≈ GT `ring_outer`（误差 0.3–0.8px）。
参数 `corner_mode="halo"` 可改为直接输出精修四边形（调试用）；`corner_shrink` 预留。

### 2.2 环带 / 安全内区 `_ring_stats(wresp, geom)`

```
band = (|y-y_top|<=5) | (|y-y_bot|<=5) | (|x-x_left|<=5) | (|x-x_right|<=5)   # 环带
safe = y>=y_top+14 & y<=y_bot-14 & x>=x_left+14 & x<=x_right-14              # 内区(避开环辉光)
ring_level = p75(wresp[band]);  bg = p25(wresp[safe]);  contrast = ring_level - bg
```
几何无效时回退：`d≈100*(1-s_y)` 的距离带。

## 3. 抗干扰门控（`_evaluate` 中的 reject 顺序）

1. `ok_sides>=3`；角点位移 `max|q_ref-rough| <= 0.40*mean_side`；`mean(rms)<=2.0`；`ring_cov>=0.45`
2. 精修四边形：`min(w,h)>=10px` 原生；`w/h∈[0.18,1.75]`；内角∈[45°,135°]
3. `contrast = max(con_base, con_alt) >= 28`（红桶 ≈ 15/45 → 不过或进入下一步被拒）
4. 队色：环带 `median(R)/median(B)`（红）或反比（蓝）`>=1.15`（sim whiteness25 ≈1.3–1.5，实拍 ≈2–4）
5. 中心 55% 亮像素占比（亮阈值 `bg+0.55*contrast`）`<=0.86`（红桶≈0.7–1.0，真板≈0.13–0.6）
6. 数字：对 base/G 两图分别分类，取 corr 最大者；`number=""` 当 `corr<0.52 或 margin<0.10`
7. **无编号检测强门控**（防红桶/蓝贴纸/背景物体）：
   `contrast>=70` 且 `ring_cov>=0.78` 且 `geom_valid==1` 且 `ring_px>=24`
   → 极端斜视侧板 (11–17px, geom 无效或 ring_px<24) 会被拒（参考边缘版同样漏检）
8. 小目标 (`halo min(w,h)<55px`)：数字用 bbox 先验；角点 = 精修四边形 × `small_plate_corner_scale=0.92`
   （参考 overlay ≈ 0.91w/0.94h of 50% bloom 外接框；sim 小目标亦按此，误差 ~1px）
9. 置信度：`0.30 + 0.30*ring_score + 0.10*shape_score + 0.30*num_score`，`ring_score=clip((contrast-25)/110)`，
   `shape_score=clip(1-rms/1.6)`，`num_score=clip((corr-0.25)/0.65)`；`number==""` 时 conf≤0.62；
   `conf<0.35` 丢弃；NMS bbox IoU>0.25。

**红桶为何被拒**：R 通道环带对比≈15（无环结构，G 通道≈45）→ 几何 `x_ok/y_ok` 失败或 contrast<70/ring_cov<0.78，且 digit_corr≈0 → 无编号门控拒绝。
**蓝贴纸（0.27s）**：ring_px≈17、geom_valid=0 → 无编号门控拒绝（已修复）。
**残留**：frame158 蓝贴纸被判成 blue 7（digit_corr 偶然过 0.52 且数字非空绕过无编号门控）→ 全片 1/1460 FP。

## 4. 数字识别 `_classify_digit(resp, stats, geom)`

```
D  = clip((resp-bg)/max(ring_level-bg,1), 0, 1.6)
Dm = dilate(D, ellipse(5,7))                      # 容忍 PWM 横条纹/点阵间隙 (水平±2,垂直±3px)
hot= (D>0.50) & safe → dilate ellipse(7,7)        # 合并点阵 LED 成数字连通域
连通域: area>=40; w<=170,h<=190; w/h∈[0.28,1.33]; 中心距 (RECT_CX,RECT_CY) <=(62,60)
取最大域 + 与其 bbox 重叠的次域 → 数字 bbox (x0,y0,x1,y1)
bbox 合理性: w/h∈[0.35,1.20]; h∈[85,185]; 中心偏移 |dx|<=30,|dy|<=24
对齐先验:
  环几何有效: s_x,s_y,dx,dy = geom; 搜索 s*=1±0.05(5档), dx±4(5档), dy±4(5档)
  否则(小目标/几何无效): s_y=clip((bh-6)/(2*(70.4+4.8)),0.55,1.08); dx=0; dy=bbox中心-RECT_CY;
        s*=1±0.10(5), dx±10(5), dy±8(5)
对每个 digit d∈{1,3,4,7}:
  对每档 (s,dx,dy): 在规范视图点阵位置 px=RECT_CX+2*s*x_mm+dx, py=RECT_CY-2*s*z_mm+dy
      采样 v = bilinear(Dm, px, py)  (Dm 已 max-pool → 局部 LED 亮度)
      corr = point-biserial corr(pattern_bits, v)   # 零均值归一化相关
  取该 digit 最优 corr；所有 digit 取 argmax；margin=best-second
接受: corr>=0.52 且 margin>=0.10 → number=str(best_digit); 否则 ""
```
- 实拍 4K 前板：1 的 corr 0.86–0.98，7/4/3 0.0–0.5，margin 大。
- 1↔7 误判来源：极端斜视侧板（个别帧 ring_px≥24 但 50% 压缩数字，7 的"顶横+右竖"相关略高）与少数远/模糊帧；
  全片 27/1542（1.7%），均发生在无 GT 的斜视/侧板上，前板 1 稳定。
- 3/4/7 在仿真实测全部正确（corr 0.84–1.00）。

## 5. 速度

4K 原生单进程：~325ms/帧（中位；候选 5–7 个，bucket 会消耗一次双通道精修；前板成功帧 ~280–360ms）。
1280×1024 仿真：默认外观 60–170ms/帧；loose 回退 100–250ms/帧。
可用 `work_max_dim`（默认 1920 已用于候选）+ 原生 ROI 精修的层级结构；C++ 版建议：
- 候选阶段在 1/2 分辨率做 mask+闭运算+凸包（OpenCV 原生很快）；
- 精修在原生 ROI 内（≤200×200）做，逐点双线性 + 4 边×72 采样×~100 λ 点；
- 数字分类 4 digits × 5×5×5 档 × ~100 采样点（可预生成点阵坐标表，见 `DIGIT_PATTERNS`）。

## 6. C++ 移植清单（与代码对应）

1. 常量：§0；`DIGIT_PATTERNS`/`DIGIT_COL_OFFSET` 可硬编码为 12×N 的 bit 矩阵与 mm 坐标表。
2. 候选 mask 与闭运算、连通域、凸包极值/MBR 回退（`_propose_color`）。
3. 精修（`_refine_quad`）：双线性采样 + HCC 阈值 + Huber IRLS 直线 + 求交；注意外法向 `(u.y,-u.x)` 与顺时针角点顺序。
4. 规范视图（225×200）warp 5 张 float 图（R,G,B,red_diff,blue_diff）；`_measure_ring_geometry`、`_ring_stats`。
5. 数字分类（`_classify_digit`）；`Dm` 用 5×7 椭圆核 dilate。
6. 门控与打分（§3）；`ring_outer` 反投影输出（`perspectiveTransform` + `invert(Hm)`）。
7. 参数：`params_default.json` 全部可调；建议把 `no_number_*`、`digit_accept_*` 暴露为 ROS 参数。

## 7. 已知局限（与 README §5 对应）

- 远距小目标（仿真≥5.8m / 板宽 <~25px）漏检；数字板宽 <~30px 不可辨。
- 极端斜视（yaw≳65–70°，环宽 11–17px）：无编号门控直接丢弃 → 漏检（避免蓝贴纸类 FP）。
- 1↔7 误判 27/1542（斜视/远帧）；frame158 蓝贴纸误判 blue 7（1 次）。
- 参考 480p 小目标 recall ~0.67、角点中位误差 ~7px（分辨率极限，非主要验收目标）。
- 实拍参考 overlay 语义（≈0.91×bloom 外接框）比本实现 `ring_outer` 略大 ~5–10%；如需视觉对齐参考，
  可在输出角点加统一放大系数（不破坏 sim GT/PnP 时应保持 1.0）。
