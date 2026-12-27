# 重装前哨站自瞄（42mm 吊射）使用手册

> 面向：**重装机器人 + 重云台 + 42mm 大弹丸吊射前哨站**（2027 规则）。
> 开发分支：`outpost_dev`（新增代码已同步推送到 `origin` 与 `mine` 的 `outpost_dev`）。
> 第一原则：**绝不破坏现有自瞄与现有模拟器**。所有重装功能都由独立开关 `outpost_heavy_mode`（默认 `false`）隔离。

---

## 1. 这套自瞄在做什么？和原来的有什么区别？

原来的前哨站自瞄是给**步兵/哨兵轻云台 + 17mm 小弹丸**设计的：云台要不断跟踪旋转的装甲板。如果换成**重云台**，转动惯量大、响应慢，追板会追不上、超调大，命中率掉下来。

重装前哨站自瞄换了一个思路（“站桩预瞄、等板转过来再打”）：

1. **云台不去追旋转的板**，而是提前算好弹道落点角度，把云台摆好**停稳**（驻留不动）；
2. 根据当前跟踪到的前哨站相位与转速（0.8π ≈ 2.513 rad/s），**预测子弹飞到目标位置那一刻**哪块板会正好出现在枪口弹道上；
3. 只在预测命中的时间窗口内打**短促点射**，并做 **42mm 热量保护**。

提供两种预瞄策略，可以在线一键切换、互不影响：

| 策略 | 参数值 | 云台行为 | 特点 |
|---|---|---|---|
| **纯站桩 fixed** | `stance_mode: fixed` | 预瞄角前 1 秒平滑收敛后**彻底锁死**，全程不动（丢锁也保持原角不回中） | 最纯粹地验证“云台完全不动”；只打固定的一个高度层（中板附近），机会约 20 扇窗口/分钟 |
| **俯仰三档步进 pitch_step（推荐）** | `stance_mode: pitch_step` | **yaw 全程不动**，只在两块板经过的约 0.7s 空档里把 **pitch 步进约 1.4°~1.5°** 到下一块板的高度档 | 低/中/高三块板轮流都能打，窗口机会多约 3 倍，实测命中率与稳定性明显更好 |

在模拟器里（42.5mm / 44.5g / 16.5 m/s 弹丸，云台伺服限速压到很慢模拟重云台）实测参考：

- `pitch_step`、云台限速 `1.0 rad/s` 正转：**91.3%**（45 发 42 中，三块板都中）；
- `pitch_step`、云台限速 `0.4 rad/s` 正转：**97.8%**；反转（-2.513 rad/s）：**100%**（46/46）；
- `pitch_step`、云台限速 `0.25 rad/s` 超慢云台：**100%**（45/45）；
- `fixed` 纯站桩首轮实测曾达 33/33 = **100%**，但命中率对首帧锁角高度误差敏感、波动较大（几十 % 到 100% 都有），所以**实战建议用 `pitch_step`**。

窗口时长（默认门限下）约 **130 ms** 一扇，而一发 42mm 弹丸在 4m 处的飞行时间约 **0.20s**，对单发预测点射来说窗口**并不短**。

---

## 2. 2027 规则相关的硬参数（已按规则配置）

| 项目 | 规则数值 | 在代码/配置中的位置 |
|---|---|---|
| 42mm 弹丸直径 | 42.5 mm（`0.0425 m`） | 模拟器 `projectile_diameter` |
| 42mm 弹丸质量 | 44.5 g（`0.0445 kg`） | 模拟器 `projectile_mass` 与规划器 `projectile_mass` |
| 42mm 初速度上限 | **16.5 m/s**（重装装模块化 42mm 后） | 模拟器 `projectile_speed`、参数 `outpost_heavy.v0` 与 `shoot_speed`（须保持一致！） |
| 热量规则 | 每发 +100，上限 **300**，冷却 **100/s**；超 300 锁枪至热量归零 | 规划器 `heat_per_shot / heat_cool_rate / heat_limit_safe`（安全线默认 **290**） |
| 前哨站旋转 | 0.8π ≈ 2.513 rad/s，方向随机整局固定 | 跟踪器 `outpost_v_yaw`（2.513），转向符号 `outpost_spin_sign` |
| 弹量与伤害屏蔽 | 42mm 每局限量、需兑换；规则有“不发射 42mm 导致对方装甲屏蔽 42mm 伤害”的机制 | 战术上保持一定点射节奏，不要长时间一发不打 |

注意：**模拟器 `projectile_speed` 与自瞄 `outpost_heavy.v0` 必须设成同一个值**。改弹速需要改模拟器配置并重启模拟器（在线 `ros2 param set` 只能改自瞄模型，改不了模拟器弹速）。

---

## 3. 为什么不影响现有的东西？（隔离与回滚保证）

1. **总开关 `outpost_heavy_mode` 默认 `false`**。只有显式用新 launch 启动、或手动改它为 `true` 才会进入重装分支。
2. **以下原文件零改动**（`git diff` 为空）：
   - `src/bringup/config/params.yaml`
   - `src/bringup/launch/armor_launch.py`
   - `src/rm_auto_aim/armor_tracker/src/outpost_tracker.cpp`（原前哨站跟踪器核心一行没改）
   - 原检测器源码（`detector.cpp`、`outpost_detector.cpp` 等）
3. 跟踪器和云台控制器里新增的分支全部包在 `if (outpost_heavy_mode)` 里；原 `else` 分支原封不动。
4. **模拟器目录 `~/RM_auto_aim_sim`、`~/RM_Simulation` 零改动**（`git status` 干净）；测试产生的临时配置和日志全在 `/tmp` 下。
5. 模拟器完整备份在：**`~/sim_backup_2026-12-27_1537/`**（含源码、`build`、`install`、`.git` 及 `RM_Simulation`，里面有 `BACKUP_INFO.md` 恢复说明）。
6. 已做原自瞄回归测试（加载完全未改动的原 `params.yaml`）：原四板 **72.7%**、原轻云台前哨站 **76.9%**，表现与原版一致。

### 新增/独立文件清单

- 核心纯算法头文件（不依赖 ROS）：`src/rm_auto_aim/gimbal_controller/include/gimbal_controller/heavy_outpost_planner.hpp`
- 独立单元测试：`src/rm_auto_aim/gimbal_controller/test/test_heavy_outpost_planner.cpp`
- 独立参数文件：`src/bringup/config/heavy_outpost_params.yaml`
- 独立启动文件：`src/bringup/launch/armor_heavy_outpost_launch.py`
- 工具脚本目录：`tools/heavy_outpost/`
  - `make_sim_config.py`：生成重装专用模拟器配置（不动原 `sim.yaml`）
  - `run_sim_heavy.sh`：启动重装场景模拟器（写临时配置到 `/tmp`）
  - `run_eval.py`：自动化闭环命中率测试（自动统计、自动清理进程）
  - `run_matrix.py`：多工况矩阵测试驱动
  - `regression_original.py`：原四板 / 原轻云台前哨站回归测试
  - `live_demo.py` + `run_live_demo.sh` + `x11_sim_input.py`：桌面实时演示面板与窗口工具

---

## 4. 方式一：用你自己的 4060 跑模拟器看效果（最流畅，推荐平时用）

> **一定在你自己的普通终端里启动模拟器，不要在 WorkBuddy 沙箱里启动模拟器。**
> 原因：WorkBuddy 沙箱里没有挂载 `/dev/nvidia*`，沙箱内启动模拟器只能 CPU 软渲染（很卡）；你自己终端启动就能正常走 4060。

我已经在家目录给你放好了现成的配置和启动脚本（全部独立于原模拟器配置）：

- 场景配置：`~/heavy_outpost_cfg/sim_heavy_4060.yaml`
  - 只开前哨站（距离 **4.0m**，红板，转速 **2.513 rad/s**），关闭四板靶与神符；
  - 42mm 弹丸：直径 `0.0425`、质量 `0.0445`、初速 `16.5`；
  - 重云台慢伺服：默认 `servo_max_speed: 1.0`（正常轻云台默认是 `8.0 rad/s`，这里慢了 8 倍模拟重云台；想模拟更慢的重云台，把这个值改成 `0.5` 或 `0.4` 即可）；
  - 开启 `camera_shader`（灯条 HDR 补光，必须开！不开灯条亮度不够，`binary_thres: 140` 会检不到板）。

### 第 1 步：开模拟器（终端 A）

```bash
bash ~/heavy_outpost_cfg/start_sim_4060.sh
```

这个脚本和你平时的 `run_sim_gpu.sh` 用同一套 4060 EGL 环境变量，域也是 `ROS_DOMAIN_ID=10`，只是多传了一个 `config` 指定我们的重装场景配置，**不修改原 `sim.yaml`**。

> 想自己重新生成别的距离/转速/云台速度的场景配置，也可以运行：
> ```bash
> /usr/bin/python3 ~/RM_vision_HBUT/tools/heavy_outpost/make_sim_config.py \
>     --out ~/heavy_outpost_cfg/my_sim.yaml \
>     --servo-speed 0.5 --projectile-speed 16.5 \
>     --spin-omega 2.513274122871834 --distance 4.0 --fire-rate-hz 10.0
> ```
> 生成后把 `~/heavy_outpost_cfg/start_sim_4060.sh` 里的 `config:=` 路径改成 `~/heavy_outpost_cfg/my_sim.yaml` 即可。

模拟器窗口小技巧（MuJoCo 窗口内）：
- 按 **`F`**：在“云台第一人称视角”和“自由视角”之间切换；
- 按 **`Shift + Tab`**：隐藏右侧菜单面板（再按一次恢复）；**`Tab`**：开关左侧菜单；
- **左键拖拽**：旋转视角；**右键拖拽**：平移视角；**中键上下拖拽 / 滚轮**：缩放远近；**右键双击**：镜头中心对准点击的点。

### 第 2 步：启动重装自瞄（终端 B，普通终端即可）

```bash
source /opt/ros/humble/setup.bash
source ~/RM_vision_HBUT/install/setup.bash

# 推荐：俯仰三档步进（yaw 不动，俯仰只在空档切档位，三块板轮打）
ros2 launch bringup armor_heavy_outpost_launch.py \
    use_mujoco:=True use_sim_time:=True use_serial:=False \
    heavy_stance_mode:=pitch_step

# 或者纯站桩模式（预瞄收敛后云台完全不动）
ros2 launch bringup armor_heavy_outpost_launch.py \
    use_mujoco:=True use_sim_time:=True use_serial:=False \
    heavy_stance_mode:=fixed
```

### 第 3 步（可选）：不重启节点在线切换模式/调参（终端 C）

```bash
source /opt/ros/humble/setup.bash
source ~/RM_vision_HBUT/install/setup.bash
export ROS_DOMAIN_ID=10

# 在 pitch_step 和 fixed 之间热切换（规划器会自动重置模式内部状态）
ros2 param set /gimbal_controller outpost_heavy.stance_mode fixed
ros2 param set /gimbal_controller outpost_heavy.stance_mode pitch_step

# 其他常用在线参数（立即生效）
ros2 param set /gimbal_controller outpost_heavy.pitch_trim_deg 0.0     # 俯仰微调补偿(度)，正=抬枪，负=压低
ros2 param set /gimbal_controller outpost_heavy.extra_lead_s 0.0       # 额外时间提前量(秒)，正=更早开枪
ros2 param set /gimbal_controller outpost_heavy.w_gate 0.045           # 横向开火窗口半宽门限(m)
ros2 param set /gimbal_controller outpost_heavy.z_gate 0.030           # 竖直开火窗口半高门限(m)
```

### 怎么在仿真里看命中统计？

模拟器本身会发布 `/sim/statistics`（含 `shots`、`hits`、`outpost_plate_hits`）和 `/sim/shot_count`、`/sim/projectile_hit`。新开一个终端运行：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=10
ros2 topic echo /sim/statistics
```

重装自瞄也会每 3 秒打印一行周期日志：

`重装前哨站[pitch_step] 预瞄 yaw=... pitch=... 实际偏差 ... 驻留=1 窗口均长=...ms 累计击发=...`

还会发布结构化调试话题 `/debug/heavy_outpost`（JSON 字符串，包含窗口开关 `win`、是否击发 `fire`、热量 `heat`、平均窗口时长 `win_avg_ms`、预瞄与实际角度等），可以用 `ros2 topic echo /debug/heavy_outpost` 查看。

---

## 5. 方式二：一键桌面实时演示（带数据面板 + 一键切模式按钮）

仓库里有一个桌面实时演示脚本，会同时打开 **MuJoCo 画面**和右侧的 **实时效果面板**（大字命中率、窗口指示灯、三块板命中数、窗口内云台累计转动角度、窗口时长、热量当前/峰值、底部相机画面，以及 A/B 两个热切换按钮）：

```bash
bash ~/RM_vision_HBUT/tools/heavy_outpost/run_live_demo.sh pitch_step 0.5
# 参数 1：初始模式（pitch_step 或 fixed）；参数 2：云台伺服限速 rad/s（默认 0.5 模拟很慢的重云台）
```

**注意这个脚本的环境特点**：
- 脚本内部使用 `ROS_DOMAIN_ID=42` 隔离（不干扰你平时域 10 的节点）；
- 因为脚本直接运行模拟器进程，如果你在当前机器的沙箱环境跑，会走 CPU 软件渲染——脚本已经限制了软渲染线程 `LP_NUM_THREADS=4` 并加了 `nice` 低优先级，不会把桌面挤卡，但帧率（约 13~20 FPS）不如你自己用 4060 启动模拟器流畅；
- **停止演示**：结束运行该脚本的终端（`Ctrl+C`），脚本会自动只清理它自己拉起的模拟器、自瞄和面板进程，不影响你其它进程。

面板按钮说明：
- **A 纯站桩 fixed / 原始方案：云台不动**：点击后在线热切换到 `fixed`，自动留出约 1.5 秒收敛期再重新统计命中率；
- **B 俯仰三档 pitch_step**：点击后在线热切换到 `pitch_step`，同样自动清零本段统计基线（模拟器官方累计数不动，面板只显示切换后这一段的命中率）；
- **重排左右窗口**：如果 MuJoCo 窗口挡住了面板，点一下它会自动把面板贴到 MuJoCo 右侧。

---

## 6. 自动化测试脚本（想自己批量跑实验、出报告数据用）

所有测试脚本建议先 `source` 好环境、用系统 `/usr/bin/python3` 跑（默认 `python3` 有时会指到缺 ROS/yaml 包的环境）：

```bash
source /opt/ros/humble/setup.bash
source ~/RM_vision_HBUT/install/setup.bash
export LD_LIBRARY_PATH=/opt/ros/humble/lib:${LD_LIBRARY_PATH}
```

### 6.1 单次自动评测 `run_eval.py`

```bash
/usr/bin/python3 ~/RM_vision_HBUT/tools/heavy_outpost/run_eval.py \
    --tag pitch_step_s05 --stance pitch_step \
    --servo-speed 0.5 --measure 45 --warmup 14 --domain-id 42
```

常用参数：
- `--stance`：`fixed` 或 `pitch_step`；
- `--servo-speed`：模拟器云台最大角速度 `rad/s`（模拟重云台多慢）；
- `--spin-omega`：前哨站角速度，默认 `2.513274...`，想测反转传 `--spin-omega -2.513274122871834`；
- `--distance`：目标距离（默认 `4.0` m，实测 4m 效果最好）；
- `--warmup / --measure`：预热秒数 / 正式测量秒数；
- `--domain-id`：默认 `42`，避免和你正在跑的域 `10` 串扰；
- `--connect-only`：**只接入模式**——你自己先用 4060 开好了模拟器，加这个参数脚本就不会去启动/关闭模拟器，只在后台起视觉节点和统计，跑完只杀它自己的视觉节点。用它接你自己的模拟器时注意 `--domain-id` 要和你的模拟器一致（你平时是 `10`）。

跑完会在终端打印 JSON 摘要（命中率、三块板命中分布、窗口时长均值/分位数、驻留占比等），完整结果保存在 `~/heavy_outpost_eval_results/` 下，日志也在那里（不污染 git 仓库）。

### 6.2 原自瞄回归测试 `regression_original.py`

```bash
# 验证原四板自瞄（加载完全未改动的原 params.yaml）
/usr/bin/python3 ~/RM_vision_HBUT/tools/heavy_outpost/regression_original.py --mode armor4 --warmup 14 --measure 35

# 验证原轻云台前哨站自瞄
/usr/bin/python3 ~/RM_vision_HBUT/tools/heavy_outpost/regression_original.py --mode outpost_light --warmup 14 --measure 35
```

### 6.3 核心算法单元测试（不需要 ROS、不需要模拟器，几秒钟跑完）

测试内容：42mm 弹道解算精度（与独立数值积分器交叉验证）、低抛根选择、重云台慢伺服闭环 3D 碰撞积分仿真（含正反转、0.4~8.0 rad/s 云台速度、噪声、风阻失配）、热量上限硬断言、丢锁停火边界：

```bash
cd ~/RM_vision_HBUT
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror \
    -I src/rm_auto_aim/gimbal_controller/include \
    src/rm_auto_aim/gimbal_controller/test/test_heavy_outpost_planner.cpp \
    -o /tmp/test_heavy_outpost_planner && /tmp/test_heavy_outpost_planner
```

---

## 7. 真车接装指南（上场前必读）

### 真车启动命令

```bash
source /opt/ros/humble/setup.bash
source ~/RM_vision_HBUT/install/setup.bash

ros2 launch bringup armor_heavy_outpost_launch.py \
    use_mujoco:=False use_sim_time:=False use_serial:=True \
    heavy_stance_mode:=pitch_step \
    heavy_shoot_speed:=16.5 \
    heavy_spin_sign:=0.0
```

参数说明：
- `use_mujoco:=False`：不启动模拟器假节点，改用真车相机节点（MindVision）；
- `use_sim_time:=False`：真车必须用真实时钟；
- `use_serial:=True`：**启动串口节点 `lc_serial`**（重装独立回调同时发仿真话题 `/gimbal/target_yaw|pitch|fire` 和真实串口控制话题 `control/gimbal_control`，角度符号沿用原串口 `-math_yaw` 约定）。真车串口反馈从 `/gimbal_feed` 读取（重装分支也兼容读 `/gimbal/yaw|pitch`）。

### 上场前必须实测标定的参数（在 `src/bringup/config/heavy_outpost_params.yaml` 里改，或在线 `ros2 param set` 试）

| 参数名（前缀都是 `outpost_heavy.`） | 默认值 | 真车为什么要改 |
|---|---|---|
| `v0`（以及 launch 里的 `heavy_shoot_speed` / `shoot_speed`） | `16.5` | 填**实测 42mm 弹丸初速**。16.5 是规则上限，实际摩擦轮状态可能只有 14~16 m/s，弹速差 1 m/s 在 4m 处落点高度差好几厘米 |
| `shoot_delay` | `0.0` | 拨弹延迟 + 摩擦轮加速响应 + 控制链路延迟（单位秒）。实车常见 0.02~0.08s，弹着总是“晚/滞后于板”时调大 |
| `extra_lead_s` | `0.0` | 额外时间提前量微调（秒）：`>0` 更早开枪（往提前量方向修），`<0` 推迟开枪。横向弹着偏前/偏后主要用它微调 |
| `muzzle_forward` | `0.48` | **枪口到 pitch 转轴的前伸距离（米）**，默认 0.48 是模拟器模型值！真车量真实枪管长度填进去 |
| `muzzle_up` | `0.0` | 枪口相对转轴在炮管上法线方向的竖直偏移（米），真车有偏移就量了填上 |
| `drag_cd` | `0.0` | 空气阻力系数：模拟器设为 0（MuJoCo 里无风阻）；真车有风阻，42mm 弹丸可以先试 `0.2~0.3` 看落点趋势，或者保持 `0` 直接用下面的 `pitch_trim_deg` 补偿总下坠偏差 |
| `pitch_trim_deg` | `0.0` | 俯仰角微调（度）：`>0` 抬高枪管（弹着变高），`<0` 压低（弹着变低）。实车若整体打高/打低，直接调这个最快 |
| launch 参数 `heavy_spin_sign`（对应 `outpost_spin_sign`） | `0.0` | 前哨站转向符号：`0` 自动判定，`+1.0` 或 `-1.0` 手动压死转向。**实战强烈建议测好后手动给定方向**（自动判向开局偶尔慢或判错，判反会完全打不到） |

### 真车已知边界与保护行为

- **适用距离**：4m 左右效果最好；5.5m 以远目前受原前哨站跟踪器圆心/高度估计精度限制，命中率会下降。
- **丢锁保护**：一旦跟踪丢失，云台会**保持上一次预瞄角不动、绝不回中乱甩**，同时**强制停火**；重新捕获后按新圆心重新预瞄。重云台没停稳（实际角度与预瞄角误差超过门限并持续 `settle_hold_s`）绝不开火。
- **42mm 热量保护**：每发 +100、按 100/s 冷却模拟热量，超过 `heat_limit_safe`（默认 290）自动暂停发射，冷却下来再打，防止触发 300 锁枪惩罚。

---

## 8. `heavy_outpost_params.yaml` 主要参数速查

所有参数都在 `/gimbal_controller` 下的 `outpost_heavy` 命名空间里（重装跟踪器行为由 `outpost_heavy_mode: true` 开启）：

| 参数 | 默认 | 含义 |
|---|---|---|
| `stance_mode` | `"fixed"` | `"fixed"` 纯站桩（锁死后云台不动）/ `"pitch_step"` 俯仰三档步进 |
| `lock_fixed_stance` | `true` | fixed 模式下是否彻底锁死预瞄角 |
| `lock_after_s` | `1.0` | 预瞄角收敛多少秒后再锁死（防止把开局没收敛的高度噪声焊死在俯仰里） |
| `pitch_step_switch_bonus_s` | `0.15` | pitch_step 切换目标板档位时的滞回奖励（防止在两个档位之间来回抖） |
| `plate_spacing` | `0.102` | 三块板高度差物理间距（米），用于把模型 dz 吸附到整数倍间距 |
| `base_z_filter_tau` | `0.25` | 模型基准高度滤波时间常数（秒） |
| `v0` / `g` | `16.5` / `9.81` | 弹丸初速 / 重力加速度 |
| `muzzle_forward` / `muzzle_up` | `0.48` / `0.0` | 枪口相对 pitch 轴的位置偏移 |
| `drag_cd` / `air_density` | `0.0` / `1.2` | 风阻系数 / 空气密度（模拟器无风阻所以 `drag_cd=0`；`drag_cd>0` 时规划器内部自动走 RK4 积分） |
| `w_gate` / `z_gate` | `0.045` / `0.030` | 开火窗口横向 / 竖直偏差门限（米，在子弹到达时刻评估） |
| `max_facing_deg` | `55.0` | 只打正面朝向枪一侧的板（板法向与指向枪方向夹角小于该角度） |
| `yaw_settle_tol_deg` / `pitch_settle_tol_deg` | `0.4` / `0.3` | 云台角度误差小于该值才认为到位 |
| `settle_hold_s` | `0.05` | 到位状态持续这么久才判定“驻留完成”，允许开火 |
| `shoot_delay` / `extra_lead_s` | `0.0` / `0.0` | 发射链路延迟补偿 / 额外时间提前量（秒） |
| `max_stamp_age_s` | `0.15` | 目标消息最大允许陈旧时间（秒），超时不视为有效窗口 |
| `fire_pacing_enabled` | `true` | 是否启用点射节流与热量保护（关掉则窗口内连续打，仅用于测理论窗口上限） |
| `shot_min_interval` / `pulse_duration` | `0.12` / `0.03` | 两发最小间隔 / 单次开火脉冲时长（秒） |
| `max_shots_per_window` | `2` | 每扇窗口最多发射几发 |
| `heat_guard_enabled` / `heat_limit_safe` | `true` / `290.0` | 42mm 热量保护开关 / 允许开火的最高热量线（规则锁枪线 300） |

---

## 9. 常见问题排查（FAQ）

**Q1：模拟器开了，但自瞄一直不瞄前哨站 / `armors_num=0` / 检测不到板？**
- 检查模拟器场景是不是只勾了前哨站（`armor_enabled: false, outpost_enabled: true`）。原自瞄有个逻辑：两个靶同时开或同时关时保持原模式，所以请只勾前哨站（模拟器会发 `/sim/outpost_enabled` 自动让检测、跟踪、云台都进入前哨站模式）；
- 检查 `camera_shader` 是否为 `true`！关掉灯条 HDR 补光后，灯条在图像里亮度可能只有十几个像素超 140，前哨站灯条配对会大量漏检。

**Q2：面板红灯“跟踪未锁定 / 正在自动判向”持续很久？**
- 前哨站自动判方向是靠看到不同高度板的位置变化判出来的，仿真软件渲染帧率只有 ~14 FPS 时可能需要 10~25 秒；
- 你已知目标转向（或实战前手动压死）时，把 launch 参数改为 `heavy_spin_sign:=1.0`（逆时针/正方向）或 `heavy_spin_sign:=-1.0`（反转）即可立刻定向。方向给定和实际相反会导致预测方向反了，发现完全打不到时换一个符号试试。

**Q3：模拟器画面很卡、CPU 风扇狂转？**
- 如果你是在 WorkBuddy 对话里让助手启动模拟器，沙箱没有显卡设备节点，只能 CPU 软渲染，必然比独显卡；
- 自己在普通终端用 `bash ~/heavy_outpost_cfg/start_sim_4060.sh` 启动就是 4060 独显，跟以前一样流畅。

**Q4：想彻底回到原来的轻云台/四板自瞄？**
- 直接用你原来的启动命令 `ros2 launch bringup armor_launch.py ...` 即可（它读的 `params.yaml` 里 `outpost_heavy_mode` 默认没有，C++ 代码里默认 `false`）。不需要改任何文件来回切。

---

## 10. 代码回滚点（万一后面改坏了怎么退回）

`outpost_dev` 分支上重装相关的三次里程碑提交（都已推送 `mine` 和 `origin`）：

- `438a944`：纯算法核心规划器头文件 + 独立单元测试（未接入节点，绝对不影响任何运行行为）；
- `9f92a07`：接入云台与跟踪器（默认 `outpost_heavy_mode=false`），新增独立参数、独立 launch、模拟器场景生成与自动评测脚本；首次 MuJoCo 纯站桩实测 33 发 33 中 100%；
- `9cab9b4`：预瞄 1s 收敛后再锁死、丢锁保持原预瞄角不回中、热量与窗口硬断言单测、原四板/轻云台回归测试、`--connect-only` 接入外部模拟器支持；`pitch_step` 矩阵实测 91%~100%。

如需回到某一版：`git checkout <commit> -- <文件路径>`，或者另开分支 `git switch -c test_revert <commit>` 测试，不影响 `outpost_dev` 主线。
