# gimbal_handeye_calibration

面向“二轴云台 + pitch 固连相机”的手眼标定包。只新增了本包，没有修改工程内其他源码。

支持两种标定靶：

- **`target_type: "board"`（默认、推荐）**：一块平面的 AprilTag 网格板，一帧里可使用多个 tag 的角点做 PnP；
- **`target_type: "single"`**：单个 AprilTag，保留兼容。

核心目标：求 pitch_link 到相机的外参，即

- `T_pitch_camera_optical`：pitch_link -> camera_optical_frame，可直接用于 PnP 结果转换；
- `T_pitch_camera_link`：pitch_link -> camera_link，可直接填进现有 URDF/xacro 的 `camera_joint`；
- 同时输出 `T_base_target`，即固定标定靶（板或单 tag）在 odom/base 下的位姿，用于检查模型一致性。

## 1. AprilTag 板配置

### 1.1 板坐标系和 ID 排列

程序采用与 OpenCV `GridBoard` 一致的布局：

- 板坐标系原点：板左下角外边缘；
- `x` 向右，`y` 向上，`z` 垂直板面朝外；
- marker ID 按**行优先、从左上角开始**排列：先从左到右，再从上到下；
- `board_separation` 是相邻两个 marker **边缘之间的间隙**，不是中心距；
- `marker_size` 是**单个 marker 黑色正方形的边长**，不是板的总尺寸。

例如 3×3 板：

```text
top-left:      id 0   id 1   id 2
               id 3   id 4   id 5
bottom-right:  id 6   id 7   id 8
```

对应配置：

```yaml
target_type: "board"
dictionary: "DICT_APRILTAG_36h11"

board_rows: 3
board_columns: 3
marker_size: 0.10          # 单个 marker 黑色方块边长，单位米
board_separation: 0.02     # marker 边缘之间的间隙，单位米
board_first_marker_id: 0   # 不填 board_marker_ids 时，从该 ID 开始顺序编号
min_visible_board_markers: 2
```

如果你的板 ID 不是从左上角开始顺序递增，请显式列出所有 ID，顺序必须是**从左上角开始的行优先顺序**：

```yaml
# 例如 2 行 3 列，顶行 ID 3,4,5，底行 ID 0,1,2
board_rows: 2
board_columns: 3
board_marker_ids: [3, 4, 5, 0, 1, 2]
```

注意：

- 显式 `board_marker_ids` 的长度必须等于 `board_rows * board_columns`；
- **不要把 `board_marker_ids` 写成空列表 `[]`**。ROS 2 无法区分空序列和未设置参数。不需要显式 ID 时，直接省略这个 key（或保持注释状态），程序会使用 `board_first_marker_id + 顺序编号`；
- 板的实际行列、marker 尺寸和间隔必须与配置一致，否则 PnP 结果和最终外参都会错；
- 一帧至少需要检测到 `min_visible_board_markers` 个属于该板的 marker 才允许采集。通常建议设为 2 或更大；设为 1 时等价于只使用可见的那个 tag。

### 1.2 使用单 tag 模式（兼容旧数据）

```yaml
target_type: "single"
marker_id: 0
marker_size: 0.10
```

单 tag 和板模式都使用上面的 `marker_size`（单个 marker 尺寸）。默认配置是板模式；如果要用旧的单 tag 参数和旧 session，请把 `target_type` 改为 `"single"`。

## 2. 标定模型

本工程现有 URDF（`src/rm_description/urdf/gimbal_b3.urdf.xacro`）的简化模型是：

```text
odom --Rz(yaw_joint)--> yaw_link --Ry(pitch_joint)--> pitch_link
     --T_pitch_camera_link--> camera_link --R_link_optical--> camera_optical_frame
```

其中 `R_link_optical` 来自 `camera_optical_joint` 的 `rpy="-pi/2 0 -pi/2"`。

记：

```text
G_i = T_base_pitch(q_i) = Rz(yaw_joint_i) * Ry(pitch_joint_i)
X   = T_pitch_camera_optical                 (待求)
M   = T_base_target                          (待求，板或单 tag 固定在 base/world)
B_i = T_camera_optical_target_i              (由每帧可见 marker 做 PnP 得到)
```

固定同一个标定靶时：

```text
G_i * X * B_i = M
```

单 tag 模式中 `B_i` 使用 4 个角点；板模式中 `B_i` 使用一帧里所有可见板 marker 的全部角点。程序先做 `AX = XB` 初始化（`cv::calibrateHandEye`），再以所有可见角点的重投影误差为代价，对 `X` 和 `M` 做带 Huber 损失的联合 Levenberg-Marquardt 精化。

最后输出：

```text
T_pitch_camera_link = T_pitch_camera_optical * inverse(T_camera_link_camera_optical)
```

### 角度符号约定（重要）

串口驱动在 `/gimbal_feed` 上发布 IMU 角度；同一个驱动在 `/joint_states` 中发布的是：

```text
joint yaw   = -imu_yaw
joint pitch = -imu_pitch
```

因此本标定包默认：

```yaml
yaw_sign: -1.0
pitch_sign: -1.0
```

也就是：

```text
yaw_joint   = yaw_sign   * yaw_feed   + yaw_offset_deg
pitch_joint = pitch_sign * pitch_feed + pitch_offset_deg
```

`GimbalFeed.msg` 只有 `pitch`、`yaw` 两个 `float32`，没有 `header`。本包在收到消息时用节点时钟打时间戳。**因此采集时一定要等云台静止**，程序也会检查云台稳定性：在 `stable_window_sec` 窗口内角度波动小于 `stable_angle_tol_deg` 才允许采样。

如果实际云台方向与现有 URDF/joint_states 不一致，请只修改配置中的 `yaw_sign` / `pitch_sign`。

### 模型假设与限制

- 按现有 URDF 的简化，yaw 轴和 pitch 轴视为交于同一点；如果实际两轴有不可忽略的平移偏移，本模型不能标出该偏移。
- AprilTag 板必须固定在 world/base 中，标定期间不能移动。
- 标定期间车体/base 不能移动；否则同一标定靶在 base 下的位姿不再恒定。
- 相机必须和 pitch 刚性固连，标定期间不能松动。
- 本包不标定相机内参，内参来自 `camera_info`。
- 支持静态采集，不适合“边运动边标定”。
- 板模式默认要求至少看到 2 个板 marker；板太小、距离太远或只露出一部分时可能被拒绝采集。

## 3. 包内功能

- `handeye_calibrator_node`
  - 订阅：
    - `/image_raw`（`sensor_msgs/msg/Image`，MindVision 相机）
    - `/camera_info`（`sensor_msgs/msg/CameraInfo`）
    - `/gimbal_feed`（`auto_aim_interfaces/msg/GimbalFeed`）
  - 检测 AprilTag，按配置的板布局过滤属于目标板的 marker，使用所有可见 marker 的角点做 PnP（IPPE + LM 精化）。
  - 采集时检查：可见 marker 数、PnP 误差、每个可见 marker 的最小面积、云台新鲜度、稳定性、与已有样本的角度间隔。
  - 按键采集 / 自动采集 / 撤销 / 清空 / 标定 / 保存。
  - OpenCV 实时 UI：相机画面、所有检测到的 marker、属于目标板的 marker、板坐标轴、云台角度、可见 marker 数、PnP 误差、样本数、覆盖度、yaw-pitch 散点图、标定结果和统计量。
  - 每帧采集后自动保存 session YAML，防止意外丢失。
- `handeye_offline`：读取 session YAML，离线重新求解并输出结果；不需要相机、云台和 ROS 话题在线。
- 输出：
  - `handeye_output/session.yaml`：原始采样数据（多 marker 角点、对应的 3D 板坐标、marker ID、关节角、内参），可复用、可离线重算；
  - `handeye_output/result.yaml`：完整标定结果、协方差、覆盖度、逐帧误差；
  - `handeye_output/urdf_camera_joint.txt`：可直接替换到现有 URDF/xacro 的 `camera_joint` 片段。

## 4. 依赖与编译

环境：Ubuntu 22.04 + ROS 2 Humble（工作区当前环境）。

依赖：`rclcpp`、`sensor_msgs`、`cv_bridge`、`auto_aim_interfaces`、OpenCV、Eigen3、yaml-cpp。

```bash
cd /path/to/hbut_rm_vision_navigation_ubuntu22.04
source /opt/ros/humble/setup.bash

# 如果还没有编译 auto_aim_interfaces，请先编译依赖包
# colcon build --packages-select auto_aim_interfaces

colcon build --packages-select gimbal_handeye_calibration
source install/setup.bash
```

OpenCV GUI 需要可用的显示器（X11/Wayland）。无界面环境可设置 `show_ui:=false`，此时只能使用 `auto_capture_on_start:=true` 自动采集，或者在真实桌面环境运行采集节点。

## 5. 准备 AprilTag 板

### 5.1 使用已有板

确认或测量以下量：

- 行数 `board_rows`、列数 `board_columns`；
- 每个黑色 marker 的边长 `marker_size`（米）；
- 相邻 marker 边缘之间的间隙 `board_separation`（米）；
- 所有 marker 的 ID，以及它们从左到右、从上到下的排列顺序；
- 一帧最少需要看到几个 marker（`min_visible_board_markers`）。

如果 ID 是左上角开始的连续编号，只设置 `board_first_marker_id` 即可；否则用 `board_marker_ids` 显式列出所有 ID。

### 5.2 生成一张 3×3 示例板

可以用 Python + OpenCV 生成一张打印图：

```bash
python3 - <<'PY'
import cv2

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
board = cv2.aruco.GridBoard_create(3, 3, 0.10, 0.02, dictionary, 0)
image = cv2.aruco.drawPlanarBoard(board, (2400, 2400), marginSize=80, borderBits=1)
cv2.imwrite("apriltag_board_3x3.png", image)
print("board markers:", 3 * 3)
PY
```

注意：

- 这里的 `0.10`、`0.02` 是板生成时的相对几何，打印时会被缩放；**打印后必须实测单个 marker 的黑色方块边长**，并把配置 `marker_size` 改为实测值；
- `board_separation` 也要按实测的相邻 marker 边缘间隙填写；
- 打印后保持平整、避免反光，粘贴在刚性板上；
- 生成图的 ID 排列应与程序默认一致：从左上角开始，行优先；
- 如果使用已有板，不要假设它的 ID 排列和示例一致，必要时用 `board_marker_ids` 显式指定。

## 6. 运行

### 6.1 启动相机和串口

标定期间建议**不要启动会主动控制云台的自动瞄准/云台控制节点**，除非你能确认它们不会干扰你想采集的姿态。按平时方式启动相机和串口驱动，例如：

```bash
# 终端 1：MindVision 相机
ros2 launch mindvision_camera mv_launch.py

# 终端 2：串口驱动（按你的实际参数文件）
ros2 run lc_serial lc_serial_node --ros-args \
  --params-file src/bringup/config/params.yaml
```

确认话题存在：

```bash
ros2 topic hz /image_raw
ros2 topic echo /camera_info --once
ros2 topic echo /gimbal_feed --once
```

### 6.2 启动标定采集 UI

```bash
# 推荐在工作区根目录运行，默认输出 ./handeye_output
ros2 launch gimbal_handeye_calibration handeye_calibrator.launch.py
```

运行时请确认启动日志里的 `Target:` 行，例如：

```text
Target: grid board 3 rows x 3 columns, 9 tags, marker 0.1 m, edge gap 0.02 m,
min visible 2, IDs [0 1 2 3 4 5 6 7 8] (row-major from top-left)
```

如果这行和你的板不一样，先改 `config/handeye_calibrator.yaml`，再重启节点。

自定义输出目录：

```bash
ros2 launch gimbal_handeye_calibration handeye_calibrator.launch.py \
  output_dir:=/tmp/handeye_run
```

如果希望每次从零开始，不加载已有 session：

```bash
ros2 launch gimbal_handeye_calibration handeye_calibrator.launch.py \
  output_dir:=/tmp/handeye_new
# 或删除/改名已有 handeye_output/session.yaml
```

### 6.3 采集流程

1. 把 AprilTag 板固定在一个位置，让云台在需要的 yaw/pitch 范围内都能看到至少 `min_visible_board_markers` 个 marker。
2. 移动云台，让板上的 marker 清晰、完整，不要过曝。
3. 观察 UI 状态：
   - 绿色 `READY` 表示当前帧可以被采集；
   - `only N/N target markers visible (need M)` 表示板露出的 marker 不够；
   - `gimbal is moving` 表示还没稳住；
   - `too close to an existing sample` 表示当前姿态与已有样本太接近。
4. 按 `Space` 手动采集，或按 `A` 打开自动采集，然后缓慢移动云台到不同姿态。
5. 采集到足够角度后按 `C` 标定。

建议姿态范围（可按配置调整）：

- 至少 12 个样本；
- yaw 至少覆盖 20°；
- pitch 至少覆盖 15°；
- yaw/pitch 组合至少覆盖 4 个网格；
- 样本角度尽量均匀，不要只在一个点重复采集。

### 6.4 UI 按键

| 按键 | 功能 |
| --- | --- |
| `Space` | 采集当前帧 |
| `A` | 开/关自动采集 |
| `C` | 标定 |
| `U` | 撤销最后一个样本 |
| `R` | 清空所有样本 |
| `S` | 保存 session 和标定结果 |
| `Q` / `Esc` | 保存并退出 |

### 6.5 可视化含义

- 左上图像：所有检测到的 AprilTag、属于目标板的 marker（绿色）、非目标 marker（黄色）、板坐标轴、距离和 PnP 误差。
- 右侧面板：
  - 当前云台 yaw/pitch（单位度）和 feed 新鲜度；
  - 当前板的可见 marker 数、PnP 误差、可见 marker 的最小面积；
  - 样本数、yaw/pitch 跨度、网格覆盖数、2D spread；
  - 当前帧为什么不能采集；
  - 标定后的 `T_pitch_camera_optical`、URDF `camera_joint` 外参、RMS、最大误差、条件数等。
- 底部散点图：样本在 yaw-pitch 平面的分布（相对于第一个样本），青色 `+` 是当前云台姿态；标定后用颜色表示每帧重投影 RMS（绿色好，黄色一般，红色差）。
- `2D spread` 是 yaw/pitch 角度协方差的 `sqrt(min_eigenvalue / max_eigenvalue)`，越接近 1 表示两个轴方向上的分布越均衡；仅作辅助判断，是否足够以 yaw/pitch 跨度、网格数和样本数为准。

## 7. 输出文件

默认输出目录 `./handeye_output`：

### `session.yaml`

版本 2，保存原始采样数据，包含：

- 目标类型、字典、板行列、空隙、marker ID 列表、marker 尺寸；
- `yaw_sign` / `pitch_sign` / offset；
- 相机内参；
- 每个样本的图像时间戳、云台原始 feed 角度、有效 joint 角度、所有可见 marker 的角点像素坐标、对应的 3D 板坐标、marker ID 列表、PnP 误差。

这个文件可以直接送给 `handeye_offline` 重新计算。版本 1 的单 tag session 仍可读取，但需要当前 `target_type: "single"`。

### `result.yaml`

主要内容：

```yaml
calibration:
  success: true
  quality_ok: true
  message: "..."
  target:
    type: board
    dictionary: DICT_APRILTAG_36h11
    marker_size_m: 0.1
    board_rows: 3
    board_columns: 3
    board_separation_m: 0.02
    board_first_marker_id: 0
    board_marker_ids: [0, 1, 2, 3, 4, 5, 6, 7, 8]
  T_pitch_camera_optical: ...
  T_pitch_camera_link: ...
  T_base_target: ...
  urdf_camera_joint: ...
  statistics:
    rms_px: ...
    max_px: ...
    inlier_views: ...
    condition_number: ...
    x_translation_std_m: [...]
    x_rotation_std_deg: [...]
```

### `urdf_camera_joint.txt`

包含：

```xml
<origin xyz="..." rpy="..." />
```

以及等价的：

```xml
<xacro:arg name="xyz" default="..." />
<xacro:arg name="rpy" default="..." />
```

把 `gimbal_b3.urdf.xacro` 中 `camera_joint` 的 `origin` 替换成标定结果，或者把顶部 `xyz`、`rpy` 两个 xacro arg 的默认值替换成标定结果。本包不会自动修改 URDF。

注意：

- `result.yaml` 里的 `T_pitch_camera_link` 才是 URDF `camera_joint` 的 parent->child 变换；
- `T_pitch_camera_optical` 是给算法直接使用 optical frame 的版本；
- 两者已经通过 `camera_link_to_optical_rpy_deg` 互相换算，不要重复乘/除 `R_link_optical`。

## 8. 离线重算

采集过 session 后，可以脱离相机和云台重新求解：

```bash
source install/setup.bash
ros2 run gimbal_handeye_calibration handeye_offline \
  handeye_output/session.yaml
```

或者指定结果目录：

```bash
ros2 run gimbal_handeye_calibration handeye_offline \
  handeye_output/session.yaml --output /tmp/handeye_result
```

离线工具会：

- 从 session 读取角点、3D 板坐标、marker ID、关节角、相机内参；
- 用默认覆盖阈值检查并打印 `Coverage: READY / NOT READY`；
- 重新运行同一套求解器；
- 写出 `result.yaml` 和 `urdf_camera_joint.txt`。

退出码：`0` 成功且质量通过；`1` 失败；`2` 命令行错误；`3` 求解成功但质量检查未通过。

> 离线工具使用本包默认的覆盖/质量阈值（12 样本、yaw 20°、pitch 15°、4 网格）。在线节点使用 YAML 中的配置阈值；如果你改过配置的阈值，离线工具只影响 `quality_ok` 标记，不改变求解结果。

## 9. 主要参数

完整参数见 `config/handeye_calibrator.yaml`。

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `image_topic` | `/image_raw` | 相机图像话题 |
| `camera_info_topic` | `/camera_info` | 相机内参话题 |
| `gimbal_feed_topic` | `/gimbal_feed` | IMU 云台角话题 |
| `target_type` | `board` | 标定靶类型：`board` 或 `single` |
| `dictionary` | `DICT_APRILTAG_36h11` | AprilTag 字典 |
| `marker_id` | `0` | 单 tag 模式的目标 ID |
| `marker_size` | `0.10` | 单个 marker 黑色方块边长（米） |
| `board_rows` | `3` | 板的行数 |
| `board_columns` | `3` | 板的列数 |
| `board_separation` | `0.02` | 相邻 marker 边缘间隙（米） |
| `board_first_marker_id` | `0` | 顺序 ID 的起始值 |
| `board_marker_ids` | 未设置 | 可选的显式行优先 ID 列表；不要写成空列表 |
| `min_visible_board_markers` | `2` | 一帧最少可见板 marker 数 |
| `yaw_sign` / `pitch_sign` | `-1.0` / `-1.0` | GimbalFeed -> URDF joint 的符号 |
| `yaw_offset_deg` / `pitch_offset_deg` | `0` | 关节零偏 |
| `camera_link_to_optical_rpy_deg` | `[-90, 0, -90]` | camera_link -> optical 的固定旋转 |
| `min_marker_area_px` | `400` | 每个可见 marker 的最小角点面积（像素²） |
| `max_reprojection_error_px` | `2.0` | 单帧 PnP 最大允许 RMS 误差 |
| `max_gimbal_age_sec` | `0.2` | GimbalFeed 最大允许延迟 |
| `stable_window_sec` | `0.5` | 判断静止的时间窗口 |
| `stable_angle_tol_deg` | `0.4` | 窗口内允许的最大角度波动 |
| `min_sample_separation_deg` | `3.0` | 新样本与已有样本的最小角度间隔 |
| `max_samples` | `60` | 最大样本数 |
| `min_samples` | `12` | 最少样本数 |
| `min_yaw_span_deg` | `20` | 最小 yaw 跨度 |
| `min_pitch_span_deg` | `15` | 最小 pitch 跨度 |
| `min_grid_cells` | `4` | 最小 yaw/pitch 网格覆盖数 |
| `grid_yaw_deg` / `grid_pitch_deg` | `15` / `10` | 网格尺寸 |
| `output_dir` | `./handeye_output` | 输出目录 |
| `load_existing_session` | `true` | 启动时尝试加载已有 session |
| `auto_save_session` | `true` | 每次采集后自动保存 |
| `show_ui` | `true` | 是否打开 OpenCV 窗口 |

## 10. session 配置兼容性

启动时会尝试加载 `<output_dir>/session.yaml`。如果已有 session 的以下内容与当前参数不一致，程序会拒绝加载并打印原因：

- `target_type`；
- `marker_size`；
- `yaw_sign`、`pitch_sign`、offset；
- 板模式的 `board_rows`、`board_columns`、`board_separation` 和解析后的 marker ID 列表。

处理方式：

- 恢复参数到采集时的值，或者
- 删除/改名旧 session，或者
- 设置 `load_existing_session:=false`，用新目录输出。

另外，如果加载 session 后收到的实时 `camera_info` 分辨率与 session 中记录的分辨率不同，节点会报错并退出，避免把旧分辨率的角点和新内参混用。此时请删除/改名 session、换一个输出目录，或用 `load_existing_session:=false` 重新采集。

版本 1 的旧 session 只包含单 tag 数据，加载后被视为 `single` 模式；用板模式启动时会因为 `target_type` 不匹配而拒绝，请改回 `target_type: "single"` 或重新采集板数据。

## 11. 质量判断与常见问题

### `COVERAGE NEEDS MORE DATA`

根据右侧 `Next:` 提示处理。最常见的是只转动了 yaw 没有转动 pitch，或者 pitch 跨度不足。需要**两个轴都变化**，否则旋转轴约束不足。

### `only N/N target markers visible (need M)`

板没有完整进入视野，或者大部分 marker 被遮挡/距离太远。增大距离、让板完整进入画面，或把 `min_visible_board_markers` 调低（但建议至少 2）。如果程序认为“板的 ID 不可见”，通常是 `board_first_marker_id` / `board_marker_ids` 和实际板的 ID 排列不一致。

### `PnP error ... exceeds ...`

- 检查曝光是否过高/过低，marker 是否反光、模糊、被遮挡；
- 检查 `marker_size`、`board_rows/columns`、`board_separation` 是否与实测板一致；
- 检查 `board_marker_ids` 的顺序是否是从左上角开始的行优先顺序；
- 检查 `camera_info` 是否是当前相机/分辨率的内参；
- 如果只是偶发，按 `U` 撤销该帧，重新采集。

### 云台角度/URDF 方向不一致

先确认 `/gimbal_feed` 的 yaw/pitch 和 `/joint_states` 的符号关系。本包默认 `-1`；如果你的驱动修改过方向，请同步修改 `yaw_sign` / `pitch_sign`。

### 标定结果看起来“角度很大”或与预期安装位置差很多

- 检查 `camera_link_to_optical_rpy_deg` 是否与当前 URDF 的 `camera_optical_joint` 一致；
- 检查是否误把 `T_pitch_camera_optical` 当成 `T_pitch_camera_link` 直接填 URDF；
- 检查 yaw/pitch 符号和 offset；
- 检查 AprilTag 板是否在标定期间移动，云台轴是否真的按“两个轴同点”建模；
- 检查 `board_rows/columns/separation` 和 ID 顺序，板几何错误会让 PnP 位姿系统性偏移。

### UI 打不开

确认有图形显示环境；远程 SSH 需要 `DISPLAY`/X11 转发或本地桌面。无界面时使用 `show_ui:=false` 配合自动采集，但本包的主要可视化需要桌面环境。

## 12. 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

./build/gimbal_handeye_calibration/test_handeye_solver --gtest_color=yes
./build/gimbal_handeye_calibration/test_session_io --gtest_color=yes
```

测试覆盖：

- 单 tag 合成二维云台运动（yaw ±18°、pitch ±8°，0.12 px 噪声）恢复外参；
- 3×3 板、9 个 marker、36 个角点的合成二维云台运动恢复外参；
- 板 ID 解析和板坐标系角点坐标检查；
- 覆盖度不足（只动一个轴）时 `ready=false`；
- GimbalFeed float32 量化下恰好 15° 的 pitch 跨度仍能正确判定为满足阈值；
- 少于 4 个样本时拒绝求解；
- 单 tag PnP 位姿恢复；
- 单 tag 和板模式的 session YAML 保存/加载；
- result YAML 和 URDF 片段生成。

## 13. 文件结构

```text
src/gimbal_handeye_calibration/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── handeye_calibrator.yaml
├── launch/
│   └── handeye_calibrator.launch.py
├── include/gimbal_handeye_calibration/
│   ├── calibrator_node.hpp
│   ├── handeye_solver.hpp
│   └── session_io.hpp
├── src/
│   ├── calibrator_node.cpp
│   ├── calibrator_main.cpp
│   ├── handeye_solver.cpp
│   ├── offline_main.cpp
│   └── session_io.cpp
└── test/
    ├── test_handeye_solver.cpp
    └── test_session_io.cpp
```

## 14. 后续接入建议

标定完成后，把 `urdf_camera_joint.txt` 中的外参填入 `gimbal_b3.urdf.xacro` 的 `camera_joint`（或对应的 xacro arg），再重新编译/启动 `robot_state_publisher`。自动瞄准算法中如果仍然直接用 `camera_optical_frame` 到 `pitch_link` 的转换，请以 `T_pitch_camera_optical` 为准。
