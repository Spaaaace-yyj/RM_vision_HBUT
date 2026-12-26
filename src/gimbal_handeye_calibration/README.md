# gimbal_handeye_calibration

面向“二轴云台 + pitch 固连相机”的手眼标定包。只新增了本包，没有修改工程内其他源码。

默认使用 **Kalibr 风格的 AprilGrid** 标定板，参数写法为：

```yaml
target_type: "aprilgrid"
tagCols: 8
tagRows: 5
tagSize: 0.025
tagSpacing: 0.3
```

同时保留两种兼容模式：

- `target_type: "board"`：OpenCV GridBoard 风格的 AprilTag 网格板；
- `target_type: "single"`：单个 AprilTag。

核心目标：求 pitch_link 到相机的外参，即

- `T_pitch_camera_optical`：pitch_link -> camera_optical_frame，可直接用于 PnP 结果转换；
- `T_pitch_camera_link`：pitch_link -> camera_link，可直接填进现有 URDF/xacro 的 `camera_joint`；
- 同时输出 `T_base_target`，即固定标定靶在 odom/base 下的位姿，用于检查模型一致性。

## 1. AprilGrid 参数

当前默认值（也是本次按你的格式设置的默认值）：

```yaml
target_type: "aprilgrid"
dictionary: "DICT_APRILTAG_36h11"
tagCols: 8
tagRows: 5
tagSize: 0.025
tagSpacing: 0.3
min_visible_board_markers: 2
```

各参数含义严格参照 Kalibr AprilGrid：

| 参数 | 含义 |
| --- | --- |
| `target_type` | `aprilgrid`、`board` 或 `single` |
| `tagCols` | x 方向 tag 数量（列数） |
| `tagRows` | y 方向 tag 数量（行数） |
| `tagSize` | **单个 tag 黑色方块的边长**，单位米 |
| `tagSpacing` | 相邻 tag 的**边缘间隙 / tagSize**，是无量纲比值，不是米 |
| `min_visible_board_markers` | 一帧最少需要看到的 tag 数量 |

默认 8×5、tagSize=0.025 m、tagSpacing=0.3，所以：

```text
edge gap = tagSize * tagSpacing = 0.025 * 0.3 = 0.0075 m
tag 总数 = 8 * 5 = 40
理论 tag 网格尺寸 = 8*0.025 + 7*0.0075 = 0.2525 m 宽
                   5*0.025 + 4*0.0075 = 0.155 m 高
```

### 1.1 AprilGrid 坐标系和 ID 排列

本包按 Kalibr `GridCalibrationTargetAprilgrid` 的约定：

- 板坐标系原点：板左下角外边缘；
- `x` 向右，`y` 向上，`z` 垂直于板面向外；
- **ID 按行优先、从左下角开始**：
  - 先从左到右；
  - 再向上。
- 对于 8×5 板：

```text
top row:      32 33 34 35 36 37 38 39
              24 25 26 27 28 29 30 31
              ...
second row:    8  9 10 11 12 13 14 15
bottom row:    0  1  2  3  4  5  6  7
```

> 注意：这里的 ID 排列和 OpenCV `GridBoard` 的“左上角开始”不同，请务必按 Kalibr 的布局生成或使用你的实际板。
>
> 本次上传的板图经实测为 **8 列 × 5 行、ID 0..7 在最底行**，因此正确的参数是 `tagCols: 8`、`tagRows: 5`；如果写成 `tagCols: 5`、`tagRows: 8`，PnP 和 ID 到位置的映射都会错。该板也是 **2-cell 黑边**的 Kalibr AprilGrid，本包使用 `libapriltag` 原生检测器识别它；OpenCV 4.5 的 `detectMarkers` 无法解码这种“2-cell 黑边 + 角块相连”的 AprilGrid，这正是之前几乎识别不到 tag 的原因。

如果你的 AprilGrid 不是标准连续编号，可以用 `board_marker_ids` 显式列出。对于 `aprilgrid` 模式，列表顺序是从左下角开始的行优先位置顺序，长度必须等于 `tagCols * tagRows`：

```yaml
# 示例：2 行 3 列，底行 ID 3,4,5，顶行 ID 0,1,2
target_type: "aprilgrid"
tagCols: 3
tagRows: 2
tagSize: 0.025
tagSpacing: 0.3
board_marker_ids: [3, 4, 5, 0, 1, 2]
```

不需要显式 ID 时**不要写 `board_marker_ids: []`**，直接省略这个 key。ROS 2 无法区分空序列和未设置参数。

### 1.2 `min_visible_board_markers`

默认值为 2，即一帧至少检测到 2 个属于目标板的 tag 才允许采集。对于 8×5 板，通常都会有多个 tag 可见；如果只看到 1 个，可能是距离太近、遮挡或曝光问题。

该参数同时用于 `aprilgrid` 和 `board` 模式。

### 1.3 兼容模式：OpenCV GridBoard

如果实际板符合 OpenCV `GridBoard` 排列（ID 从左上角开始行优先，且你更愿意直接填边缘间隙米数）：

```yaml
target_type: "board"
dictionary: "DICT_APRILTAG_36h11"
board_rows: 3
board_columns: 3
marker_size: 0.10
board_separation: 0.02     # 注意：这里是米，不是比值
board_first_marker_id: 0
min_visible_board_markers: 2
```

两种网格模式的核心区别：

| | `aprilgrid` | `board` |
| --- | --- | --- |
| 参数风格 | Kalibr：`tagCols/tagRows/tagSize/tagSpacing` | `board_rows/board_columns/marker_size/board_separation` |
| ID 排列 | 从左下角开始行优先 | 从左上角开始行优先 |
| 间隙含义 | 比值 `tagSpacing` | 米 `board_separation` |
| 默认 | 8×5, 0.025 m, 0.3 | 3×3, 0.10 m, 0.02 m |

### 1.4 兼容模式：单 tag

```yaml
target_type: "single"
marker_id: 0
marker_size: 0.10
```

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
M   = T_base_target                          (待求，固定标定靶在 base/world 下)
B_i = T_camera_optical_target_i              (由每帧可见 tag 做 PnP 得到)
```

固定同一个标定靶时：

```text
G_i * X * B_i = M
```

- 单 tag：`B_i` 使用 4 个角点；
- `aprilgrid` / `board`：`B_i` 使用一帧里所有可见 tag 的全部角点。

程序先做 `AX = XB` 初始化（`cv::calibrateHandEye`），再以所有可见角点的重投影误差为代价，对 `X` 和 `M` 做带 Huber 损失的联合 Levenberg-Marquardt 精化。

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

### 模型假设与限制

- 按现有 URDF 的简化，yaw 轴和 pitch 轴视为交于同一点；如果实际两轴有不可忽略的平移偏移，本模型不能标出该偏移。
- AprilGrid 板必须固定在 world/base 中，标定期间不能移动。
- 标定期间车体/base 不能移动；否则同一标定靶在 base 下的位姿不再恒定。
- 相机必须和 pitch 刚性固连，标定期间不能松动。
- 本包不标定相机内参，内参来自 `camera_info`。
- 支持静态采集，不适合“边运动边标定”。
- 网格模式默认要求至少看到 2 个目标 tag。

## 3. 包内功能

- `handeye_calibrator_node`
  - 订阅：
    - `/image_raw`（`sensor_msgs/msg/Image`，MindVision 相机）
    - `/camera_info`（`sensor_msgs/msg/CameraInfo`）
    - `/gimbal_feed`（`auto_aim_interfaces/msg/GimbalFeed`）
  - AprilGrid 模式使用 `libapriltag` 原生检测器（支持 Kalibr 的 2-cell 黑边/角块相连布局）；GridBoard 和单 tag 模式使用 OpenCV 检测器。
  - 按配置的 AprilGrid/GridBoard 布局过滤属于目标板的 tag，使用所有可见 tag 的角点做 PnP（IPPE + LM 精化）。
  - 采集时检查：可见 tag 数、PnP 误差、每个可见 tag 的最小面积、云台新鲜度、稳定性、与已有样本的角度间隔。
  - 按键采集 / 自动采集 / 撤销 / 清空 / 标定 / 保存。
  - OpenCV 实时 UI：相机画面、所有检测到的 tag、属于目标板的 tag、板坐标轴、云台角度、可见 tag 数、PnP 误差、样本数、覆盖度、yaw-pitch 散点图、标定结果和统计量。
  - 每帧采集后自动保存 session YAML，防止意外丢失。
- `handeye_offline`：读取 session YAML，离线重新求解并输出结果；不需要相机、云台和 ROS 话题在线。
- 输出：
  - `handeye_output/session.yaml`：原始采样数据（多 tag 角点、对应的 3D 板坐标、tag ID、关节角、内参），可复用、可离线重算；
  - `handeye_output/result.yaml`：完整标定结果、协方差、覆盖度、逐帧误差；
  - `handeye_output/urdf_camera_joint.txt`：可直接替换到现有 URDF/xacro 的 `camera_joint` 片段。

## 4. 依赖与编译

环境：Ubuntu 22.04 + ROS 2 Humble（工作区当前环境）。

依赖：`rclcpp`、`sensor_msgs`、`cv_bridge`、`auto_aim_interfaces`、OpenCV、Eigen3、yaml-cpp、**libapriltag（CMake 包名 `apriltag`）**。

```bash
cd /path/to/hbut_rm_vision_navigation_ubuntu22.04
source /opt/ros/humble/setup.bash

# 如果还没有编译 auto_aim_interfaces，请先编译依赖包
# colcon build --packages-select auto_aim_interfaces

colcon build --packages-select gimbal_handeye_calibration
source install/setup.bash
```

OpenCV GUI 需要可用的显示器（X11/Wayland）。无界面环境可设置 `show_ui:=false`，此时只能使用 `auto_capture_on_start:=true` 自动采集，或者在真实桌面环境运行采集节点。

## 5. 准备 AprilGrid 标定板

### 5.1 使用已有 AprilGrid

确认或测量以下量：

- `tagCols`、`tagRows`；
- 每个 tag 黑色方块边长 `tagSize`（米）；
- 相邻 tag 边缘间隙，换算成 `tagSpacing = gap / tagSize`；
- tag 的 ID 排列是否符合“从左下角开始、行优先”的 Kalibr 约定；
- 一帧最少需要看到多少个 tag（`min_visible_board_markers`）。

注意：一些第三方 AprilGrid 生成器使用“从左上角开始”的编号，或者把 `tagSpacing` 直接定义为米。此类板请使用 `target_type: "board"` 或通过 `board_marker_ids` 明确指定 ID 顺序，不要直接套用 `aprilgrid` 默认值。

### 5.2 生成一张 8×5 AprilGrid 示例板

下面的脚本按 Kalibr 布局生成 8×5 AprilGrid（tag ID 从左下角开始行优先），可用于打印和验证：

```bash
python3 - <<'PY'
import cv2
import numpy as np

cols, rows = 8, 5
tag_size, tag_spacing = 0.025, 0.3          # 与配置中一致
gap = tag_size * tag_spacing
ppm = 2800.0                                # 生成分辨率，可自行调整
tag_px = int(round(tag_size * ppm))
step_px = tag_size * (1.0 + tag_spacing) * ppm
board_w = int(round((cols * tag_size + (cols - 1) * gap) * ppm))
board_h = int(round((rows * tag_size + (rows - 1) * gap) * ppm))
margin = 40

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
image = np.full((board_h + 2 * margin, board_w + 2 * margin), 255, np.uint8)

for tag_id in range(cols * rows):
    row_from_bottom = tag_id // cols
    col = tag_id % cols
    x = margin + int(round(col * step_px))
    y = margin + int(round((rows - 1 - row_from_bottom) * step_px))
    if hasattr(cv2.aruco, "generateImageMarker"):
        marker = cv2.aruco.generateImageMarker(dictionary, tag_id, tag_px)
    else:
        marker = cv2.aruco.drawMarker(dictionary, tag_id, tag_px)
    image[y:y + tag_px, x:x + tag_px] = marker

cv2.imwrite("aprilgrid_8x5.png", image)
print("written aprilgrid_8x5.png", image.shape)
PY
```

注意：

- 脚本中的 `tag_size`、`tag_spacing` 是生成时的几何比例，打印时会被缩放；**打印后必须实测单个 tag 的黑色方块边长**，并把配置 `tagSize` 改为实测值；
- `tagSpacing` 按实测的“间隙 / 边长”填写；
- 打印后保持平整、避免反光，粘贴在刚性板上；
- 如果使用已有板，不要假设它的 ID 排列和示例一致；必要时用 `board_marker_ids` 显式指定。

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
Target: aprilgrid 8 cols x 5 rows, 40 tags, tagSize 0.025 m,
tagSpacing 0.3 (edge gap 0.0075 m), min visible 2,
IDs [0 1 2 ... 39] (row-major from bottom-left)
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

1. 把 AprilGrid 板固定在一个位置，让云台在需要的 yaw/pitch 范围内都能看到至少 `min_visible_board_markers` 个 tag。
2. 移动云台，让板上的 tag 清晰、完整，不要过曝。
3. 观察 UI 状态：
   - 绿色 `READY` 表示当前帧可以被采集；
   - `only N/N target markers visible (need M)` 表示板露出的 tag 不够；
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

- 左上图像：所有检测到的 tag、属于目标板的 tag（绿色）、非目标 tag（黄色）、板坐标轴、距离和 PnP 误差。
- 右侧面板：
  - 当前云台 yaw/pitch（单位度）和 feed 新鲜度；
  - 当前板的可见 tag 数、PnP 误差、可见 tag 的最小面积；
  - 样本数、yaw/pitch 跨度、网格覆盖数、2D spread；
  - 当前帧为什么不能采集；
  - 标定后的 `T_pitch_camera_optical`、URDF `camera_joint` 外参、RMS、最大误差、条件数等。
- 底部散点图：样本在 yaw-pitch 平面的分布（相对于第一个样本），青色 `+` 是当前云台姿态；标定后用颜色表示每帧重投影 RMS（绿色好，黄色一般，红色差）。

## 7. 输出文件

默认输出目录 `./handeye_output`：

### `session.yaml`

版本 2，保存原始采样数据，包含：

- 目标类型、字典、AprilGrid 参数（`tagCols/tagRows/tagSize/tagSpacing`）或网格板参数；
- `yaw_sign` / `pitch_sign` / offset；
- 相机内参；
- 每个样本的图像时间戳、云台原始 feed 角度、有效 joint 角度、所有可见 tag 的角点像素坐标、对应的 3D 板坐标、tag ID 列表、PnP 误差。

这个文件可以直接送给 `handeye_offline` 重新计算。版本 1 的单 tag session 仍可读取，但需要当前 `target_type: "single"`。

### `result.yaml`

对 AprilGrid，`target` 段会按你的参数格式输出：

```yaml
calibration:
  target:
    type: aprilgrid
    dictionary: DICT_APRILTAG_36h11
    tagCols: 8
    tagRows: 5
    tagSize: 0.025
    tagSpacing: 0.3
  T_pitch_camera_optical: ...
  T_pitch_camera_link: ...
  T_base_target: ...
  urdf_camera_joint:
    origin_xyz_m: [...]
    origin_rpy_rad: [...]
    origin_rpy_deg: [...]
  statistics:
    rms_px: ...
    max_px: ...
    inlier_views: ...
    condition_number: ...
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

- 从 session 读取角点、3D 板坐标、tag ID、关节角、相机内参；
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
| `target_type` | `aprilgrid` | `aprilgrid`、`board` 或 `single` |
| `dictionary` | `DICT_APRILTAG_36h11` | AprilTag 字典 |
| `tagCols` | `8` | AprilGrid 列数 |
| `tagRows` | `5` | AprilGrid 行数 |
| `tagSize` | `0.025` | 单个 tag 黑色方块边长（米） |
| `tagSpacing` | `0.3` | 间隙 / tagSize 的比值 |
| `min_visible_board_markers` | `2` | 一帧最少可见目标 tag 数 |
| `marker_id` | `0` | 单 tag 模式的目标 ID |
| `marker_size` | `0.025` | 单 tag 模式边长（米） |
| `board_rows` | `3` | 兼容模式 GridBoard 行数 |
| `board_columns` | `3` | 兼容模式 GridBoard 列数 |
| `board_separation` | `0.02` | 兼容模式边缘间隙（米） |
| `yaw_sign` / `pitch_sign` | `-1.0` / `-1.0` | GimbalFeed -> URDF joint 的符号 |
| `yaw_offset_deg` / `pitch_offset_deg` | `0` | 关节零偏 |
| `camera_link_to_optical_rpy_deg` | `[-90, 0, -90]` | camera_link -> optical 的固定旋转 |
| `min_marker_area_px` | `400` | 每个可见 tag 的最小角点面积（像素²） |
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
| `output_dir` | `./handeye_output` | 输出目录 |
| `load_existing_session` | `true` | 启动时尝试加载已有 session |
| `auto_save_session` | `true` | 每次采集后自动保存 |
| `show_ui` | `true` | 是否打开 OpenCV 窗口 |

## 10. session 配置兼容性

启动时会尝试加载 `<output_dir>/session.yaml`。如果已有 session 的以下内容与当前参数不一致，程序会拒绝加载并打印原因：

- `target_type`；
- AprilGrid 的 `tagCols/tagRows/tagSize/tagSpacing`（归一化后的尺寸/间隙/ID 也会比较）；
- 兼容模式的 `marker_size`、`board_rows/columns/separation`；
- `yaw_sign`、`pitch_sign`、offset。

处理方式：恢复参数、删除/改名旧 session，或设置 `load_existing_session:=false`。

版本 1 的旧 session 只包含单 tag 数据，加载后被视为 `single` 模式；用 AprilGrid 模式启动时会因为 `target_type` 不匹配而拒绝，请改回 `target_type: "single"` 或重新采集。

另外，如果加载 session 后收到的实时 `camera_info` 分辨率与 session 中记录的分辨率不同，节点会报错并退出，避免把旧分辨率的角点和新内参混用。

## 11. 质量判断与常见问题

### `COVERAGE NEEDS MORE DATA`

根据右侧 `Next:` 提示处理。最常见的是只转动了 yaw 没有转动 pitch，或者 pitch 跨度不足。需要**两个轴都变化**。

### `only N/N target markers visible (need M)`

板没有完整进入视野，或者大部分 tag 被遮挡/距离太远。增大距离、让板完整进入画面，或把 `min_visible_board_markers` 调低（建议至少 2）。

如果程序认为“目标板的 ID 不可见”，通常是 `tagCols/tagRows/tagSize/tagSpacing` 或 ID 排列与实物不一致。特别检查 AprilGrid 的 ID 是否是从**左下角**开始行优先；如果实际板是从左上角开始编号，应使用 `board` 模式或用 `board_marker_ids` 明确指定。

### `PnP error ... exceeds ...`

- 检查曝光是否过高/过低，tag 是否反光、模糊、被遮挡；
- 检查 `tagSize`、`tagCols/tagRows`、`tagSpacing` 是否与实测板一致；
- 检查 `tagSpacing` 是否被误填成米；AprilGrid 模式下它必须是比值；
- 检查 `camera_info` 是否是当前相机/分辨率的内参；
- 如果只是偶发，按 `U` 撤销该帧，重新采集。

### 云台角度/URDF 方向不一致

先确认 `/gimbal_feed` 的 yaw/pitch 和 `/joint_states` 的符号关系。本包默认 `-1`；如果你的驱动修改过方向，请同步修改 `yaw_sign` / `pitch_sign`。

### 标定结果看起来“角度很大”或与预期安装位置差很多

- 检查 `camera_link_to_optical_rpy_deg` 是否与当前 URDF 的 `camera_optical_joint` 一致；
- 检查是否误把 `T_pitch_camera_optical` 当成 `T_pitch_camera_link` 直接填 URDF；
- 检查 yaw/pitch 符号和 offset；
- 检查 AprilGrid 是否在标定期间移动，云台轴是否真的按“两个轴同点”建模；
- 检查 `tagCols/tagRows/tagSize/tagSpacing` 和 ID 顺序，板几何错误会让 PnP 位姿系统性偏移。

### UI 打不开

确认有图形显示环境；远程 SSH 需要 `DISPLAY`/X11 转发或本地桌面。无界面时使用 `show_ui:=false` 配合自动采集。

## 12. 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

./build/gimbal_handeye_calibration/test_handeye_solver --gtest_color=yes
./build/gimbal_handeye_calibration/test_session_io --gtest_color=yes
```

测试覆盖：

- 单 tag 合成二维云台运动恢复外参；
- 3×3 OpenCV GridBoard 合成标定；
- 8×5 AprilGrid（40 个 tag、160 个角点/帧、`tagSize=0.025`、`tagSpacing=0.3`）合成标定；
- AprilGrid 左下角起始的 ID 排列和板坐标检查；
- 覆盖度不足（只动一个轴）时 `ready=false`；
- GimbalFeed float32 量化阈值检查；
- 少于 4 个样本时拒绝求解；
- 单 tag / board / aprilgrid 的 session 保存和加载；
- 旧版 v1 单 tag session 兼容加载；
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
