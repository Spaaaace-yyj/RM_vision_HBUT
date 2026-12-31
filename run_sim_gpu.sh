#!/usr/bin/env bash
# 2027 新装甲 MuJoCo 仿真 GUI 启动（终端 1）。
#
# 用法：
#   ./run_sim_gpu.sh                              # 默认 n3_blue_2.8m（2.8m 蓝 3 新装甲）
#   ./run_sim_gpu.sh n3_blue_3.8m                 # 换场景：tools/new_armor/sim/configs/<场景>.yaml
#   ./run_sim_gpu.sh n3_blue_2.8m --view gimbal   # 启动即第一人称视角
#   ./run_sim_gpu.sh --viewer-fps 60 --camera-fps 60
#   ./run_sim_gpu.sh --mesa                      # 强制 Mesa 核显
#   ./run_sim_gpu.sh --nvidia                    # 强制 4060 PRIME offload
#
# 渲染后端选择（不切换系统显卡模式，只设本进程环境变量）：
#   1) nvidia-smi 正常 -> 直接用 4060（PRIME offload）。
#   2) nvidia-smi 报版本不匹配（例如驱动刚升级但还没重启，内核模块仍是旧版）：
#      若 ~/.cache/rm_vision/nvidia-<内核模块版本>/ 里有匹配内核的旧版 GL 库，
#      自动用它让 4060 立即工作；重启后可删除该缓存，脚本会自动走系统驱动。
#   3) 都不满足 -> 用桌面默认 GPU（Mesa / Intel 核显），绝不回退 llvmpipe 软件渲染。
#
# 生成 /tmp/new_armor_gui_<场景>.yaml：viewer 60fps；相机 60fps（4060）/30fps（核显）。
# ROS_DOMAIN_ID 默认 10（与 ~/.bashrc、run_vision.sh、benchmark.py 一致）。
# 然后在另一个终端运行：~/RM_vision_HBUT/run_vision.sh
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_REPO="${SIM_REPO:-$HOME/RM_auto_aim_sim}"
SCENARIO="n3_blue_2.8m"
VIEWER_FPS="60"
CAMERA_FPS=""
VIEW=""
NVIDIA_MODE="${USE_NVIDIA:-auto}"   # auto | 1 | 0

usage() {
  awk 'NR==1{next} /^set -euo/{exit} {sub(/^# ?/, ""); print}' "${BASH_SOURCE[0]}"
}

while [ $# -gt 0 ]; do
  case "$1" in
    --viewer-fps) VIEWER_FPS="$2"; shift 2 ;;
    --camera-fps) CAMERA_FPS="$2"; shift 2 ;;
    --view) VIEW="$2"; shift 2 ;;
    --nvidia) NVIDIA_MODE=1; shift ;;
    --mesa) NVIDIA_MODE=0; shift ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "[sim] 未知参数: $1" >&2; exit 2 ;;
    *) SCENARIO="$1"; shift ;;
  esac
done

CONFIG_DIR="$HERE/tools/new_armor/sim/configs"
if [ -f "$SCENARIO" ]; then
  SRC_CFG="$SCENARIO"
  NAME="$(basename "$SCENARIO" .yaml)"
elif [ -f "$CONFIG_DIR/${SCENARIO}.yaml" ]; then
  SRC_CFG="$CONFIG_DIR/${SCENARIO}.yaml"
  NAME="$SCENARIO"
else
  echo "[sim] 找不到场景配置: $SCENARIO" >&2
  echo "[sim] 可用场景（configs/ 下，去掉 _native）:" >&2
  ls "$CONFIG_DIR"/*.yaml 2>/dev/null | xargs -r -n1 basename | sed 's/\.yaml$//' | grep -v '_native$' | head -20 >&2
  exit 1
fi

if [ ! -x "$SIM_REPO/build/rm_auto_aim_sim/rm_auto_aim_sim" ]; then
  echo "[sim] 找不到仿真器: $SIM_REPO/build/rm_auto_aim_sim/rm_auto_aim_sim" >&2
  exit 1
fi

# ---- 渲染后端：优先 4060；驱动升级后未重启时尝试匹配内核版本的旧 GL 库缓存 ----
KERNEL_NV_VER="$(cat /sys/module/nvidia/version 2>/dev/null || true)"
NV_CACHE="${NV_OLD_LIBS:-$HOME/.cache/rm_vision/nvidia-${KERNEL_NV_VER}}"
use_nvidia=0
nvidia_lib=""
nv_note=""

if [ "$NVIDIA_MODE" != "0" ]; then
  if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L >/dev/null 2>&1; then
    use_nvidia=1
    nvidia_lib="system"
  elif [ -n "$KERNEL_NV_VER" ] && [ -f "$NV_CACHE/libGLX_nvidia.so.${KERNEL_NV_VER}" ]; then
    use_nvidia=1
    nvidia_lib="cache"
    nv_note="内核模块 ${KERNEL_NV_VER} 与系统用户态驱动不匹配（nvidia-smi 失败）；临时使用匹配内核的 GL 库缓存 $NV_CACHE。重启一次后会自动用系统驱动，缓存可删除。"
  elif [ "$NVIDIA_MODE" = "1" ]; then
    echo "[sim] --nvidia 指定了 4060，但 nvidia-smi 不可用，且找不到内核 ${KERNEL_NV_VER} 对应的 GL 库缓存 ($NV_CACHE)。" >&2
    exit 1
  fi
fi

# 默认相机帧率：4060 用 60fps，核显用 30fps
if [ -z "$CAMERA_FPS" ]; then
  if [ "$use_nvidia" = "1" ]; then CAMERA_FPS="60"; else CAMERA_FPS="30"; fi
fi

# 生成 GUI 配置（不影响评测用 configs/）
GUI_CFG="${TMPDIR:-/tmp}/new_armor_gui_${NAME}.yaml"
python3 - "$SRC_CFG" "$GUI_CFG" "$VIEWER_FPS" "$CAMERA_FPS" "$VIEW" <<'PY'
import re, sys
src, dst, viewer_fps, camera_fps, view = sys.argv[1:6]
text = open(src).read()
text, n1 = re.subn(r'(?m)^(\s*viewer_max_fps:)\s*[0-9.]+', r'\g<1> ' + viewer_fps, text, count=1)
text, n2 = re.subn(r'(?m)^(\s*camera_fps:)\s*[0-9.]+', r'\g<1> ' + camera_fps, text, count=1)
if view:
    text, n3 = re.subn(r'(?m)^(\s*initial_view:)\s*"[^"]*"', r'\g<1> "' + view + '"', text, count=1)
    if n3 != 1:
        raise SystemExit('failed to set initial_view')
if n1 != 1 or n2 != 1:
    raise SystemExit('failed to override viewer_max_fps/camera_fps')
open(dst, 'w').write(text)
PY

# ---- 环境变量：只影响本进程/子进程，不改系统显卡模式 ----
unset LIBGL_ALWAYS_SOFTWARE MESA_LOADER_DRIVER_OVERRIDE LP_NUM_THREADS
if [ "$use_nvidia" = "1" ]; then
  export MUJOCO_GL=egl
  export __NV_PRIME_RENDER_OFFLOAD=1
  export __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
  echo "[sim] 渲染后端: NVIDIA RTX 4060（PRIME offload / GLX）"
  if [ "$nvidia_lib" = "cache" ]; then
    echo "[sim] 注意: $nv_note"
  fi
else
  unset MUJOCO_GL __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME \
        __EGL_VENDOR_LIBRARY_FILENAMES
  echo "[sim] 渲染后端: 桌面默认 GPU（Mesa / Intel 核显；已禁用 llvmpipe 软件渲染）"
  if [ "$NVIDIA_MODE" = "auto" ] && command -v nvidia-smi >/dev/null 2>&1; then
    echo "[sim] 提示: nvidia-smi 当前不可用（驱动升级后未重启）；重启后可自动用 4060，或用 --nvidia 配合旧库缓存"
  fi
fi

export ROS_DOMAIN_ID="${SIM_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-10}}"
# 必须和 run_vision.sh / benchmark.py 一致；否则 DDS 分区不同，检测节点收不到 /image_raw
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

set +u
source /opt/ros/humble/setup.bash
source "$SIM_REPO/install/setup.bash"
set -u

# 旧库缓存放在 ROS 环境之后 prepend，避免覆盖 ROS 自己的 LD_LIBRARY_PATH
if [ "$use_nvidia" = "1" ] && [ "$nvidia_lib" = "cache" ]; then
  export LD_LIBRARY_PATH="$NV_CACHE:${LD_LIBRARY_PATH:-}"
fi

echo "[sim] 场景=$NAME  viewer=${VIEWER_FPS}fps  camera=${CAMERA_FPS}fps  ROS_DOMAIN_ID=$ROS_DOMAIN_ID  ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
echo "[sim] GUI 配置: $GUI_CFG"
echo "[sim] 窗口出现后，在另一个终端运行: $HERE/run_vision.sh"
echo "[sim] 窗口右侧 Camera view 可切 Gimbal（或按 F）；关闭窗口 / Ctrl-C 结束仿真"
exec ros2 launch rm_auto_aim_sim sim.launch.py config:="$GUI_CFG"
