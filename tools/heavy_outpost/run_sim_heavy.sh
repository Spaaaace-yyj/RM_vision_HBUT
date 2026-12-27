#!/usr/bin/env bash
# 启动“重装大弹丸 + 重云台慢响应”的 MuJoCo 前哨站模拟器（不改模拟器目录任何文件）。
#
# 手动启动（默认域 10，可 export ROS_DOMAIN_ID 覆盖）：
#   ./run_sim_heavy.sh
#   SERVO_SPEED=0.6 SHOOT_SPEED=16.0 DURATION=120 ./run_sim_heavy.sh
#
# 然后另开终端启动自瞄：
#   export ROS_DOMAIN_ID=10
#   source /opt/ros/humble/setup.bash && source ~/RM_vision_HBUT/install/setup.bash
#   ros2 launch bringup armor_heavy_outpost_launch.py use_mujoco:=True use_sim_time:=True
set -e

WS="${HOME}/RM_vision_HBUT"
SIM_SRC="${HOME}/RM_auto_aim_sim"
WORK_DIR="/tmp/heavy_outpost_sim"
mkdir -p "$WORK_DIR"
CFG="$WORK_DIR/sim_heavy.yaml"

source /opt/ros/humble/setup.bash
if [ -f "$SIM_SRC/install/setup.bash" ]; then
    source "$SIM_SRC/install/setup.bash"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}"
export DISPLAY="${DISPLAY:-:1}"

# 显卡选择：默认优先用系统正常 GPU（有 N 卡驱动则走独显 EGL），无 N 卡驱动自动退回 Mesa 软件渲染
if [ "${FORCE_SOFTWARE_GL:-0}" = "1" ] || ! nvidia-smi >/dev/null 2>&1; then
    export MUJOCO_GL=glfw
    export LIBGL_ALWAYS_SOFTWARE=1
    export __GLX_VENDOR_LIBRARY_NAME=mesa
    unset __NV_PRIME_RENDER_OFFLOAD __EGL_VENDOR_LIBRARY_FILENAMES
else
    export MUJOCO_GL=egl
    export __NV_PRIME_RENDER_OFFLOAD=1
    export __GLX_VENDOR_LIBRARY_NAME=nvidia
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi
EXTRA_SHADER_ARG=""
if [ "${CAMERA_SHADER:-1}" = "0" ]; then
    EXTRA_SHADER_ARG="--no-shader"
fi

/usr/bin/python3 "$WS/tools/heavy_outpost/make_sim_config.py" \
    --out "$CFG" \
    --servo-speed "${SERVO_SPEED:-1.0}" \
    --projectile-speed "${SHOOT_SPEED:-16.5}" \
    --spin-omega "${SPIN_OMEGA:-2.513274122871834}" \
    --distance "${DISTANCE:-4.0}" \
    --fire-rate-hz "${FIRE_RATE_HZ:-10.0}" \
    $EXTRA_SHADER_ARG

cd "$WORK_DIR"   # 让 MUJOCO_LOG.TXT 落在 /tmp，不污染任何仓库
DURATION_ARG=()
if [ -n "${DURATION:-}" ]; then
    DURATION_ARG=(--duration "$DURATION")
fi
exec ros2 run rm_auto_aim_sim rm_auto_aim_sim --config "$CFG" "${DURATION_ARG[@]}"
