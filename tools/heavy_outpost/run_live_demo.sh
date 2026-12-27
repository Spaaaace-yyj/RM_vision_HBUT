#!/usr/bin/env bash
# 重装前哨站自瞄 · 桌面一键实时演示（在屏幕上同时打开 MuJoCo 三维画面和实时数据面板）。
#
# 特点：
#   - 使用独立的 ROS_DOMAIN_ID=42，不干扰用户其它 ROS2 域；
#   - 模拟器配置写到 /tmp/heavy_outpost_live/，绝不修改 ~/RM_auto_aim_sim 下任何文件；
#   - 42mm 大弹丸（42.5mm / 44.5g / 16.5 m/s）+ 重云台慢伺服（默认 0.5 rad/s）；
#   - 软渲染线程数限制为 LP_NUM_THREADS（默认 4，机器 20 核不会挤占桌面），nice 低优先级；
#   - 收到退出信号时只清理本脚本启动的三个进程组。
# 注意：不能开 set -u，否则 ROS setup.bash 的 AMENT_TRACE_SETUP_FILES 会报未绑定变量退出

STANCE="${1:-fixed}"
SERVO_SPEED="${2:-0.5}"
DOMAIN_ID="${DOMAIN_ID:-42}"

WS="$HOME/RM_vision_HBUT"
SIM_WS="$HOME/RM_auto_aim_sim"
RUN_DIR="/tmp/heavy_outpost_live_demo"
mkdir -p "$RUN_DIR"
cd "$RUN_DIR"

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID="$DOMAIN_ID"
export DISPLAY="${DISPLAY:-:1}"

# 1. 生成演示专用模拟器配置（42mm + 重云台慢伺服 + 前哨站，第一人称初始机位便于直接观看）
/usr/bin/python3 "$WS/tools/heavy_outpost/make_sim_config.py" \
    --out "$RUN_DIR/sim_live.yaml" \
    --servo-speed "$SERVO_SPEED" \
    --projectile-speed 16.5 \
    --spin-omega 2.513274122871834 \
    --distance 4.0 \
    --fire-rate-hz 10.0 >/dev/null

/usr/bin/python3 - "$RUN_DIR/sim_live.yaml" << 'PYEOF'
import sys, yaml
p = sys.argv[1]
d = yaml.safe_load(open(p))
r = d['rm_auto_aim_sim']['ros__parameters']
r['viewer_max_fps'] = 25.0
r['camera_fps'] = 60.0
r['camera_shader'] = True
r['initial_view'] = 'orbit'
r['show_charts'] = False
r['show_perf_plots'] = False
yaml.safe_dump(d, open(p, 'w'), allow_unicode=True)
PYEOF

SIM_PID=""
AIM_PID=""
HUD_PID=""

cleanup() {
    trap - EXIT INT TERM
    echo "[demo] 正在清理本演示启动的进程..."
    for pid in "$HUD_PID" "$AIM_PID" "$SIM_PID"; do
        if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
            kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
        fi
    done
    sleep 1.5
    for pid in "$HUD_PID" "$AIM_PID" "$SIM_PID"; do
        if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
            kill -KILL -- "-$pid" 2>/dev/null || true
        fi
    done
}
trap cleanup EXIT INT TERM

echo "[demo] 启动模拟器（42mm / 16.5m/s，云台限速 ${SERVO_SPEED} rad/s）..."
env -u __NV_PRIME_RENDER_OFFLOAD -u __EGL_VENDOR_LIBRARY_FILENAMES \
    MUJOCO_GL=glfw LIBGL_ALWAYS_SOFTWARE=1 __GLX_VENDOR_LIBRARY_NAME=mesa \
    LP_NUM_THREADS=4 OMP_NUM_THREADS=2 \
    stdbuf -oL -eL nice -n 10 setsid "$SIM_WS/build/rm_auto_aim_sim/rm_auto_aim_sim" \
    --config "$RUN_DIR/sim_live.yaml" > "$RUN_DIR/sim.log" 2>&1 &
SIM_PID=$!
echo "$SIM_PID" > "$RUN_DIR/sim.pgid"

sleep 4

echo "[demo] 启动重装自瞄视觉与控制节点（stance=$STANCE）..."
nice -n 5 setsid ros2 launch bringup armor_heavy_outpost_launch.py \
    use_mujoco:=True use_sim_time:=True use_serial:=False \
    heavy_stance_mode:="$STANCE" heavy_shoot_speed:=16.5 \
    > "$RUN_DIR/aim.log" 2>&1 &
AIM_PID=$!
echo "$AIM_PID" > "$RUN_DIR/aim.pgid"

sleep 3

echo "[demo] 启动实时效果面板..."
/usr/bin/python3 "$WS/tools/heavy_outpost/live_demo.py" \
    --mode "$STANCE" --servo-speed "$SERVO_SPEED" --domain-id "$DOMAIN_ID" \
    > "$RUN_DIR/hud.log" 2>&1 &
HUD_PID=$!
echo "$HUD_PID" > "$RUN_DIR/hud.pgid"

echo "[demo] 全部启动完成（RUN_DIR=$RUN_DIR）。关闭本脚本会一并关闭演示窗口。"
# 挂起等待，任一关键子进程退出也保持其它继续运行，直到收到停止信号
wait
