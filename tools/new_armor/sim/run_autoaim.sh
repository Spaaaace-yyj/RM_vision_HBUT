#!/usr/bin/env bash
# End-to-end self-aim verification on the REAL simulator (private Xvfb, no desktop).
#
#   tools/new_armor/sim/run_autoaim.sh --mode py-gt  --scenario n3_blue_2.8m --seconds 12
#   tools/new_armor/sim/run_autoaim.sh --mode py-det --scenario n3_blue_2.8m --seconds 12
#   tools/new_armor/sim/run_autoaim.sh --mode cxx    --scenario n3_blue_2.8m --seconds 15
#
# Modes
#   py-gt   : simulator + tools/new_armor/sim/autoaim/self_aim.py --source gt
#             (aim from simulator GT via /clock+/tf, publish /gimbal/target_* + fire)
#   py-det  : simulator + self_aim.py --source detector
#             (detect -> PnP -> ballistic aim -> fire; needs tools/new_armor/detector)
#   cxx     : simulator + bringup armor_launch.py (C++ detector/tracker/controller)
#             + self_aim.py --source monitor (records /detector/armors, /tracker/target,
#             /sim/statistics, /sim/projectile_hit; does NOT publish gimbal commands)
#
# Options: --out DIR  --seconds N  --domain 87  --detector PATH  --no-fire  --keep
# Env: CXX_LAUNCH (default: ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True
#                  tracker_overlay_debug:=False)
#      tracker_overlay_debug 默认关：monitor 不看 /debug/tracker_overlay_img，省掉 overlay 节点的
#      解码+投影+重编码 CPU，检测/控制帧率更高（需要 overlay 图时显式传 CXX_LAUNCH=...:=True）。
#      ROS_DOMAIN_ID / SIM_ROS_DOMAIN_ID, LP_NUM_THREADS, SIM_REPO, RM_VISION_REPO
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_REPO="${SIM_REPO:-$HOME/RM_auto_aim_sim}"
VISION_REPO="${RM_VISION_REPO:-$HOME/RM_vision_HBUT}"
SIM_BIN="$SIM_REPO/build/rm_auto_aim_sim/rm_auto_aim_sim"
MODE="py-gt"; SCENARIO="n3_blue_2.8m"; SECONDS_=12; OUT=""; DOMAIN=""; DETECTOR=""; FIRE=1
while [ $# -gt 0 ]; do
  case "$1" in
    --mode) MODE="$2"; shift 2;;
    --scenario) SCENARIO="$2"; shift 2;;
    --seconds) SECONDS_="$2"; shift 2;;
    --out) OUT="$2"; shift 2;;
    --domain) DOMAIN="$2"; shift 2;;
    --detector) DETECTOR="$2"; shift 2;;
    --no-fire) FIRE=0; shift;;
    *) echo "unknown arg $1" >&2; exit 2;;
  esac
done
TS="$(date +%Y%m%d_%H%M%S)"
OUT="${OUT:-/tmp/new_armor_sim/autoaim/${MODE}_${SCENARIO}_${TS}}"
mkdir -p "$OUT"
if [ ! -f "$HERE/configs/$SCENARIO.yaml" ]; then
  python3 "$HERE/sim_config.py" --name "$SCENARIO" >/dev/null
fi
CONFIG="$HERE/configs/$SCENARIO.yaml"
SIM_DURATION=$(/usr/bin/python3 -c "print(round(float('$SECONDS_')+9.0,1))")

# ---- private display -----------------------------------------------------------
XVFB_PREFIX="${XVFB_PREFIX:-/tmp/xvfb_pkg}"
if ! command -v Xvfb >/dev/null 2>&1; then
  bash "$HERE/prepare_xvfb.sh" >/dev/null
  XVFB_BIN="$XVFB_PREFIX/root/usr/bin/Xvfb"
  export LD_LIBRARY_PATH="$(find "$XVFB_PREFIX/root/usr/lib" -name '*.so*' -printf '%h\n' 2>/dev/null | sort -u | tr '\n' ':')${LD_LIBRARY_PATH:-}"
  export PATH="$XVFB_PREFIX/root/usr/bin:$PATH"
else
  XVFB_BIN="$(command -v Xvfb)"
fi
DISP_NUM=97
while [ -e "/tmp/.X11-unix/X$DISP_NUM" ] || [ -e "/tmp/.X$DISP_NUM-lock" ]; do DISP_NUM=$((DISP_NUM+1)); done
DISP=":$DISP_NUM"

# ---- ROS environment -----------------------------------------------------------
set +u
source /opt/ros/humble/setup.bash
source "$SIM_REPO/install/setup.bash" 2>/dev/null || true
if [ "$MODE" = "cxx" ]; then source "$VISION_REPO/install/setup.bash" 2>/dev/null || true; fi
set -u
export ROS_DOMAIN_ID="${DOMAIN:-${SIM_ROS_DOMAIN_ID:-87}}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

cleanup() {
  set +e
  [ -n "${MON_PID:-}" ] && kill -INT "$MON_PID" 2>/dev/null
  [ -n "${BRINGUP_PID:-}" ] && kill -INT -"$BRINGUP_PID" 2>/dev/null
  sleep 0.3
  [ -n "${BRINGUP_PID:-}" ] && kill -TERM -"$BRINGUP_PID" 2>/dev/null
  [ -n "${BRINGUP_PID:-}" ] && kill -TERM "$BRINGUP_PID" 2>/dev/null
  [ -n "${MON_PID:-}" ] && kill -TERM "$MON_PID" 2>/dev/null
  [ -n "${SIM_PID:-}" ] && kill -TERM "$SIM_PID" 2>/dev/null
  sleep 0.3
  [ -n "${BRINGUP_PID:-}" ] && kill -KILL -"$BRINGUP_PID" 2>/dev/null
  [ -n "${BRINGUP_PID:-}" ] && kill -KILL "$BRINGUP_PID" 2>/dev/null
  [ -n "${MON_PID:-}" ] && kill -KILL "$MON_PID" 2>/dev/null
  [ -n "${SIM_PID:-}" ] && kill -KILL "$SIM_PID" 2>/dev/null
  [ -n "${XVFB_PID:-}" ] && kill -TERM "$XVFB_PID" 2>/dev/null
}
trap cleanup EXIT

echo "[autoaim] mode=$MODE scenario=$SCENARIO seconds=$SECONDS_ domain=$ROS_DOMAIN_ID display=$DISP out=$OUT"
"$XVFB_BIN" "$DISP" -screen 0 1280x1024x24 -ac +extension GLX +render -noreset -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
for _ in $(seq 1 50); do xdpyinfo -display "$DISP" >/dev/null 2>&1 && break; sleep 0.1; done
xdpyinfo -display "$DISP" >/dev/null 2>&1 || { echo "[autoaim] Xvfb failed"; cat "$OUT/xvfb.log"; exit 1; }

export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS="${LP_NUM_THREADS:-4}" MESA_LOADER_DRIVER_OVERRIDE=llvmpipe vblank_mode=0
( DISPLAY="$DISP" nice -n "${NICE_LEVEL:-10}" "$SIM_BIN" --config "$CONFIG" --duration "$SIM_DURATION" >"$OUT/sim.log" 2>&1 ) &
SIM_PID=$!
echo "[autoaim] simulator pid=$SIM_PID (duration ${SIM_DURATION}s)"
sleep 1.5

AIM_ARGS=(--out "$OUT" --scenario "$SCENARIO" --seconds "$SECONDS_")
[ "$FIRE" = 1 ] || AIM_ARGS+=(--no-fire)
case "$MODE" in
  py-gt)
    /usr/bin/python3 "$HERE/autoaim/self_aim.py" --source gt --mode "$MODE" "${AIM_ARGS[@]}" \
      >"$OUT/self_aim.log" 2>&1 &
    MON_PID=$!
    ;;
  py-det)
    [ -n "$DETECTOR" ] && AIM_ARGS+=(--detector "$DETECTOR")
    /usr/bin/python3 "$HERE/autoaim/self_aim.py" --source detector --mode "$MODE" "${AIM_ARGS[@]}" \
      >"$OUT/self_aim.log" 2>&1 &
    MON_PID=$!
    ;;
  cxx)
    LAUNCH_CMD="${CXX_LAUNCH:-ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True tracker_overlay_debug:=False}"
    # setsid -> own process group, so cleanup can kill launch + all child nodes
    setsid bash -c "$LAUNCH_CMD" >"$OUT/bringup.log" 2>&1 &
    BRINGUP_PID=$!
    echo "[autoaim] bringup pid=$BRINGUP_PID: $LAUNCH_CMD"
    /usr/bin/python3 "$HERE/autoaim/self_aim.py" --source monitor --mode "$MODE" "${AIM_ARGS[@]}" \
      --watch-topic /detector/armors --watch-topic /tracker/target \
      --watch-topic /gimbal/yaw --watch-topic /gimbal/pitch \
      --watch-topic /sim/armor_hit_count --watch-topic /sim/armor_hit_rate \
      >"$OUT/self_aim.log" 2>&1 &
    MON_PID=$!
    ;;
  *) echo "unknown mode $MODE" >&2; exit 2;;
esac

# wait for the driver/monitor to finish (it stops after --seconds or when sim ends)
while kill -0 "$MON_PID" 2>/dev/null; do
  if ! kill -0 "$SIM_PID" 2>/dev/null; then sleep 1.0; break; fi
  sleep 0.2
done
if kill -0 "$MON_PID" 2>/dev/null; then sleep 1.0; kill -INT "$MON_PID" 2>/dev/null || true; fi
wait "$MON_PID" 2>/dev/null || true
MON_PID=""
if [ -n "${BRINGUP_PID:-}" ]; then
  kill -INT -"$BRINGUP_PID" 2>/dev/null || true
  for _ in $(seq 1 30); do kill -0 "$BRINGUP_PID" 2>/dev/null || break; sleep 0.1; done
  kill -TERM -"$BRINGUP_PID" 2>/dev/null || true
  kill -TERM "$BRINGUP_PID" 2>/dev/null || true
  for _ in $(seq 1 15); do kill -0 "$BRINGUP_PID" 2>/dev/null || break; sleep 0.1; done
  kill -KILL -"$BRINGUP_PID" 2>/dev/null || true
  kill -KILL "$BRINGUP_PID" 2>/dev/null || true
  wait "$BRINGUP_PID" 2>/dev/null || true
  BRINGUP_PID=""
fi
kill -TERM "$SIM_PID" 2>/dev/null || true
for _ in $(seq 1 20); do kill -0 "$SIM_PID" 2>/dev/null || break; sleep 0.1; done
kill -KILL "$SIM_PID" 2>/dev/null || true
wait "$SIM_PID" 2>/dev/null || true
SIM_PID=""
kill -TERM "$XVFB_PID" 2>/dev/null || true
wait "$XVFB_PID" 2>/dev/null || true
XVFB_PID=""
trap - EXIT

echo "---- driver log (tail) ----"
tail -n 14 "$OUT/self_aim.log" 2>/dev/null || true
if [ -f "$OUT/report.json" ]; then
  echo "[autoaim] report: $OUT/report.json"
else
  echo "[autoaim] no report.json; sim.log tail:"; tail -n 20 "$OUT/sim.log" || true
  [ -f "$OUT/bringup.log" ] && { echo "---- bringup log (tail) ----"; tail -n 20 "$OUT/bringup.log"; }
  exit 1
fi
echo "[autoaim] done -> $OUT"
