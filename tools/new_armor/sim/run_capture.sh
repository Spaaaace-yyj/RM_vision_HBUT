#!/usr/bin/env bash
# Capture one scenario from the REAL rm_auto_aim_sim (unmodified C++ binary) on a
# private Xvfb display, with software GL, low priority and a single process tree so
# DDS discovery between simulator and recorder works.
#
#   tools/new_armor/sim/run_capture.sh n3_blue_2.8m
#   tools/new_armor/sim/run_capture.sh n3_blue_2.8m --out /tmp/foo --format png --frames 20
#
# Never touches the user's DISPLAY=:1.  Requires: private Xvfb (prepare_xvfb.sh),
# ROS 2 Humble, built simulator at ~/RM_auto_aim_sim/build/rm_auto_aim_sim/rm_auto_aim_sim.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_REPO="${RM_AUTO_AIM_SIM:-$HOME/RM_auto_aim_sim}"
SIM_BIN="$SIM_REPO/build/rm_auto_aim_sim/rm_auto_aim_sim"
CONFIG_DIR="$HERE/configs"
SCENARIO="${1:?usage: run_capture.sh <scenario> [--out DIR] [--frames N] [--seconds S] [--format jpg|png]}"
shift

OUT="/tmp/new_armor_sim/raw/$SCENARIO"
FRAMES=""; SECONDS_=""; FORMAT=""; DURATION=""; JPEG_Q=97
while [ $# -gt 0 ]; do
  case "$1" in
    --out) OUT="$2"; shift 2;;
    --frames) FRAMES="$2"; shift 2;;
    --seconds) SECONDS_="$2"; shift 2;;
    --format) FORMAT="$2"; shift 2;;
    --jpeg-quality) JPEG_Q="$2"; shift 2;;
    --duration) DURATION="$2"; shift 2;;
    --keep) KEEP=1; shift;;
    *) echo "unknown arg: $1" >&2; exit 2;;
  esac
done

# ---- scenario config (rendered from stock sim.yaml, never edits the sim repo) ----
if [ ! -f "$CONFIG_DIR/$SCENARIO.yaml" ]; then
  python3 "$HERE/sim_config.py" --name "$SCENARIO" >/dev/null
fi
CONFIG="$CONFIG_DIR/$SCENARIO.yaml"
read -r CFG_FRAMES CFG_SECONDS CFG_FORMAT < <(/usr/bin/python3 - "$CONFIG_DIR/$SCENARIO.json" <<'PY'
import json,sys
m=json.load(open(sys.argv[1]))
c=m["capture"]
print(c.get("frames",40), c.get("seconds",0.0), c.get("format","jpg"))
PY
)
FRAMES="${FRAMES:-$CFG_FRAMES}"
SECONDS_="${SECONDS_:-$CFG_SECONDS}"
FORMAT="${FORMAT:-$CFG_FORMAT}"
# sim keeps running until the recorder has its frames (or this safety cap);
# measured software-render capture rate is ~5-10 FPS, so frames/5 + 6 s is generous.
[ -n "$DURATION" ] || DURATION=$(/usr/bin/python3 -c "print(round(max(float('$SECONDS_')+4.0, int('$FRAMES')/5.0+6.0),2))")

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
set -u
export ROS_DOMAIN_ID="${SIM_ROS_DOMAIN_ID:-87}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

mkdir -p "$OUT/frames"
cp -f "$CONFIG" "$OUT/sim.yaml"
OT="$OUT/recorder.log"

cleanup() {
  [ -n "${REC_PID:-}" ] && kill -TERM "$REC_PID" 2>/dev/null || true
  [ -n "${SIM_PID:-}" ] && kill -TERM "$SIM_PID" 2>/dev/null || true
  sleep 0.2
  [ -n "${SIM_PID:-}" ] && kill -KILL "$SIM_PID" 2>/dev/null || true
  [ -n "${XVFB_PID:-}" ] && kill -TERM "$XVFB_PID" 2>/dev/null || true
}
trap cleanup EXIT

echo "[capture] scenario=$SCENARIO display=$DISP domain=$ROS_DOMAIN_ID out=$OUT frames=$FRAMES seconds=$SECONDS_ format=$FORMAT sim_duration=${DURATION}s"
"$XVFB_BIN" "$DISP" -screen 0 1280x1024x24 -ac +extension GLX +render -noreset -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
for _ in $(seq 1 50); do xdpyinfo -display "$DISP" >/dev/null 2>&1 && break; sleep 0.1; done
xdpyinfo -display "$DISP" >/dev/null 2>&1 || { echo "[capture] Xvfb failed to start"; cat "$OUT/xvfb.log"; exit 1; }

# ---- audio/GL environment for the simulator -----------------------------------
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS="${LP_NUM_THREADS:-4}"
export MESA_LOADER_DRIVER_OVERRIDE=llvmpipe
export vblank_mode=0

( DISPLAY="$DISP" nice -n "${NICE_LEVEL:-10}" "$SIM_BIN" --config "$CONFIG" --duration "$DURATION" >"$OUT/sim.log" 2>&1 ) &
SIM_PID=$!

# ---- recorder ------------------------------------------------------------------
MAX_WALL=$(/usr/bin/python3 -c "print(round(float('$DURATION')+6,1))")
DISPLAY="$DISP" /usr/bin/python3 "$HERE/record_sim.py" --out "$OUT" \
  --frames "$FRAMES" --seconds "$SECONDS_" --format "$FORMAT" --jpeg-quality "$JPEG_Q" --max-wall "$MAX_WALL" \
  >"$OT" 2>&1 &
REC_PID=$!

# wait for recorder, watching the simulator
while kill -0 "$REC_PID" 2>/dev/null; do
  if ! kill -0 "$SIM_PID" 2>/dev/null; then
    sleep 1.2
    break
  fi
  sleep 0.2
done
if kill -0 "$REC_PID" 2>/dev/null; then
  # give recorder a moment to drain then stop it
  sleep 1.0
  kill -TERM "$REC_PID" 2>/dev/null || true
fi
wait "$REC_PID" 2>/dev/null || true
REC_PID=""

if kill -0 "$SIM_PID" 2>/dev/null; then
  kill -TERM "$SIM_PID" 2>/dev/null || true
  for _ in $(seq 1 20); do kill -0 "$SIM_PID" 2>/dev/null || break; sleep 0.1; done
  kill -KILL "$SIM_PID" 2>/dev/null || true
fi
wait "$SIM_PID" 2>/dev/null || true
SIM_PID=""
kill -TERM "$XVFB_PID" 2>/dev/null || true
wait "$XVFB_PID" 2>/dev/null || true
XVFB_PID=""
trap - EXIT

N=$(ls "$OUT/frames" 2>/dev/null | wc -l)
echo "[capture] frames=$N"
tail -n 3 "$OT" || true
if [ "$N" -eq 0 ]; then
  echo "---- sim.log (tail) ----"; tail -n 30 "$OUT/sim.log" || true
  exit 1
fi
echo "[capture] done -> $OUT"
