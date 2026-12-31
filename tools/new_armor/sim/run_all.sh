#!/usr/bin/env bash
# Capture the full scenario matrix from the real simulator and build the full dataset.
#   tools/new_armor/sim/run_all.sh [--force] [--scenarios n3_blue_2.8m,n1_red_2.8m] [--no-build]
# Outputs:
#   /tmp/new_armor_sim/raw/<scenario>/      raw captures (BGR .raw + metadata)
#   /tmp/new_armor_sim/full/<scenario>/     JPEG frames + gt.json + provenance
# Expected time: ~33 scenarios x ~9 s ~= 5 min on this machine (software GL).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RAW_ROOT="${RAW_ROOT:-/tmp/new_armor_sim/raw}"
FULL_ROOT="${FULL_ROOT:-/tmp/new_armor_sim/full}"
FORCE=0; BUILD=1; NAMES=""
while [ $# -gt 0 ]; do
  case "$1" in
    --force) FORCE=1; shift;;
    --no-build) BUILD=0; shift;;
    --scenarios) NAMES="$2"; shift 2;;
    *) echo "unknown arg $1" >&2; exit 2;;
  esac
done
[ -n "$NAMES" ] || NAMES="$(python3 "$HERE/scenarios.py" --names)"
NAMES="${NAMES//,/ }"
mkdir -p "$RAW_ROOT" "$FULL_ROOT"
FAILED=()
for s in $NAMES; do
  if [ "$FORCE" = 1 ] || [ ! -f "$RAW_ROOT/$s/meta.jsonl" ]; then
    echo "=== [run_all] capture $s ==="
    if ! "$HERE/run_capture.sh" "$s" --out "$RAW_ROOT/$s" >"$RAW_ROOT/$s.log" 2>&1; then
      echo "[run_all] capture FAILED: $s (see $RAW_ROOT/$s.log)"
      FAILED+=("$s")
    else
      tail -n 2 "$RAW_ROOT/$s.log" | sed 's/^/    /'
    fi
  else
    echo "=== [run_all] reuse $s ==="
  fi
done
if [ "${#FAILED[@]}" -gt 0 ]; then
  echo "[run_all] failed scenarios: ${FAILED[*]}"
fi
if [ "$BUILD" = 1 ]; then
  python3 "$HERE/build_dataset.py" --raw-root "$RAW_ROOT" --out "$FULL_ROOT" --select all \
    --format jpg --jpeg-quality 92 --scenarios all
fi
echo "[run_all] done. raw=$RAW_ROOT full=$FULL_ROOT"
