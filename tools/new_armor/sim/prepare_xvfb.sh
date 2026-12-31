#!/usr/bin/env bash
# Fetch a private Xvfb into /tmp/xvfb_pkg WITHOUT root (apt-get download + dpkg-deb -x).
# Xvfb is not installed on this machine; Xephyr would need a parent display (the user's
# desktop :1), which we must not touch.  Xvfb gives a pure virtual display with GLX
# (Mesa llvmpipe software rendering), so the unmodified C++ simulator runs headless
# on a private display :9x.
set -euo pipefail
PREFIX=${XVFB_PREFIX:-/tmp/xvfb_pkg}
mkdir -p "$PREFIX"
cd "$PREFIX"
if [ -x root/usr/bin/Xvfb ] && [ -z "$(ldd root/usr/bin/Xvfb 2>/dev/null | grep 'not found' || true)" ]; then
  echo "[prepare_xvfb] already available: $PREFIX/root/usr/bin/Xvfb"
  exit 0
fi
echo "[prepare_xvfb] downloading xvfb packages into $PREFIX ..."
for p in xvfb xserver-common x11-xkb-utils xauth; do
  apt-get download "$p" >/dev/null 2>&1 || { echo "apt-get download $p failed (need network/apt mirror)"; exit 1; }
done
mkdir -p root
for d in *.deb; do dpkg-deb -x "$d" root/; done
ldd root/usr/bin/Xvfb | grep 'not found' && { echo "missing libs for Xvfb"; exit 1; } || true
echo "[prepare_xvfb] OK: $PREFIX/root/usr/bin/Xvfb"
