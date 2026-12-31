#!/usr/bin/env python3
"""Verify RM 2027 new-armor mesh dimensions & bezel clipping against official fig 3-16.

Reads the simulator meshes from an output directory produced by
`~/RM_auto_aim_sim/tools/build_new_armor_assets.py` (run with --out-dir /tmp/meshcheck).
No repository files are modified.
"""
import math, pathlib

MESH_DIR = pathlib.Path("/tmp/meshcheck")

def parse_obj(path):
    vs = []
    for l in path.read_text().splitlines():
        if l.startswith("v "):
            vs.append(tuple(float(x) * 1000.0 for x in l.split()[1:4]))
    return vs

def bbox(vs):
    xs, ys, zs = zip(*vs)
    return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))

print("== mesh envelopes (mm) ==")
for name in ["new_armor_housing.obj", "new_armor_screen.obj",
             "new_armor_leds_1.obj", "new_armor_leds_3.obj",
             "new_armor_leds_4.obj", "new_armor_leds_7.obj"]:
    vs = parse_obj(MESH_DIR / name)
    bx, by, bz = bbox(vs)
    print(f"{name:24s} x[{bx[0]:.2f},{bx[1]:.2f}] y[{by[0]:.2f},{by[1]:.2f}] z[{bz[0]:.2f},{bz[1]:.2f}] "
          f"w={by[1]-by[0]:.2f} h={bz[1]-bz[0]:.2f} verts={len(vs)}")

# Housing inner bevel: rim_inner 116x100 at x=+5.0 -> opening 111x96 at x=+2.5
# => x_bezel_top(z) = 2.5 + (z-48) * (5.0-2.5)/(50-48) = 2.5 + 1.25*(z-48)
# LED ring top/bottom rows: centre z=+-48.0, base octagon circumradius 1.95 -> flat radius 1.95*cos(22.5)=1.802
# LED frustum: base x=2.5, top x=3.35 (r_top=1.45 -> flat 1.3395).
PITCH = 6.4
R_BASE, R_TOP, X_BASE, X_TOP = 1.95, 1.45, 2.5, 3.35
COS22 = math.cos(math.pi / 8.0)          # octagon flat-to-flat factor
FLAT_BASE, FLAT_TOP = R_BASE * COS22, R_TOP * COS22

ring_half_y = 8.5 * PITCH + FLAT_BASE      # 56.202 mm
ring_half_z = 7.5 * PITCH + FLAT_BASE      # 49.802 mm
print("\n== LED ring outer envelope (mesh truth) ==")
print(f"ring centres: +-{8.5*PITCH:.1f} x +-{7.5*PITCH:.1f} mm")
print(f"base flat radius = 1.95*cos(22.5deg) = {FLAT_BASE:.3f} mm")
print(f"mesh LED base envelope = {2*ring_half_y:.3f} x {2*ring_half_z:.3f} mm")
print("GT ring_outer = 112.4 x 99.6 mm  -> matches mesh LED base envelope (rounding)")

# Top row LED visibility (viewed from +X) against the inner bevel x_b(z)
# LED front face at x=X_TOP for z <= 48+FLAT_TOP; side wall down to (X_BASE, 48+FLAT_BASE).
z_base, z_top = 48.0 + FLAT_BASE, 48.0 + FLAT_TOP
x_bezel = lambda z: 2.5 + 1.25 * (z - 48.0)
z_vis = 48.0 + (X_TOP - 2.5) / 1.25      # where bevel crosses the LED top face
# side wall never visible beyond z_top because bevel is already in front of x_top there
print("\n== bezel clipping of ring LEDs (mesh opening 111x96 at x=+2.5, rim_inner 116x100 at x=+5) ==")
print(f"top/bottom row LED: base flat z=+-{z_base:.3f}, top face flat z=+-{z_top:.3f}")
print(f"bevel x at top-face edge z={z_top:.3f} is {x_bezel(z_top):.3f} > LED x={X_TOP} -> clipped")
print(f"visible limit: bevel x == LED top-face x -> z={z_vis:.3f} mm -> visible ring height = {2*z_vis:.3f} mm")
# Left/right cols: opening half-width 55.5, rim_inner half-width 58 -> bevel x(y)=2.5+(y-55.5)=y-53.0
y_base, y_top = 54.4 + FLAT_BASE, 54.4 + FLAT_TOP
# solve side wall x(y) = bevel x(y)
x_side = lambda y: X_TOP - (y - y_top) / (y_base - y_top) * (X_TOP - X_BASE)
lo, hi = y_top, y_base
for _ in range(80):
    mid = 0.5 * (lo + hi)
    if x_side(mid) > (mid - 53.0):
        lo = mid
    else:
        hi = mid
y_vis = lo
print(f"left/right col LED: base flat y=+-{y_base:.3f}, top face flat y=+-{y_top:.3f}")
print(f"visible half-width = {y_vis:.3f} -> visible ring width = {2*y_vis:.3f} mm")

print("\n== summary ==")
print(f"visible ring outer (sim mesh)  = {2*y_vis:.2f} x {2*z_vis:.2f} mm")
print(f"GT ring_outer (sim)            = 112.40 x 99.60 mm")
print(f"difference (GT - visible)      = {112.4-2*y_vis:.2f} mm ({100*(112.4-2*y_vis)/112.4:.2f}%) width, "
      f"{99.6-2*z_vis:.2f} mm ({100*(99.6-2*z_vis)/99.6:.2f}%) height")

# Official fig 3-16 measured steps (f-003.png, scale from 111 mm dimension line: 347 px / 111 mm = 3.126 px/mm)
S = 347.0 / 111.0
print("\n== official fig 3-16 measured steps (raster, 3.126 px/mm) ==")
for name, x0, x1, y0, y1 in [
    ("body (labeled 141x136, 135x125 unlabelled)", 108.5, 526.0, 106.0, 494.5),
    ("bezel outer step", 131.0, 503.0, 123.0, 476.0),
    ("bezel aperture step (un-dimensioned)", 137.0, 497.0, 137.0, 456.0),
    ("effective detection area (hatched, 111x96)", 144.0, 491.0, 149.0, 450.0),
]:
    print(f"{name:48s} {abs(x1-x0)/S:6.1f} x {abs(y1-y0)/S:6.1f} mm")
print(f"ring envelope 112.4x99.6 inside aperture {abs(497-137)/S:.1f}x{abs(456-137)/S:.1f}: "
      f"margin {((abs(497-137)/S)-112.4)/2:.1f} / {((abs(456-137)/S)-99.6)/2:.1f} mm per side")
