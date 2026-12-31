#!/usr/bin/env python3
"""Independent check of the RM 2027 dot-matrix armor LED layout against the
official Appendix 3 photos of 《RoboMaster 2027 制作规范手册 V1.1.0 (20261230)》.

For each of the 8 robot photos (red/blue x number 1/3/4/7):
  * detect LED cores (G>150 & B>80, white-hot core of red/blue LEDs),
  * estimate the module body outline from the photo silhouette,
  * fit an affine map from the simulator's hypothesized LED lattice
    (pitch = 1 unit; ring u/v = +-8.5/+-7.5; digit 12 rows) to pixels,
  * report how many of the 64 ring LEDs and the 44/54/60/51 digit LEDs are matched.

Run:  python3 verify_appendix3_lattice.py
Only needs numpy + opencv-python (cv2). Photos are the ones saved next to this script.
"""
from pathlib import Path
import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
PATS = {
    1: ["...###", "..####", ".#####", "######", "##.###", "...###", "...###", "...###", "...###", "...###", "...###", "...###"],
    3: [".######.", "########", "##....##", "......##", "......##", "..#####.", "..#####.", "......##", "......##", "##....##", "########", ".######."],
    4: [".......##.", "......###.", ".....####.", "....#####.", "...##.###.", "..##..###.", ".##...###.", "##....###.", "##########", "##########", "......###.", "......###."],
    7: ["########", "########", "########", ".....###", ".....###", ".....###", ".....###", ".....###", ".....###", ".....###", ".....###", ".....###"],
}
COL_OFF = {1: -3.5, 3: -3.5, 4: -4.5, 7: -3.5}
PHOTOS = [
    ("appendix3_red_1.jpg", 1, "red 1"), ("appendix3_red_3.jpg", 3, "red 3"),
    ("appendix3_red_4.jpg", 4, "red 4"), ("appendix3_red_7.jpg", 7, "red 7"),
    ("appendix3_blue_1.jpg", 1, "blue 1"), ("appendix3_blue_3.jpg", 3, "blue 3"),
    ("appendix3_blue_4.jpg", 4, "blue 4"), ("appendix3_blue_7.jpg", 7, "blue 7"),
]

def ring_uv():
    pts = []
    for i in range(16):
        pts += [(i - 7.5, 7.5), (i - 7.5, -7.5)]
    for j in range(14):
        pts += [(-8.5, j - 6.5), (8.5, j - 6.5)]
    pts += [(8, 7), (8, -7), (-8, 7), (-8, -7)]
    return np.array(pts, dtype=float)          # 64 ring LEDs

def digit_uv(num):
    pts = []
    for r, row in enumerate(PATS[num]):
        for c, ch in enumerate(row):
            if ch == "#":
                pts.append((c + COL_OFF[num], 5.5 - r))
    return np.array(pts, dtype=float)

def detect(path):
    im = cv2.imread(str(path))
    H, W = im.shape[:2]
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    # Prefer the PDF alpha mask (it gives the exact product silhouette). The mask
    # is stored as paper white = 255; blue_3 has no useful mask and falls back to
    # thresholding the white background.
    mpath = HERE / ("mask_" + path.stem.replace("appendix3_", "") + ".png")
    if mpath.exists():
        ag = cv2.imread(str(mpath), cv2.IMREAD_GRAYSCALE)
        if ag.shape[:2] == (H, W) and (ag > 250).mean() < 0.97:
            m = ag > 128
        else:
            m = g < 235
    else:
        m = g < 235
    widths = np.array([(np.where(m[y])[0].max() - np.where(m[y])[0].min() + 1) if m[y].any() else 0 for y in range(H)])
    brows = np.where(widths > 0.75 * widths.max())[0]
    by0, by1 = brows.min(), brows.max()
    xs = np.where(m[by0:by1 + 1].any(axis=0))[0]
    bx0, bx1 = xs.min(), xs.max()
    cx, cy, bw, bh = (bx0 + bx1) / 2, (by0 + by1) / 2, bx1 - bx0, by1 - by0
    # LED cores: white-hot cores (G and B high for both red and blue LEDs); glow is saturated red/blue only
    B, G, R = [im[:, :, i] for i in range(3)]
    mask = ((G > 150) & (B > 80)).astype(np.uint8)
    x0, x1 = int(cx - 0.435 * bw), int(cx + 0.435 * bw)
    y0, y1 = int(cy - 0.435 * bh), int(cy + 0.435 * bh)
    mask[:y0, :] = 0; mask[y1:, :] = 0; mask[:, :x0] = 0; mask[:, x1:] = 0
    n, lab, stats, cent = cv2.connectedComponentsWithStats(mask, 8)
    blobs = [(cent[i][0], cent[i][1], stats[i, cv2.CC_STAT_AREA]) for i in range(1, n)
             if 4 <= stats[i, cv2.CC_STAT_AREA] <= 600]
    blobs.sort(key=lambda b: -b[2])
    sel = []
    for x, y, a in blobs:
        hit = next((j for j, s in enumerate(sel) if (x - s[0]) ** 2 + (y - s[1]) ** 2 < 13 ** 2), None)
        if hit is None:
            sel.append([x, y, a, 1])
        else:
            s = sel[hit]; s[0] = (s[0] * s[3] + x) / (s[3] + 1); s[1] = (s[1] * s[3] + y) / (s[3] + 1); s[3] += 1
    return np.array([(s[0], s[1]) for s in sel]), (bw, bh)

def fit(pts, num):
    xmin, xmax = pts[:, 0].min(), pts[:, 0].max()
    ymin, ymax = pts[:, 1].min(), pts[:, 1].max()
    px, py = (xmax - xmin) / 17.0, (ymax - ymin) / 15.0
    A = np.array([[px, 0, (xmax + xmin) / 2], [0, -py, (ymax + ymin) / 2]], dtype=float)
    R = ring_uv()
    apply = lambda A, uv: np.stack([A[0, 0] * uv[:, 0] + A[0, 1] * uv[:, 1] + A[0, 2],
                                    A[1, 0] * uv[:, 0] + A[1, 1] * uv[:, 1] + A[1, 2]], axis=1)
    for _ in range(5):
        pred = apply(A, R)
        d2 = ((pts[:, None, :] - pred[None, :, :]) ** 2).sum(axis=2)
        idx, dist = d2.argmin(axis=1), np.sqrt(d2.min(axis=1))
        pairs = {}
        for di, ri in enumerate(idx):
            if dist[di] < 0.75 * min(px, py) and (ri not in pairs or dist[di] < pairs[ri][1]):
                pairs[ri] = (di, dist[di])
        if len(pairs) < 10:
            break
        uv = np.array([R[ri] for ri in pairs]); xy = np.array([pts[pairs[ri][0]] for ri in pairs])
        sol = np.linalg.lstsq(np.hstack([uv, np.ones((len(uv), 1))]), xy, rcond=None)[0]
        A = sol.T
    res = {}
    for name, uvs in [("ring", R), ("digit", digit_uv(num))]:
        pred = apply(A, uvs)
        mind = np.sqrt(((pts[:, None, :] - pred[None, :, :]) ** 2).sum(axis=2).min(axis=0))
        res[name] = (int((mind < 0.55 * min(px, py)).sum()), len(uvs))
    allpred = apply(A, np.vstack([R, digit_uv(num)]))
    extra = int((np.sqrt(((pts[:, None, :] - allpred[None, :, :]) ** 2).sum(axis=2).min(axis=1)) > 0.55 * min(px, py)).sum())
    return A, px, py, res, extra

def main():
    print(f"{'photo':10s} {'LEDs lit':>8s} {'ring match':>10s} {'digit match':>11s} {'extras':>6s} {'pitch px/p':>11s} {'pitch mm*':>9s}")
    for f, num, label in PHOTOS:
        pts, (bw, bh) = detect(HERE / f)
        A, px, py, res, extra = fit(pts, num)
        # body is 141 mm across lugs; row-filtered body height is 125 mm (top clips excluded)
        p_mm = (px / (bw / 141.0) + py / (bh / 125.0)) / 2.0
        print(f"{label:10s} {len(pts):8d} {res['ring'][0]:4d}/{res['ring'][1]:<4d} {res['digit'][0]:5d}/{res['digit'][1]:<4d} {extra:6d} {px:5.1f}/{py:5.1f} {p_mm:9.2f}")
    print("\n* pitch_mm = fitted LED pitch / body scale (141 mm lug width, 125 mm body height).")
    print("  Photos are close-up product renders; LEDs protrude forward, so ~2% > nominal 6.4 mm is expected.")
    print("  Expected lit LEDs: ring 64 + digit 44/54/60/51 = 108/118/124/115 (see manual Appendix 3).")

if __name__ == "__main__":
    main()
