#!/usr/bin/env python3
"""Extract pseudo-GT from the Bilibili reference video (RMU 2027 new armor detector).

Source video: /tmp/ref480.m4s  (852x480, 30 fps, 2850 frames, 95 s)
  https://www.bilibili.com/video/BV1sL22zrEkM/  (title: 纯传统99.69%正确率0.75像素误差)
The 480p composite only is publicly downloadable without login; the reference
numbers are therefore quoted in *panel-local* pixel coordinates (see below).

Layout (static, verified over all 2850 frames):
  - left  : clean 1280x720 training video shown at ~568x320  (no overlay) -> unusable for GT
  - right : two local-zoom detection panels, each 222 x 121 px:
        'edge' (01 边缘版 / 纯传统视觉识别):  x=608..829, y=84..204
        'net'  (02 高算力版 / PlateNet) :      x=608..829, y=260..380
    Each panel shows the reference detector's own overlay:
        green quadrilateral (ring outer edge / inner-frame opening corners),
        yellow TL marker dot, white TR/BR/BL marker dots,
        and under the panel a text label: 红/蓝 + 数字 + optional "× 2" or "未检出".
  - bottom: lens / distance / view, platform, legend (● 左上角 ○ 其余三角点).

This script:
  1. parses the per-panel text label for every frame (glyph segmentation + templates)
  2. locates the yellow TL marker + 3 white corner dots and reconstructs the
     green quadrilateral corners (TL,TR,BR,BL), validated by green edge evidence
     and red/blue LED evidence inside the quad
  3. samples a balanced set of confident frames (all 红/蓝 x 1/3/4/7, single & x2,
     all 3 distance scenes, both panels), saves panel crops (raw + overlay-inpainted),
     and writes ref_gt.json + ref_gt_vis.jpg
  4. reports corner-vs-green-line agreement as evidence for corner semantics

Usage:  python3 extract_ref_gt.py [--video /tmp/ref480.m4s] [--out-dir .]
"""
import argparse
import itertools
import json
import math
import os
import sys

import cv2
import numpy as np

# ----------------------------------------------------------------------------
# Static layout of the reference video
# ----------------------------------------------------------------------------
PANELS = {  # name -> (x0, y0, x1, y1) in the 852x480 frame
    "edge": (608, 84, 830, 205),
    "net": (608, 260, 830, 381),
}
LABEL_CROP = {  # label glyph row per panel (x0, y0, x1, y1)
    "edge": (770, 210, 834, 224),
    "net": (770, 386, 834, 400),
}
# scene segments: (first_frame, last_frame_inclusive, lens_mm, distance_m, view)
SCENES = [
    (0, 749, 15, 5, "平视"),
    (750, 1349, 24, 2, "俯视"),
    (1350, 2850, 24, 3, "平视"),
]
# labels verified by eye at these times; used as glyph templates
# key: ('s'|'x', digit) -> list of (time_s, panel)
TEMPLATE_FRAMES = {
    ("s", "1"): [(45, "edge"), (0, "edge")],
    ("s", "3"): [(75, "edge"), (75, "net"), (3, "edge"), (3, "net"),
                 (56.67, "edge"), (56.23, "edge")],
    ("s", "4"): [(30, "edge"), (60, "edge")],
    ("s", "7"): [(20, "edge"), (90, "edge"), (90, "net"), (10, "edge"), (10, "net")],
    ("x", "1"): [(45, "net")],
    ("x", "3"): [(28, "net"), (3.2, "net"), (27.8, "net"), (27.83, "net"),
                 (56.23, "net"), (57.13, "net"), (55.73, "net"), (3.13, "net")],
    ("x", "4"): [(60, "net")],
    ("x", "7"): [(90, "net"), (44, "net"), (10, "net")],
}


def scene_of(frame):
    for a, b, lens, dist, view in SCENES:
        if a <= frame <= b:
            return {"lens_mm": lens, "dist_m": dist, "view": view}
    return None


# ----------------------------------------------------------------------------
# Label parsing (text under each panel)
# ----------------------------------------------------------------------------
def _ink(crop):
    return (np.abs(crop.astype(int) - 246).max(axis=2) > 45)


def _glyph_comps(crop):
    ink = _ink(crop)
    n, lab, st, cent = cv2.connectedComponentsWithStats(ink.astype(np.uint8), 8)
    comps = []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if a >= 4 and h >= 4 and w <= 14 and h <= 14:
            comps.append((int(x), int(y), int(w), int(h), int(a)))
    comps.sort(key=lambda c: c[0])
    return comps, ink


def _glyph_patch(crop, comp, pad=1, size=(8, 10)):
    """Normalised glyph ink patch (relative to label crop)."""
    x, y, w, h, a = comp
    sub = crop[max(0, y - pad):y + h + pad, max(0, x - pad):x + w + pad]
    ink = _ink(sub).astype(np.float32)
    return cv2.resize(ink, size, interpolation=cv2.INTER_AREA)


def _team_of(crop, comp):
    x, y, w, h, a = comp
    reg = crop[y:y + h, x:x + w]
    hsv = cv2.cvtColor(reg, cv2.COLOR_BGR2HSV)
    m = hsv[:, :, 1] > 80
    if m.sum() < 5:
        return "?"
    b, g, r = [float(reg[:, :, i][m].mean()) for i in range(3)]
    if r > b + 10:
        return "red"
    if b > r + 10:
        return "blue"
    return "?"


class LabelModel:
    """Classify per-panel labels: red/blue + digit(1,3,4,7) + count(1 or 2) or 未检出."""

    def __init__(self, video_path):
        self.cap = cv2.VideoCapture(video_path)
        self.n = int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT))
        self.frames = {}      # frame -> {'edge': crop, 'net': crop}
        self._load_crops()
        self.T = self._build_templates()
        self.labels = {p: self._classify(p) for p in PANELS}

    def _get(self, fi):
        self.cap.set(cv2.CAP_PROP_POS_FRAMES, fi)
        ok, im = self.cap.read()
        if not ok:
            raise RuntimeError("cannot read frame %d" % fi)
        return im

    def _load_crops(self):
        for fi in range(self.n):
            ok, im = self.cap.read()
            if not ok:
                break
            self.frames[fi] = {
                p: im[y0:y1, x0:x1].copy() for p, (x0, y0, x1, y1) in LABEL_CROP.items()
            }

    def _build_templates(self):
        T = {}
        for (pos, dig), fl in TEMPLATE_FRAMES.items():
            pats = []
            for t, pnm in fl:
                fi = int(round(t * 30))
                crop = self.frames[fi][pnm]
                comps, _ = _glyph_comps(crop)
                pats.append(_glyph_patch(crop, comps[1]))
            T.setdefault(pos, {})[dig] = pats
        return T

    def _classify(self, pnm):
        out = {}
        for fi, crops in self.frames.items():
            crop = crops[pnm]
            comps, ink = _glyph_comps(crop)
            # glyph layout: single  '红/蓝 N 号'   x = 29,42,50 (rel. to crop x0=770)
            #               x2      '红/蓝 N 号 × 2' x = 8,21,29,44,53
            if len(comps) == 0:
                # 未检出: three wide grey glyphs starting around x~36
                xs = np.where(ink[:, 30:].any(axis=0))[0]
                if len(xs) > 8:
                    out[fi] = {"tag": "none", "text": "未检出", "team": "?", "digit": "?",
                               "count": 0}
                else:
                    out[fi] = {"tag": "blank", "text": "", "team": "?", "digit": "?",
                               "count": 0}
                continue
            c0 = comps[0][0]  # relative to label crop x0=770: single=29, x2=8
            if len(comps) == 3 and abs(c0 - 29) <= 2:
                pos, count = "s", 1
            elif len(comps) == 5 and abs(c0 - 8) <= 2:
                pos, count = "x", 2
            else:
                out[fi] = {"tag": "trans", "text": "?", "team": "?", "digit": "?",
                           "count": 0}
                continue
            g = _glyph_patch(crop, comps[1])
            sc = {dig: min(float(np.abs(g - t).mean()) for t in ts)
                  for dig, ts in self.T[pos].items()}
            order = sorted(sc.items(), key=lambda kv: kv[1])
            team = _team_of(crop, comps[0])
            digit = order[0][0]
            out[fi] = {
                "tag": "ok", "team": team, "digit": digit, "count": count,
                "text": ("红" if team == "red" else "蓝" if team == "blue" else "?")
                        + digit + "号" + ("×2" if count == 2 else ""),
                "margin": float(order[1][1] - order[0][1]),
            }
        return out


# ----------------------------------------------------------------------------
# Overlay marker / corner extraction
# ----------------------------------------------------------------------------
def feature_maps(c):
    b, g, r = [c[:, :, i].astype(float) for i in range(3)]
    mn = np.minimum(np.minimum(b, g), r)
    mx = np.maximum(np.maximum(b, g), r)
    wht = (mn > 178) & ((mx - mn) < 60)
    led = ((r - np.maximum(g, b) > 42) & (r > 110)) | ((b - np.maximum(g, r) > 42) & (b > 100))
    gex = g - (r + b) / 2.0
    marker = (r >= 160) & (g >= 140) & (b <= 0.80 * np.maximum(r, g) + 8) & (g >= 0.55 * r) & (b <= 200)
    score = np.minimum(r, g) - 0.5 * b
    return {"wht": wht, "led": led, "gex": gex, "marker": marker, "score": score}


def _dot_blobs(mask, minarea=5, maxarea=40, maxwh=7):
    n, la, st, cent = cv2.connectedComponentsWithStats(mask.astype(np.uint8), 8)
    out = []
    for j in range(1, n):
        x, y, w, h, a = st[j]
        if minarea <= a <= maxarea and w <= maxwh and h <= maxwh:
            ys, xs = np.where(la == j)
            out.append({"x": float(cent[j][0]), "y": float(cent[j][1]), "area": int(a),
                        "bbox": (int(x), int(y), int(w), int(h)), "ys": ys, "xs": xs})
    return out


def white_dots(c, F):
    H, W = c.shape[:2]
    out = []
    for wb in _dot_blobs(F["wht"]):
        xi, yi = int(round(wb["x"])), int(round(wb["y"]))
        if xi < 4 or yi < 4 or xi >= W - 4 or yi >= H - 4:
            continue
        v = c[yi - 4:yi + 5, xi - 4:xi + 5].astype(float).min(axis=2)
        wb["contrast"] = float(v.max() - np.median(v))
        if wb["contrast"] < 150:
            continue
        ys, xs = wb["ys"], wb["xs"]
        ww = np.clip(c[ys, xs].min(axis=1).astype(float), 0, None)
        if ww.sum() > 0:
            wb["x"] = float((xs * ww).sum() / ww.sum())
            wb["y"] = float((ys * ww).sum() / ww.sum())
        out.append(wb)
    return out


def tl_marker(c, F, x0, y0, R=6.5):
    H, W = c.shape[:2]
    xi0, yi0 = int(round(x0)), int(round(y0))
    xa = max(0, xi0 - int(R) - 2); xb = min(W, xi0 + int(R) + 3)
    ya = max(0, yi0 - int(R) - 2); yb = min(H, yi0 + int(R) + 3)
    if xb - xa < 3 or yb - ya < 3:
        return None
    sub = F["marker"][ya:yb, xa:xb]
    sc = F["score"][ya:yb, xa:xb]
    ys, xs = np.where(sub)
    if len(xs) == 0:
        return None
    d = np.hypot(xs + xa - x0, ys + ya - y0)
    keep = d <= R
    if not keep.any():
        return None
    xs, ys = xs[keep], ys[keep]
    ww = np.clip(sc[ys, xs] - 80, 0, None)
    if ww.sum() <= 0:
        return None
    cx = float((xs * ww).sum() / ww.sum()) + xa
    cy = float((ys * ww).sum() / ww.sum()) + ya
    return {"x": cx, "y": cy, "n": int(keep.sum()), "strength": float(ww.sum() / max(1, ww.size))}


def _edge_score(gex, p0, p1, n=22):
    L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    if L < 8:
        return 0.0, 0.0
    h, w = gex.shape
    vals = []
    for k in range(n):
        t = 0.12 + 0.76 * k / (n - 1)
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        xi, yi = int(round(x)), int(round(y))
        if xi < 1 or yi < 1 or xi >= w - 1 or yi >= h - 1:
            vals.append(-99)
            continue
        vals.append(float(gex[yi - 1:yi + 2, xi - 1:xi + 2].max()))
    vals = np.array(vals)
    return float(vals.mean()), float((vals > 12).mean())


def quad_eval(c, F, TL, TR, BR, BL):
    pts = [TL, TR, BR, BL]
    crosses = []
    for i in range(4):
        p0, p1, p2 = pts[i], pts[(i + 1) % 4], pts[(i + 2) % 4]
        crosses.append((p1[0] - p0[0]) * (p2[1] - p1[1]) - (p1[1] - p0[1]) * (p2[0] - p1[0]))
    if min(crosses) <= 0:
        return None
    wtop = math.hypot(TR[0] - TL[0], TR[1] - TL[1])
    wbot = math.hypot(BR[0] - BL[0], BR[1] - BL[1])
    hleft = math.hypot(BL[0] - TL[0], BL[1] - TL[1])
    hright = math.hypot(BR[0] - TR[0], BR[1] - TR[1])
    w_avg, h_avg = (wtop + wbot) / 2, (hleft + hright) / 2
    if not (14 <= w_avg <= 120 and 12 <= h_avg <= 115 and 0.42 <= w_avg / h_avg <= 2.6):
        return None
    angs = [math.atan2(p[1] - TL[1], p[0] - TL[0]) for p in (TR, BR, BL)]
    if not (-0.7 <= angs[0] <= 1.0 and 0.2 <= angs[1] <= 2.15 and 0.9 <= angs[2] <= 2.85):
        return None
    if not (angs[2] - angs[1] >= 0.08 and angs[1] - angs[0] >= 0.08):
        return None
    gs = [_edge_score(F["gex"], pts[i], pts[(i + 1) % 4]) for i in range(4)]
    gmean = float(np.mean([s[0] for s in gs]))
    gfrac = float(np.mean([s[1] for s in gs]))
    poly = np.array(pts, np.float32)
    ctr = poly.mean(axis=0)
    inner = (poly - ctr) * 0.72 + ctr
    m = np.zeros(F["led"].shape, np.uint8)
    cv2.fillPoly(m, [inner.astype(np.int32)], 1)
    npx = max(1, int(m.sum()))
    ledfrac = float((F["led"] & (m > 0)).sum()) / npx
    return {"gmean": gmean, "gfrac": gfrac, "ledfrac": ledfrac,
            "w_avg": w_avg, "h_avg": h_avg, "ratio": w_avg / h_avg, "angs": angs}


def find_quads(c, n_expected=None):
    """Locate quads: 3 white dots -> parallelogram TL estimate -> yellow TL marker,
    then validate with green edge evidence and LED interior evidence."""
    F = feature_maps(c)
    H, W = c.shape[:2]
    Wd = white_dots(c, F)
    cands = []
    n = len(Wd)
    for i in range(n):
        TR = Wd[i]
        for j in range(n):
            if j == i:
                continue
            BR = Wd[j]
            dx, dy = BR["x"] - TR["x"], BR["y"] - TR["y"]
            d = math.hypot(dx, dy)
            if not (22 <= d <= 115):
                continue
            if not (0.95 <= math.atan2(dy, dx) <= 2.1):
                continue
            for k in range(n):
                if k in (i, j):
                    continue
                BL = Wd[k]
                dx2, dy2 = BR["x"] - BL["x"], BR["y"] - BL["y"]
                d2 = math.hypot(dx2, dy2)
                if not (18 <= d2 <= 115):
                    continue
                if not (-0.6 <= math.atan2(dy2, dx2) <= 0.65):
                    continue
                TLest = (TR["x"] + BL["x"] - BR["x"], TR["y"] + BL["y"] - BR["y"])
                if not (-3 <= TLest[0] <= W + 2 and -3 <= TLest[1] <= H + 2):
                    continue
                pts = [TLest, (TR["x"], TR["y"]), (BR["x"], BR["y"]), (BL["x"], BL["y"])]
                ok = True
                for q in range(4):
                    p0, p1, p2 = pts[q], pts[(q + 1) % 4], pts[(q + 2) % 4]
                    if (p1[0] - p0[0]) * (p2[1] - p1[1]) - (p1[1] - p0[1]) * (p2[0] - p1[0]) <= 0:
                        ok = False
                        break
                if not ok:
                    continue
                wtop = math.hypot(pts[1][0] - pts[0][0], pts[1][1] - pts[0][1])
                wbot = math.hypot(pts[2][0] - pts[3][0], pts[2][1] - pts[3][1])
                hleft = math.hypot(pts[3][0] - pts[0][0], pts[3][1] - pts[0][1])
                hright = math.hypot(pts[2][0] - pts[1][0], pts[2][1] - pts[1][1])
                w_avg, h_avg = (wtop + wbot) / 2, (hleft + hright) / 2
                if not (14 <= w_avg <= 120 and 12 <= h_avg <= 115 and 0.42 <= w_avg / h_avg <= 2.6):
                    continue
                tm = tl_marker(c, F, TLest[0], TLest[1], R=6.5)
                if tm is None:
                    continue
                TL = (tm["x"], tm["y"])
                qs = quad_eval(c, F, TL, pts[1], pts[2], pts[3])
                if qs is None:
                    continue
                qs["score"] = (2.2 * qs["gmean"] + 1.5 * (qs["gfrac"] * 100)
                               + 1.0 * (qs["ledfrac"] * 100)
                               + 0.08 * (TR["contrast"] + BR["contrast"] + BL["contrast"])
                               + 1.2 * tm["strength"])
                qs["pts"] = [TL, pts[1], pts[2], pts[3]]
                qs["tl_marker"] = tm
                qs["white_contrast"] = [TR["contrast"], BR["contrast"], BL["contrast"]]
                qs["tl_est_err"] = math.hypot(TL[0] - TLest[0], TL[1] - TLest[1])
                qs["white_idx"] = (i, j, k)
                qs["white_dots"] = [(TR["x"], TR["y"]), (BR["x"], BR["y"]), (BL["x"], BL["y"])]
                cands.append(qs)
    cands.sort(key=lambda z: -z["score"])
    sel, used = [], set()
    for q in cands:
        if any(idx in used for idx in q["white_idx"]):
            continue
        sel.append(q)
        used.update(q["white_idx"])
        if n_expected is not None and len(sel) >= n_expected:
            break
    return sel, cands, {"n_white": len(Wd)}


# ----------------------------------------------------------------------------
# Overlay removal (inpainting)
# ----------------------------------------------------------------------------
def overlay_mask(c, quads):
    """Mask of the reference overlay: green quad lines + yellow/white dots."""
    F = feature_maps(c)
    H, W = c.shape[:2]
    mask = np.zeros((H, W), np.uint8)
    # dots (yellow TL + white TR/BR/BL)
    for q in quads:
        for p in q["pts"]:
            cv2.circle(mask, (int(round(p[0])), int(round(p[1]))), 3, 255, -1)
    # green/greenish line pixels near each quad boundary
    for q in quads:
        pts = q["pts"]
        for e in range(4):
            p0, p1 = pts[e], pts[(e + 1) % 4]
            n = int(max(8, math.hypot(p1[0] - p0[0], p1[1] - p0[1]) * 1.5))
            for k in range(n + 1):
                t = k / n
                x = p0[0] + (p1[0] - p0[0]) * t
                y = p0[1] + (p1[1] - p0[1]) * t
                xi, yi = int(round(x)), int(round(y))
                xa, xb = max(0, xi - 2), min(W, xi + 3)
                ya, yb = max(0, yi - 2), min(H, yi + 3)
                if xa >= xb or ya >= yb:
                    continue
                sub_gex = F["gex"][ya:yb, xa:xb]
                sub_led = F["led"][ya:yb, xa:xb]
                # green excess beats the local plate: mark those pixels
                if sub_gex.max() > 8:
                    m = (sub_gex > 8) & (~sub_led)
                    mask[ya:yb, xa:xb][m] = 255
                # always keep a thin 1px band along the quad outline (antialias)
                if 0 <= yi < H and 0 <= xi < W:
                    mask[yi, xi] = 255
    mask = cv2.dilate(mask, np.ones((3, 3), np.uint8), iterations=1)
    return mask


def inpaint_overlay(c, quads):
    mask = overlay_mask(c, quads)
    clean = cv2.inpaint(c, mask, 3, cv2.INPAINT_TELEA)
    frac = float((mask > 0).mean())
    return clean, frac


# ----------------------------------------------------------------------------
# Sampling & output
# ----------------------------------------------------------------------------
def stable_labels(labels, fi, panel, half=7):
    base = labels[panel].get(fi)
    if base is None or base["tag"] != "ok":
        return False
    for j in range(fi - half, fi + half + 1):
        r = labels[panel].get(j)
        if r is None or r["tag"] != "ok":
            return False
        if (r["team"], r["digit"], r["count"]) != (base["team"], base["digit"], base["count"]):
            return False
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", default="/tmp/ref480.m4s")
    ap.add_argument("--out-dir", default=os.path.dirname(os.path.abspath(__file__)))
    ap.add_argument("--max-samples", type=int, default=260)
    args = ap.parse_args()
    out_dir = args.out_dir
    samples_dir = os.path.join(out_dir, "ref_samples")
    os.makedirs(samples_dir, exist_ok=True)

    print("[1/4] parsing labels ...")
    LM = LabelModel(args.video)
    N = LM.n
    labels = LM.labels
    cap = cv2.VideoCapture(args.video)

    print("[2/4] extracting quads from all frames ...")
    det = {p: {} for p in PANELS}   # panel -> frame -> {...}
    for fi in range(N):
        ok, im = cap.read()
        if not ok:
            break
        for pnm, (x0, y0, x1, y1) in PANELS.items():
            c = im[y0:y1, x0:x1]
            lb = labels[pnm][fi]
            sel, cands, info = find_quads(c, n_expected=lb["count"] if lb["tag"] == "ok" else None)
            det[pnm][fi] = {"quads": sel, "n_white": info["n_white"]}

    print("[3/4] selecting samples ...")
    # gather eligible frames per (panel, team, digit, count, scene)
    # singles: strict label stability (+-7 frames) to skip label transitions;
    # x2: labels alternate x1/x2 while the robot rotates, so a short +-2 window
    # is used, and quads must not be clipped by the panel border.
    groups = {}
    groups_x2_clipped = {}
    for pnm in PANELS:
        for fi in range(N):
            lb = labels[pnm][fi]
            if lb["tag"] != "ok":
                continue
            count = lb["count"]
            if not stable_labels(labels, fi, pnm, half=7 if count == 1 else 2):
                continue
            sc = scene_of(fi)
            quads = det[pnm][fi]["quads"]
            if len(quads) != count:
                continue
            good = all(q["score"] > 110 and q["gfrac"] >= 0.15 for q in quads)
            if not good:
                continue
            key = (pnm, lb["team"], lb["digit"], count, sc["dist_m"])
            if count == 2:
                clipped = any(px <= 1.5 or py <= 1.5 or px >= 220.5 or py >= 119.5
                              for q in quads for px, py in q["pts"])
                (groups_x2_clipped if clipped else groups).setdefault(key, []).append(fi)
            else:
                groups.setdefault(key, []).append(fi)
    # allow clipped x2 frames only for groups that have no unclipped frames
    for key, frames in groups_x2_clipped.items():
        if key not in groups:
            groups[key] = frames

    # choose frames evenly inside runs, limited per group
    def pick_even(frames, k):
        frames = sorted(frames)
        if len(frames) <= k:
            return frames
        # split into contiguous runs, then pick evenly
        runs = []
        for f in frames:
            if runs and f - runs[-1][-1] <= 2:
                runs[-1].append(f)
            else:
                runs.append([f])
        # distribute picks over runs proportional to length (min 1 per run if possible)
        picks = []
        runs.sort(key=len, reverse=True)
        idx = 0
        while len(picks) < k and runs:
            r = runs[idx % len(runs)]
            cand = [f for f in r if f not in picks]
            if cand:
                picks.append(cand[(len(picks) // len(runs)) % len(cand)])
            idx += 1
            if idx > 4 * len(runs) + 4:
                break
        return sorted(picks)[:k]

    # quotas: singles need more (8 combos), x2 fewer; 2 panels; 3 scenes
    plan = []
    for key, frames in sorted(groups.items()):
        pnm, team, digit, count, dist = key
        if count == 1:
            k = 5 if dist == 3 else 3
        else:
            k = 4 if dist == 3 else 2
        picked = pick_even(frames, k)
        plan += [(key, f) for f in picked]

    # balance to budget: allow more at 3m 3m; then trim if over
    plan.sort(key=lambda z: (z[0][3], z[0][4], z[0][0], z[0][1], z[0][2], z[1]))
    if len(plan) > args.max_samples:
        # keep coverage: cap x2 first then singles
        singles = [z for z in plan if z[0][3] == 1]
        x2 = [z for z in plan if z[0][3] == 2]
        allow_x2 = min(len(x2), max(0, args.max_samples - len(singles)))
        if len(singles) > args.max_samples - allow_x2:
            step = len(singles) / float(args.max_samples - allow_x2)
            singles = [singles[int(i * step)] for i in range(args.max_samples - allow_x2)]
        plan = singles + x2[:allow_x2]
    # the writer reads the video sequentially, so order samples by frame
    plan.sort(key=lambda z: z[1])

    print("      eligible groups:", len(groups), " planned samples:", len(plan))

    print("[4/4] saving crops, inpainted crops, json, visual sheet ...")
    cap = cv2.VideoCapture(args.video)
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
    samples = []
    vis_cells = []
    stats_overlay = []
    for si, (key, fi) in enumerate(plan):
        pnm, team, digit, count, dist = key
        while True:
            ok, im = cap.read()
            if not ok:
                raise RuntimeError("video ended early")
            if cap.get(cv2.CAP_PROP_POS_FRAMES) - 1 >= fi:
                break
        lb = labels[pnm][fi]
        x0, y0, x1, y1 = PANELS[pnm]
        c = im[y0:y1, x0:x1]
        quads = det[pnm][fi]["quads"]
        clean, overlay_frac = inpaint_overlay(c, quads)
        stats_overlay.append(overlay_frac)
        sid = "s%04d" % (si + 1)
        raw_name = "%s_%s_raw.jpg" % (sid, pnm)
        inp_name = "%s_%s_inpaint.jpg" % (sid, pnm)
        cv2.imwrite(os.path.join(samples_dir, raw_name), c,
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
        cv2.imwrite(os.path.join(samples_dir, inp_name), clean,
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
        sc = scene_of(fi)
        clipped = False
        q_out = []
        for q in quads:
            pts = [[round(float(p[0]), 2), round(float(p[1]), 2)] for p in q["pts"]]
            for (px, py) in pts:
                if px <= 1.5 or py <= 1.5 or px >= x1 - x0 - 1.5 or py >= y1 - y0 - 1.5:
                    clipped = True
            q_out.append({
                "corners": pts,             # TL,TR,BR,BL in panel-local coords
                "corners_global": [[round(px + x0, 2), round(py + y0, 2)] for px, py in pts],
                "tl_marker": [round(q["tl_marker"]["x"], 2), round(q["tl_marker"]["y"], 2)],
                "white_markers": [[round(p[0], 2), round(p[1], 2)] for p in q["white_dots"]],
                "size_px": [round(q["w_avg"], 1), round(q["h_avg"], 1)],
                "score": round(q["score"], 1),
                "green_frac": round(q["gfrac"], 2),
                "led_frac": round(q["ledfrac"], 2),
                "tl_est_err_px": round(q["tl_est_err"], 2),
            })
        samp = {
            "id": sid,
            "frame": fi,
            "t_s": round(fi / 30.0, 2),
            "scene": sc,
            "panel": pnm,
            "label": {"team": team, "number": digit, "count": count,
                      "text": lb["text"]},
            "panel_crop_box": [x0, y0, x1, y1],
            "panel_size": [x1 - x0, y1 - y0],
            "quads": q_out,
            "n_quads": len(q_out),
            "clipped": clipped,
            "overlay_inpaint_px_frac": round(overlay_frac, 4),
            "image_raw": "ref_samples/" + raw_name,
            "image_inpaint": "ref_samples/" + inp_name,
        }
        samples.append(samp)

        # visual cell for the inspection sheet (GT overlay drawn in magenta/red/blue)
        cell = cv2.resize(c, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
        for qi, q in enumerate(quads):
            pts = np.array(q["pts"]) * 3
            cv2.polylines(cell, [pts.astype(np.int32)], True, (255, 0, 255), 1)
            for pi, p in enumerate(pts):
                cv2.drawMarker(cell, (int(round(p[0])), int(round(p[1]))),
                               (0, 0, 255) if pi == 0 else (255, 0, 0),
                               cv2.MARKER_CROSS, 7, 1)
        cv2.putText(cell, "%s f%d t=%.1fs %s %s" % (sid, fi, fi / 30.0, pnm,
                                                    lb["text"] + (" ×%d" % len(quads) if len(quads) > 1 else "")),
                    (2, 11), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 0, 255), 1)
        cv2.putText(cell, "%dmm 约%dm %s" % (sc["lens_mm"], sc["dist_m"], sc["view"]),
                    (2, cell.shape[0] - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 0, 255), 1)
        vis_cells.append(cell)

    # inspection sheet: 3x9 grid; ensure every (panel, label, quad-count) group is
    # represented, then fill evenly by sample index.
    cells = 27
    chosen = []
    seen = set()
    n_samples = len(samples)
    for i, s in enumerate(samples):
        key = (s["panel"], s["label"]["team"], s["label"]["number"], s["n_quads"])
        if key not in seen:
            seen.add(key)
            chosen.append(i)
        if len(chosen) >= cells:
            break
    if len(chosen) < cells:
        for i in range(n_samples):
            if i not in chosen:
                chosen.append(i)
            if len(chosen) >= cells:
                break
    chosen = sorted(chosen[:cells], key=lambda i: (samples[i]["scene"]["dist_m"],
                                                   samples[i]["panel"], samples[i]["id"]))
    rows_n, cols_n = 3, 9
    sheet_rows = []
    for r in range(rows_n):
        row_cells = []
        for cc in range(cols_n):
            idx = r * cols_n + cc
            if idx < len(chosen):
                row_cells.append(vis_cells[chosen[idx]])
            else:
                row_cells.append(np.zeros_like(vis_cells[0]))
        sheet_rows.append(np.hstack(row_cells))
    cv2.imwrite(os.path.join(out_dir, "ref_gt_vis.jpg"), np.vstack(sheet_rows),
                [cv2.IMWRITE_JPEG_QUALITY, 88])

    # coverage summary
    cov = {}
    for s in samples:
        k = "%s-%s%s%s" % (s["panel"], s["label"]["team"], s["label"]["number"],
                           "x%d" % s["n_quads"] if s["n_quads"] > 1 else "")
        cov.setdefault(k, {"count": 0, "scenes": set()})
        cov[k]["count"] += 1
        cov[k]["scenes"].add(s["scene"]["dist_m"])
    cov = {k: {"count": v["count"], "dist_m": sorted(v["scenes"])} for k, v in sorted(cov.items())}

    out = {
        "meta": {
            "source_video": args.video,
            "source_url": "https://www.bilibili.com/video/BV1sL22zrEkM/",
            "title": "【RM新装甲板】纯传统99.69%正确率0.75像素误差，已速通",
            "frame_size": [852, 480],
            "fps": 30,
            "n_frames": N,
            "panel_boxes": {k: list(v) for k, v in PANELS.items()},
            "panel_size": [222, 121],
            "scenes": [{"first_frame": a, "last_frame": b, "lens_mm": l,
                        "dist_m": d, "view": v} for a, b, l, d, v in SCENES],
            "coordinate_system": (
                "panel-local pixels: origin = top-left of panel crop "
                "[x0:x1, y0:y1] (PIL-style half-open box in panel_crop_box); "
                "x right, y down; corners ordered TL,TR,BR,BL (clockwise)"),
            "corner_semantics": (
                "ring-outer edge / inner-frame opening corners. Corner coordinates are "
                "the centres of the reference overlay marker dots: TL = yellow dot, "
                "TR/BR/BL = white dots. On big plates the green quad outline passes "
                "through the same points (see RESEARCH.md, corner semantics)."),
            "extraction": (
                "white corner dots -> parallelogram TL estimate -> yellow TL marker "
                "within 6.5 px; validated by green edge evidence and red/blue LED "
                "interior evidence; see extract_ref_gt.py"),
            "accuracy_note": (
                "pseudo-GT from the reference video's own overlay; markers are ~3 px "
                "diameter in 480p panel coords, sub-pixel centroid ~±0.4-0.8 px. "
                "Actual corner error vs hand labels is reported by the author as "
                "~0.75 px (edge) / 0.76 px (PlateNet) in the original 1280x720 frame; "
                "the 480p composite is a downscale of the 1920x1080 layout."),
            "overlay_note": (
                "raw crops still contain the reference overlay (green quad, yellow/white "
                "dots, ~%.1f%% of panel pixels). *_inpaint.jpg have the overlay masked "
                "and Telea-inpainted; corners/ring under the overlay are approximate in "
                "the inpainted version." % (100.0 * float(np.mean(stats_overlay)))),
            "edge_vs_net_note": (
                "panel 'edge' is the traditional-vision reference method, panel 'net' "
                "is PlateNet (CNN). They are independent outputs on the same frame; "
                "'edge' misses oblique/side plates more often (label without ×2 while "
                "'net' shows ×2)."),
            "n_samples": len(samples),
            "coverage": cov,
        },
        "samples": samples,
    }
    with open(os.path.join(out_dir, "ref_gt.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print("      saved %d samples, coverage groups %d" % (len(samples), len(cov)))
    print("      mean overlay-inpaint fraction: %.3f" % float(np.mean(stats_overlay)))
    print("      done ->", os.path.join(out_dir, "ref_gt.json"))


if __name__ == "__main__":
    main()
