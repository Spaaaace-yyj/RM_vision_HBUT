#!/usr/bin/env python3
"""Traditional-CV detector for RoboMaster 2027 LED-matrix ("new") armor plates.

Pure OpenCV + NumPy (no deep learning, no pretrained models, no scipy dependency).
Compatible with OpenCV 4.5.4 (ROS /usr/bin/python3) and OpenCV 5.0 (default python3).

Public API
----------
    Detection      : corners (4x2, TL,TR,BR,BL image px), center, color, number, confidence, ...
    detect(frame_bgr, **kwargs) -> list[Detection]
    NewArmorDetector(**params).detect(frame_bgr)
    NewArmorDetector().detect_debug(frame_bgr) -> (detections, debug_info)

Geometry conventions
--------------------
Output corners are the four corners of the **LED ring outer envelope**
(112.4 x 99.6 mm tangent rectangle, i.e. +-56.2 mm x +-49.8 mm; sim-harness GT
"ring_outer").  The inner bezel opening is 111 x 96 mm; the difference is ~1.3%
width / 3.75% height.  Corner order is clockwise TL, TR, BR, BL with TL the
plate's own top-left corner (digit reads upright when rectified in this order).

Algorithm overview
------------------
1.  Colour LED candidate mask: red = R - max(G,B), blue = B - max(R,G).
2.  Candidate proposal at working resolution (max side 1920): threshold +
    multi-scale morphological closing (joins the 64-LED ring) + connected
    components + convex hull -> rough quad (extreme points) + shape filters.
3.  Native-resolution refinement: for each side sample a response channel along
    the outward normal (0.25 px step), find the outer ring edge at 50% of the
    local LED peak, IRLS (Huber) line fit per side, intersect adjacent lines.
    Iterated.  Bad sides fall back to the rough line; inconsistent quads drop.
4.  Rectify corners -> canonical plate view (2 px/mm over the ring_outer
    rectangle, 225 x 200 px).  For "white-core" LED rendering (simulator bloom)
    the G channel is selected automatically as response channel and the quad is
    re-refined on it; real red/blue LED photos use R / B.
5.  Measure the LED ring band on the four sides in the canonical view: ring
    core centre lines -> physical ring_outer rectangle (scale & offset in
    canonical coordinates).  This undoes the bloom halo bias: the refined quad
    sits on the outer glow (~10-15% larger than the physical ring), whereas the
    reported corners are mapped from the physical ring_outer rectangle.
6.  Reject distractors: ring vs screen contrast, colour dominance, interior
    bright-pixel ratio (solid red bucket ~0.7-1.0 vs plate ~0.3-0.6), ring
    coverage, quad sanity, reprojection error.
7.  Digit recognition: sample the official 12-row LED dot-matrix patterns
    (1/3/4/7) at the ring-derived grid alignment, using a small (scale, dx, dy)
    search around it; point-biserial correlation between pattern bits and
    local LED brightness.  Low confidence -> number "" (corners/colour kept).

No external model or template files are needed; digit geometry is derived from
the official 2027 LED matrix coordinates (pitch 6.4 mm, 12 rows, stroke 3 LEDs).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# Official 2027 new-armor geometry (RM_auto_aim_sim / 2027 rules manual)
# ---------------------------------------------------------------------------
PITCH_MM = 6.4
PLATE_W_MM = 111.0          # inner bezel opening (reference only)
PLATE_H_MM = 96.0
RING_OUTER_HALF_W_MM = 56.2  # LED ring outer envelope: 112.4 x 99.6 mm
RING_OUTER_HALF_H_MM = 49.8
RING_CORE_HALF_W_MM = 54.4   # left/right ring LED column centres: x = +-8.5p
RING_CORE_HALF_H_MM = 48.0   # top/bottom ring LED row centres:  z = +-7.5p
RING_OUTER_W_MM = 2.0 * RING_OUTER_HALF_W_MM
RING_OUTER_H_MM = 2.0 * RING_OUTER_HALF_H_MM

# Canonical rectified view: 2 px/mm over the ring_outer rectangle, 225 x 200 px.
RECT_PX_PER_MM = 2.0
RECT_W = 225
RECT_H = 200
RECT_CX = (RECT_W - 1) / 2.0    # 112.0
RECT_CY = (RECT_H - 1) / 2.0    # 99.5
# NOTE: physical coordinate origin maps to the pixel-grid geometric centre.
# Using (RECT_W-1)/2 / (RECT_H-1)/2 keeps the mapping symmetric pixel-wise;
# the 0.5 px bias is common to all geometry and cancels in the homography.

# Digit dot-matrices, read from the 2027 rules manual appendix 3 (12 rows,
# stroke width 3 LEDs, pitch 6.4 mm).  Column 0 offset is relative to the
# matrix centre in pitch units.
DIGIT_PATTERNS: Dict[int, List[str]] = {
    1: ["...###", "..####", ".#####", "######", "##.###", "...###",
        "...###", "...###", "...###", "...###", "...###", "...###"],
    3: [".######.", "########", "##....##", "......##", "......##", "..#####.",
        "..#####.", "......##", "......##", "##....##", "########", ".######."],
    4: [".......##.", "......###.", ".....####.", "....#####.", "...##.###.",
        "..##..###.", ".##...###.", "##....###.", "##########", "##########",
        "......###.", "......###."],
    7: ["########", "########", "########", ".....###", ".....###", ".....###",
        ".....###", ".....###", ".....###", ".....###", ".....###", ".....###"],
}
DIGIT_COL_OFFSET: Dict[int, float] = {1: -3.5, 3: -3.5, 4: -4.5, 7: -3.5}
DIGIT_IDS = (1, 3, 4, 7)


def _pattern_cells(digit: int):
    rows = DIGIT_PATTERNS[digit]
    off = DIGIT_COL_OFFSET[digit]
    cells = []
    for r, row in enumerate(rows):
        for c, ch in enumerate(row):
            cells.append((r, c, ch == "#", (c + off) * PITCH_MM, (5.5 - r) * PITCH_MM))
    return cells


_DIGIT_CELLS = {d: _pattern_cells(d) for d in DIGIT_IDS}
_DIGIT_ON = {d: np.array([c[2] for c in _DIGIT_CELLS[d]], dtype=np.float32) for d in DIGIT_IDS}
_DIGIT_XM = {d: np.array([c[3] for c in _DIGIT_CELLS[d]], dtype=np.float32) for d in DIGIT_IDS}
_DIGIT_ZM = {d: np.array([c[4] for c in _DIGIT_CELLS[d]], dtype=np.float32) for d in DIGIT_IDS}


# ---------------------------------------------------------------------------
# Tunable parameters (all thresholds in 8-bit channel units unless noted)
# ---------------------------------------------------------------------------
DEFAULT_PARAMS: Dict[str, Any] = {
    # --- working resolution for candidate proposal ---
    "work_max_dim": 1920,
    # --- LED mask thresholds ---
    "red_diff_thr": 48.0,       # R - max(G,B) > thr
    "red_r_thr": 105.0,         # R > thr
    "blue_diff_thr": 40.0,      # B - max(R,G) > thr
    "blue_b_thr": 95.0,         # B > thr
    # --- candidate proposal ---
    "close_kernels": (3, 7, 13),
    # loose mask + larger closing used as fallback for dim / native-LED renders
    "red_diff_thr_loose": 14.0,
    "red_r_thr_loose": 25.0,
    "blue_diff_thr_loose": 12.0,
    "blue_b_thr_loose": 20.0,
    "close_kernels_loose": (3, 5, 9, 15, 21),

    "min_side_px": 9.0,         # at working resolution
    "min_area_px": 90.0,        # at working resolution
    "max_area_frac": 0.20,      # of frame area
    "aspect_min": 0.20,         # rough quad mean width / height
    "aspect_max": 1.75,
    "max_candidates_per_color": 10,
    # --- edge refinement ---
    "edge_samples": 72,
    "edge_t_lo": 0.14,
    "edge_t_hi": 0.86,
    "edge_search_in_frac": 0.28,   # inward search (fraction of side length)
    "edge_search_out_frac": 0.12,  # outward search
    "edge_search_in_min": 2.5,
    "edge_search_in_max": 26.0,
    "edge_search_out_min": 2.0,
    "edge_search_out_max": 9.0,
    "edge_frac": 0.50,             # threshold fraction between bg and peak
    "edge_min_contrast": 16.0,
    "edge_iters": 3,
    "edge_huber_delta": 0.6,
    # --- quad sanity ---
    "min_side_native": 10.0,
    "max_corner_move_frac": 0.40,
    "max_reproj_rms": 2.0,
    "min_ring_inlier_frac": 0.45,
    "quad_aspect_min": 0.18,
    "quad_aspect_max": 1.75,
    # --- response channel selection / precheck ---
    "precheck_min_contrast": 22.0,   # skip G-refine if neither map shows a ring
    "g_quad_scale_min": 0.84,        # accept G-refined quad if measured content scale ~1
    "g_quad_scale_max": 1.16,
    "min_side_peak_prominence": 6.0,
    # --- ring measurement / rectified validation ---
    "ring_band_half": 5,
    "safe_inset": 14,
    "min_ring_contrast": 28.0,
    "max_center_bright_ratio": 0.86,
    "min_color_ratio": 1.15,
    "no_number_min_contrast": 70.0,   # detections without a digit need a strong ring
    "no_number_min_ring_cov": 0.78,
    "no_number_min_ring_px": 24.0,  # ring-less-digit detections need a full-size ring
    "small_plate_px": 55.0,        # halo size below which ring geometry is unreliable
    "small_plate_corner_scale": 0.92,  # reference-overlay calibration for small plates
    "geometry_scale_min": 0.45,
    "geometry_scale_max": 1.12,
    "ring_peak_search": (2, 44),
    "ring_side_windows": {"top": (0, 46), "bottom": (154, 199), "left": (0, 50), "right": (174, 224)},
    "default_content_scale": 0.88,
    # --- digit classifier ---
    "digit_mask_thr": 0.50,
    "digit_bbox_w_over_h_min": 0.35,
    "digit_bbox_w_over_h_max": 1.20,
    "digit_bbox_center_dx_max": 30.0,
    "digit_bbox_center_dy_max": 24.0,
    "digit_bbox_h_min": 85.0,
    "digit_bbox_h_max": 185.0,
    "digit_mask_dilate": 7,
    "digit_search_s": 5,
    "digit_search_s_half": 0.05,
    "digit_search_dx": 5,
    "digit_search_dx_half": 4.0,
    "digit_search_dy": 5,
    "digit_search_dy_half": 4.0,
    "digit_fallback_s_half": 0.10,
    "digit_fallback_dx_half": 10.0,
    "digit_fallback_dy_half": 8.0,
    "digit_accept_corr": 0.52,
    "digit_accept_margin": 0.10,
    "digit_pool_xy": (5, 7),        # max-pool kernel (x, y): tolerates LED stripes
    # --- scoring / acceptance ---
    "min_confidence": 0.35,
    "nms_iou": 0.25,
    "corner_mode": "ring_outer",    # "ring_outer" (official) | "halo" (raw refined quad)
}


# ---------------------------------------------------------------------------
# Detection result
# ---------------------------------------------------------------------------
@dataclass
class Detection:
    corners: np.ndarray                 # 4x2 float32, TL, TR, BR, BL
    center: Tuple[float, float]
    color: str                          # "red" | "blue"
    number: str                         # "1" | "3" | "4" | "7" | ""
    confidence: float
    color_score: float = 0.0
    number_score: float = 0.0
    scores: Dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "corners": [[float(x), float(y)] for x, y in self.corners],
            "center": [float(self.center[0]), float(self.center[1])],
            "color": self.color,
            "number": self.number,
            "confidence": round(float(self.confidence), 4),
            "color_score": round(float(self.color_score), 4),
            "number_score": round(float(self.number_score), 4),
            "scores": {k: round(float(v), 4) for k, v in self.scores.items()},
        }


# ---------------------------------------------------------------------------
# Numerical helpers
# ---------------------------------------------------------------------------
def _bilinear(img: np.ndarray, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Bilinear sample a 2-D float image at float coordinates (clamped)."""
    h, w = img.shape[:2]
    xs = np.clip(xs, 0.0, w - 1.001)
    ys = np.clip(ys, 0.0, h - 1.001)
    x0 = np.floor(xs).astype(np.int32)
    y0 = np.floor(ys).astype(np.int32)
    fx = (xs - x0).astype(np.float32)
    fy = (ys - y0).astype(np.float32)
    a = img[y0, x0]
    b = img[y0, x0 + 1]
    c = img[y0 + 1, x0]
    d = img[y0 + 1, x0 + 1]
    return (a * (1.0 - fx) + b * fx) * (1.0 - fy) + (c * (1.0 - fx) + d * fx) * fy


def _fit_line_irls(pts: np.ndarray, weights: Optional[np.ndarray] = None,
                   iters: int = 8, delta: float = 0.6):
    """Robust (Huber IRLS) total-least-squares line fit -> (point, unit_dir)."""
    pts = pts.astype(np.float64)
    w = np.ones(len(pts), dtype=np.float64) if weights is None else weights.astype(np.float64).copy()
    w = np.maximum(w, 1e-6)
    mean = pts.mean(axis=0)
    n = np.array([0.0, 1.0])
    for _ in range(iters):
        ws = w / w.sum()
        mean = (pts * ws[:, None]).sum(axis=0)
        d = pts - mean
        cov = (d * ws[:, None]).T @ d
        _evals, evecs = np.linalg.eigh(cov)
        n = evecs[:, 0]
        r = np.abs(d @ n)
        huber = np.where(r <= delta, 1.0, delta / np.maximum(r, 1e-9))
        w = np.maximum(w * huber, 1e-9)
    return mean, np.array([-n[1], n[0]])


def _intersect_lines(p1: np.ndarray, d1: np.ndarray, p2: np.ndarray, d2: np.ndarray) -> Optional[np.ndarray]:
    a = np.array([[d1[0], -d2[0]], [d1[1], -d2[1]]], dtype=np.float64)
    det = a[0, 0] * a[1, 1] - a[0, 1] * a[1, 0]
    if abs(det) < 1e-9:
        return None
    t = np.linalg.solve(a, p2 - p1)
    return p1 + t[0] * d1


def _extreme_quad(points: np.ndarray) -> np.ndarray:
    """Quad from contour/hull points: TL, TR, BR, BL (clockwise)."""
    p = points.reshape(-1, 2).astype(np.float64)
    s = p[:, 0] + p[:, 1]
    d = p[:, 0] - p[:, 1]
    return np.array([p[int(np.argmin(s))], p[int(np.argmax(d))],
                     p[int(np.argmax(s))], p[int(np.argmin(d))]], dtype=np.float64)


def _quad_bbox(q: np.ndarray):
    return float(q[:, 0].min()), float(q[:, 1].min()), float(q[:, 0].max()), float(q[:, 1].max())


def _bbox_iou(a, b) -> float:
    ax0, ay0, ax1, ay1 = a
    bx0, by0, bx1, by1 = b
    ix0, iy0 = max(ax0, bx0), max(ay0, by0)
    ix1, iy1 = min(ax1, bx1), min(ay1, by1)
    inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0)
    ua = (ax1 - ax0) * (ay1 - ay0) + (bx1 - bx0) * (by1 - by0) - inter
    return inter / max(ua, 1e-9)


def _quad_sides(q: np.ndarray):
    lens = [float(np.linalg.norm(q[(i + 1) % 4] - q[i])) for i in range(4)]
    angs = []
    for i in range(4):
        v1 = q[(i - 1) % 4] - q[i]
        v2 = q[(i + 1) % 4] - q[i]
        n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
        if n1 < 1e-6 or n2 < 1e-6:
            angs.append(0.0)
            continue
        c = float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0))
        angs.append(math.degrees(math.acos(c)))
    return lens, angs


def _smooth1d(a: np.ndarray, k: int = 3) -> np.ndarray:
    if a.size < k:
        return a
    ker = np.ones(k, dtype=np.float32) / float(k)
    return np.convolve(a.astype(np.float32), ker, mode="same")


# ---------------------------------------------------------------------------
# Detector
# ---------------------------------------------------------------------------
class NewArmorDetector:
    def __init__(self, **params):
        self.params: Dict[str, Any] = dict(DEFAULT_PARAMS)
        self.params.update(params)
        # canonical rectified border-distance map and centre-55% region
        yy, xx = np.mgrid[0:RECT_H, 0:RECT_W]
        self._yy = yy.astype(np.float32)
        self._xx = xx.astype(np.float32)
        self._dd = np.minimum(np.minimum(xx, RECT_W - 1 - xx), np.minimum(yy, RECT_H - 1 - yy)).astype(np.float32)
        self._cen = (np.abs(xx - RECT_CX) < 0.275 * RECT_W) & (np.abs(yy - RECT_CY) < 0.275 * RECT_H)
        self._dist_vals = np.arange(0, 64, dtype=np.float32)
        self._dd_flat = self._dd.ravel()
        self._pool_kernel = None

    # -- params helpers -----------------------------------------------------
    def _pool(self):
        kx, ky = self.params["digit_pool_xy"]
        if self._pool_kernel is None or self._pool_kernel[0] != (kx, ky):
            self._pool_kernel = ((kx, ky), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(kx), int(ky))))
        return self._pool_kernel[1]

    def get_params(self) -> Dict[str, Any]:
        return dict(self.params)

    # -- colour maps --------------------------------------------------------
    @staticmethod
    def _channel_maps(frame_bgr: np.ndarray):
        """Return float32 R, G, B and colour-difference maps."""
        b = frame_bgr[:, :, 0].astype(np.float32)
        g = frame_bgr[:, :, 1].astype(np.float32)
        r = frame_bgr[:, :, 2].astype(np.float32)
        red_diff = r - np.maximum(g, b)
        blue_diff = b - np.maximum(r, g)
        return r, g, b, red_diff, blue_diff

    # =======================================================================
    # 1. Candidate proposal (working resolution)
    # =======================================================================
    def _propose_color(self, masks: Dict[str, np.ndarray], color: str, scale: float,
                       close_kernels: Optional[Sequence[int]] = None):
        pr = self.params
        mask = masks[color]
        h, w = mask.shape
        frame_area = float(h * w)
        raw = []
        min_side = float(pr["min_side_px"])
        min_area = float(pr["min_area_px"])
        max_area = float(pr["max_area_frac"]) * frame_area
        kernels = pr["close_kernels"] if close_kernels is None else close_kernels
        for k in kernels:
            if k <= 1:
                mc = mask
            else:
                ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(k), int(k)))
                mc = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, ker)
            n, labels, stats, _ = cv2.connectedComponentsWithStats(mc, 8)
            for i in range(1, n):
                x, y, bw, bh, area = [int(v) for v in stats[i]]
                if bw < min_side or bh < min_side:
                    continue
                if area < min_area or area > max_area:
                    continue
                ar = bw / max(bh, 1)
                if ar < pr["aspect_min"] or ar > pr["aspect_max"]:
                    continue
                comp = (labels[y:y + bh, x:x + bw] == i).astype(np.uint8)
                cnts = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
                cnts = cnts[0] if len(cnts) == 2 else cnts[1]
                if not cnts:
                    continue
                cnt = max(cnts, key=cv2.contourArea)
                if cv2.contourArea(cnt) < 0.35 * area:
                    continue
                hull = cv2.convexHull(cnt).reshape(-1, 2).astype(np.float64) + np.array([x, y], dtype=np.float64)
                quad = _extreme_quad(hull)
                # extreme-point quad is exact for clean rectangles/parallelograms; if
                # opposite sides or corner angles are inconsistent (one ring corner
                # missing/dim), fall back to the min-area rotated rectangle.
                elens, eangs = _quad_sides(quad)
                r1 = max(elens[0], elens[2]) / max(min(elens[0], elens[2]), 1e-6)
                r2 = max(elens[1], elens[3]) / max(min(elens[1], elens[3]), 1e-6)
                if r1 > 1.45 or r2 > 1.45 or min(eangs) < 56.0 or max(eangs) > 124.0:
                    (rcx, rcy), (rw, rh), rang = cv2.minAreaRect(hull.astype(np.float32))
                    if min(rw, rh) >= min_side * 0.8:
                        box = cv2.boxPoints(((rcx, rcy), (rw, rh), rang)).astype(np.float64)
                        quad = _extreme_quad(box)
                lens, angs = _quad_sides(quad)
                wq = 0.5 * (lens[0] + lens[2])
                hq = 0.5 * (lens[1] + lens[3])
                if min(wq, hq) < min_side * 0.8:
                    continue
                qar = wq / max(hq, 1e-6)
                if qar < pr["aspect_min"] or qar > pr["aspect_max"]:
                    continue
                if min(angs) < 35.0 or max(angs) > 145.0:
                    continue
                raw.append({"quad": quad.astype(np.float32), "bbox": _quad_bbox(quad),
                            "area": float(area), "k": int(k), "color": color})
        if not raw:
            return []
        raw.sort(key=lambda c: (c["k"], -c["area"]))
        kept = []
        for c in raw:
            if any(_bbox_iou(c["bbox"], d["bbox"]) > 0.55 for d in kept):
                continue
            kept.append(c)
        kept = kept[:int(pr["max_candidates_per_color"])]
        inv = 1.0 / scale
        for c in kept:
            c["quad_native"] = (c["quad"] * inv).astype(np.float64)
        return kept

    # =======================================================================
    # 2. Sub-pixel quad refinement
    # =======================================================================
    def _refine_quad(self, resp: np.ndarray, quad: np.ndarray):
        """Refine rough quad on a response map (ROI coords). -> (quad, info) or (None, {})."""
        pr = self.params
        q = np.asarray(quad, dtype=np.float64).copy()
        nsamp = int(pr["edge_samples"])
        ts = np.linspace(float(pr["edge_t_lo"]), float(pr["edge_t_hi"]), nsamp)
        info: Dict[str, Any] = {}
        for _it in range(int(pr["edge_iters"])):
            lines = []
            for i in range(4):
                a = q[i]
                b = q[(i + 1) % 4]
                e = b - a
                L = float(np.linalg.norm(e))
                if L < 6.0:
                    return None, {}
                u = e / L
                n = np.array([u[1], -u[0]], dtype=np.float64)      # outward normal
                base = a[None, :] + ts[:, None] * e[None, :]
                lin = float(np.clip(pr["edge_search_in_frac"] * L, pr["edge_search_in_min"], pr["edge_search_in_max"]))
                lout = float(np.clip(pr["edge_search_out_frac"] * L, pr["edge_search_out_min"], pr["edge_search_out_max"]))
                lam = np.arange(-lin, lout + 1e-6, 0.25, dtype=np.float32)
                px = base[:, 0:1] + n[0] * lam[None, :]
                py = base[:, 1:2] + n[1] * lam[None, :]
                prof = _bilinear(resp, px, py).astype(np.float64)
                bg = np.median(prof[:, lam > 0.55 * lout], axis=1)
                peak = np.max(prof[:, (lam >= -0.85 * lin) & (lam <= 0.15 * lout)], axis=1)
                contrast = peak - bg
                thr = bg + pr["edge_frac"] * contrast
                above = prof >= thr[:, None]
                anyv = above.any(axis=1)
                idx = np.where(anyv, len(lam) - 1 - np.argmax(above[:, ::-1], axis=1), -1)
                valid = (idx > 0) & (contrast > pr["edge_min_contrast"])
                vi = np.where(valid)[0]
                pts = np.zeros((0, 2))
                wts = np.zeros((0,))
                if len(vi):
                    k = idx[vi]
                    p_out = prof[vi, k - 1]
                    p_in = prof[vi, k]
                    t = np.clip((thr[vi] - p_out) / np.maximum(p_in - p_out, 1e-6), 0.0, 1.0)
                    lam_e = lam[k - 1] + t * (lam[k] - lam[k - 1])
                    pts = base[vi] + lam_e[:, None] * n[None, :]
                    wts = np.clip((contrast[vi] - pr["edge_min_contrast"]) / 80.0, 0.2, 2.5)
                if len(vi) >= 10:
                    m, d = _fit_line_irls(pts, wts, iters=8, delta=float(pr["edge_huber_delta"]))
                    r = np.abs((pts - m) @ np.array([-d[1], d[0]]))
                    rms = float(np.sqrt(np.mean(np.minimum(r, 2.0) ** 2)))
                    inl = float(np.mean(r < 1.3))
                    lines.append({"m": m, "d": d, "rms": rms, "n": len(vi), "inl": inl, "ok": True})
                else:
                    lines.append({"m": a, "d": u, "rms": 99.0, "n": len(vi), "inl": 0.0, "ok": False})
            corners = np.zeros((4, 2), dtype=np.float64)
            for i in range(4):
                l_prev = lines[(i - 1) % 4]
                l_cur = lines[i]
                c = _intersect_lines(l_prev["m"], l_prev["d"], l_cur["m"], l_cur["d"])
                if c is None or not np.all(np.isfinite(c)):
                    c = q[i]
                corners[i] = c
            move = np.linalg.norm(corners - q, axis=1)
            q = corners
            info = {
                "rms": [l["rms"] for l in lines],
                "ninl": [l["n"] for l in lines],
                "inl": [l["inl"] for l in lines],
                "side_ok": [l["ok"] for l in lines],
                "move": move.tolist(),
                "ring_cov": float(np.mean([l["n"] / nsamp for l in lines])),
                "ok_sides": int(sum(1 for l in lines if l["ok"])),
            }
            if float(move.max()) < 0.02:
                break
        return q, info

    # =======================================================================
    # 3. Rectification, ring geometry and ring statistics
    # =======================================================================
    @staticmethod
    def _homography(quad_roi: np.ndarray):
        dst = np.float32([[0, 0], [RECT_W - 1, 0], [RECT_W - 1, RECT_H - 1], [0, RECT_H - 1]])
        return cv2.getPerspectiveTransform(quad_roi.astype(np.float32), dst)

    @staticmethod
    def _warp(img: np.ndarray, Hm: np.ndarray) -> np.ndarray:
        return cv2.warpPerspective(img, Hm, (RECT_W, RECT_H), flags=cv2.INTER_LINEAR,
                                   borderMode=cv2.BORDER_REPLICATE)

    def _lr_peaks(self, wresp: np.ndarray):
        """Left/right ring-column peaks from central rows -> (x_left, prom_l, x_right, prom_r)."""
        pr = self.params
        win = pr["ring_side_windows"]
        prof = _smooth1d(wresp[55:146, :].mean(axis=0), 3)

        def peak(lo, hi):
            lo = int(max(0, lo))
            hi = int(min(len(prof) - 1, hi))
            seg = prof[lo:hi + 1]
            k = int(np.argmax(seg)) + lo
            return k, float(prof[k] - np.min(prof))

        xl, pl = peak(*win["left"])
        xr, prr = peak(*win["right"])
        return xl, pl, xr, prr

    def _tb_peaks(self, wresp: np.ndarray, cx: float, sx: float):
        """Top/bottom ring-row peaks from ring-only columns -> (y_top, prom_t, y_bot, prom_b).

        Only columns covered by the top ring row and clear of the digit
        (|x - cx| > 2*sx*32 mm) are averaged, so the digit cannot be mistaken
        for the ring.
        """
        pr = self.params
        win = pr["ring_side_windows"]
        xs = np.arange(RECT_W)
        span_lo = int(math.ceil(cx - 2.0 * sx * RING_CORE_HALF_H_MM + 0.5))
        span_hi = int(math.floor(cx + 2.0 * sx * RING_CORE_HALF_H_MM - 0.5))
        span_lo = max(2, min(RECT_W - 4, span_lo))
        span_hi = max(span_lo + 4, min(RECT_W - 3, span_hi))
        digit_half = 2.0 * sx * 32.0 + 4.0
        col_mask = (xs >= span_lo) & (xs <= span_hi) & (np.abs(xs - cx) > digit_half)
        if int(col_mask.sum()) < 10:
            col_mask = (xs >= span_lo) & (xs <= span_hi)
        if int(col_mask.sum()) < 8:
            col_mask = np.ones(RECT_W, dtype=bool)
        prof = _smooth1d(wresp[:, col_mask].mean(axis=1), 3)

        def peak(lo, hi):
            lo = int(max(0, lo))
            hi = int(min(len(prof) - 1, hi))
            seg = prof[lo:hi + 1]
            k = int(np.argmax(seg)) + lo
            return k, float(prof[k] - np.min(prof))

        yt, pt = peak(*win["top"])
        yb, pb = peak(*win["bottom"])
        return yt, pt, yb, pb

    def _measure_ring_geometry(self, maps: Dict[str, np.ndarray]) -> Dict[str, Any]:
        """Measure LED-ring core centre lines combining the response maps.

        The ring core rows/columns are the physical LED centre lines:
        top/bottom z = +-48.0 mm, left/right x = +-54.4 mm.  For each axis the
        map with the strongest, cleanest peak prominence supplies the peaks
        (e.g. R for red LEDs where G is dim on one side; G for white-core LED
        rendering / whiteness).  The physical ring_outer rectangle
        (z = +-49.8, x = +-56.2 mm) is then derived from the physical ratios.
        """
        pr = self.params
        default_s = float(pr["default_content_scale"])
        min_prom = float(pr["min_side_peak_prominence"])
        names = list(maps.keys())
        lr = {n: self._lr_peaks(maps[n]) for n in names}
        best_x = None
        for n in names:
            xl, pl, xr, prr = lr[n]
            if xr - xl <= 30:
                continue
            # ring columns should sit near the left/right quad borders; penalise
            # peaks that are far inside (digit / screen glow / halo structure)
            score = min(pl, prr) - 1.5 * (xl + (RECT_W - 1 - xr))
            if best_x is None or score > best_x[0]:
                best_x = (score, n, xl, xr)
        if best_x is not None and best_x[0] >= min_prom:
            _score, xname, x_left, x_right = best_x
            s_x = (x_right - x_left) / (4.0 * RING_CORE_HALF_W_MM)
            cx_r = 0.5 * (x_left + x_right)
            x_ok = True
        else:
            xname = None
            x_left = x_right = None
            s_x = default_s
            cx_r = RECT_CX
            x_ok = False
        # top/bottom peaks using ring-only columns
        tb = {n: self._tb_peaks(maps[n], cx_r, s_x) for n in names}
        best_y = None
        for n in names:
            yt, pt, yb, pb = tb[n]
            if yb - yt <= 30:
                continue
            score = min(pt, pb) - 1.5 * (yt + (RECT_H - 1 - yb))
            if best_y is None or score > best_y[0]:
                best_y = (score, n, yt, yb)
        if best_y is not None and best_y[0] >= min_prom:
            _score, yname, y_top, y_bot = best_y
            s_y = (y_bot - y_top) / (4.0 * RING_CORE_HALF_H_MM)
            cy_r = 0.5 * (y_top + y_bot)
            y_ok = True
        else:
            yname = None
            y_top = y_bot = None
            s_y = s_x if x_ok else default_s
            cy_r = RECT_CY
            y_ok = False
        if not x_ok:
            s_x = s_y if y_ok else default_s
            if x_left is not None and x_right is not None and x_right > x_left:
                cx_r = 0.5 * (x_left + x_right)
            else:
                cx_r = RECT_CX
        if not y_ok:
            s_y = s_x
            if y_top is not None and y_bot is not None and y_bot > y_top:
                cy_r = 0.5 * (y_top + y_bot)
            else:
                cy_r = RECT_CY
        hw_out = s_x * 2.0 * RING_OUTER_HALF_W_MM
        hh_out = s_y * 2.0 * RING_OUTER_HALF_H_MM
        return {
            "x_left": x_left, "x_right": x_right, "y_top": y_top, "y_bot": y_bot,
            "x_name": xname, "y_name": yname,
            "s_x": float(s_x), "s_y": float(s_y),
            "dx": float(cx_r - RECT_CX), "dy": float(cy_r - RECT_CY),
            "x0": float(cx_r - hw_out), "x1": float(cx_r + hw_out),
            "y0": float(cy_r - hh_out), "y1": float(cy_r + hh_out),
            "x_ok": bool(x_ok), "y_ok": bool(y_ok),
            "cx_r": float(cx_r), "cy_r": float(cy_r),
            "valid": bool(x_ok and y_ok),
        }

    def _ring_stats(self, wresp: np.ndarray, geom: Dict[str, Any]) -> Dict[str, Any]:
        """Ring-band and safe-interior statistics for a response map."""
        pr = self.params
        half = int(pr["ring_band_half"])
        inset = int(pr["safe_inset"])
        yy, xx = self._yy, self._xx
        band = np.zeros((RECT_H, RECT_W), dtype=bool)
        safe = np.ones((RECT_H, RECT_W), dtype=bool)
        got = False
        if geom["y_top"] is not None:
            band |= np.abs(yy - geom["y_top"]) <= half
            safe &= yy >= geom["y_top"] + inset
            got = True
        if geom["y_bot"] is not None:
            band |= np.abs(yy - geom["y_bot"]) <= half
            safe &= yy <= geom["y_bot"] - inset
            got = True
        if geom["x_left"] is not None:
            band |= np.abs(xx - geom["x_left"]) <= half
            safe &= xx >= geom["x_left"] + inset
            got = True
        if geom["x_right"] is not None:
            band |= np.abs(xx - geom["x_right"]) <= half
            safe &= xx <= geom["x_right"] - inset
            got = True
        if not got or int(safe.sum()) < 600 or int(band.sum()) < 200:
            d = int(np.clip(round(100.0 * (1.0 - geom["s_y"])), 2, 44))
            band = (self._dd >= max(0, d - half)) & (self._dd <= d + half)
            safe = self._dd >= (d + inset)
        ring_level = float(np.percentile(wresp[band], 75)) if np.any(band) else 0.0
        inner = wresp[safe]
        bg = float(np.percentile(inner, 25)) if inner.size else 0.0
        return {"ring_level": ring_level, "bg": bg, "contrast": ring_level - bg,
                "band": band, "safe": safe}

    # =======================================================================
    # 4. Digit recognition
    # =======================================================================
    def _classify_digit(self, resp: np.ndarray, stats: Dict[str, Any], geom: Dict[str, Any]):
        pr = self.params
        out: Dict[str, Any] = {"number": "", "corr": 0.0, "margin": 0.0,
                               "corr_by_digit": {}, "bbox": None, "params": None}
        ring_level = float(stats["ring_level"])
        bg = float(stats["bg"])
        safe = stats["safe"]
        denom = max(ring_level - bg, 1.0)
        D = np.clip((resp - bg) / denom, 0.0, 1.6).astype(np.float32)
        Dm = cv2.dilate(D, self._pool())
        hot = ((D > pr["digit_mask_thr"]) & safe).astype(np.uint8)
        if not np.any(hot):
            return out
        kd = int(pr["digit_mask_dilate"])
        if kd > 1:
            hot = cv2.dilate(hot, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kd, kd)))
        n, lab, st, _ce = cv2.connectedComponentsWithStats(hot, 8)
        comps = []
        for i in range(1, n):
            x, y, w, h, area = [int(v) for v in st[i]]
            if area < 40:
                continue
            if w > 170 or h > 190 or w > 1.35 * h or h > 3.6 * w:
                continue
            if abs(x + w / 2.0 - RECT_CX) > 62 or abs(y + h / 2.0 - RECT_CY) > 60:
                continue
            comps.append((area, i, x, y, w, h))
        if not comps:
            return out
        comps.sort(key=lambda t: -t[0])
        main = comps[0]
        sel = (lab == main[1])
        mx0, my0, mx1, my1 = main[2], main[3], main[2] + main[4], main[3] + main[5]
        for area, i, x, y, w, h in comps[1:]:
            if area < 0.05 * main[0]:
                continue
            if x >= mx0 - 6 and x + w <= mx1 + 6 and y >= my0 - 6 and y + h <= my1 + 6:
                sel |= (lab == i)
        ys, xs = np.where(sel)
        if xs.size < 80:
            return out
        x0, x1, y0, y1 = int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())
        bw, bh = x1 - x0 + 1, y1 - y0 + 1
        out["bbox"] = (x0, y0, x1, y1)
        if not (pr["digit_bbox_w_over_h_min"] <= bw / max(bh, 1) <= pr["digit_bbox_w_over_h_max"]):
            return out
        if not (pr["digit_bbox_h_min"] <= bh <= pr["digit_bbox_h_max"]):
            return out
        if abs((x0 + x1) / 2.0 - RECT_CX) > pr["digit_bbox_center_dx_max"]:
            return out
        if abs((y0 + y1) / 2.0 - RECT_CY) > pr["digit_bbox_center_dy_max"]:
            return out
        use_ring = bool(geom.get("valid"))
        if use_ring:
            s_x = float(geom["s_x"]); s_y = float(geom["s_y"])
            dx0 = float(geom["dx"]); dy0 = float(geom["dy"])
            s_half = float(pr["digit_search_s_half"])
            dx_half = float(pr["digit_search_dx_half"])
            dy_half = float(pr["digit_search_dy_half"])
        else:
            s_y = float(np.clip((bh - kd + 1) / (2.0 * (70.4 + 2.0 * 2.4)), 0.55, 1.08))
            s_x = float(geom["s_x"]) if geom.get("x_ok") else s_y
            dx0, dy0 = 0.0, 0.5 * (y0 + y1) - RECT_CY
            s_half = float(pr["digit_fallback_s_half"])
            dx_half = float(pr["digit_fallback_dx_half"])
            dy_half = float(pr["digit_fallback_dy_half"])
        ns = int(pr["digit_search_s"])
        ndx = int(pr["digit_search_dx"])
        ndy = int(pr["digit_search_dy"])
        s_mul = 1.0 + np.linspace(-s_half, s_half, ns) if s_half > 0 else np.array([1.0])
        dx_list = dx0 + np.linspace(-dx_half, dx_half, ndx)
        dy_list = dy0 + np.linspace(-dy_half, dy_half, ndy)
        corr_by = {}
        best = (-2.0, None)
        for d in DIGIT_IDS:
            P = _DIGIT_ON[d]
            xm = _DIGIT_XM[d]
            zm = _DIGIT_ZM[d]
            Pc = P - P.mean()
            Pn = float(np.linalg.norm(Pc))
            best_d = (-2.0, None)
            for sm in s_mul:
                sx = s_x * sm
                sy = s_y * sm
                px_b = RECT_CX + 2.0 * sx * xm
                py_b = RECT_CY - 2.0 * sy * zm
                for dx in dx_list:
                    px = px_b + dx
                    for dy in dy_list:
                        v = _bilinear(Dm, px, py_b + dy)
                        vc = v - v.mean()
                        vn = float(np.linalg.norm(vc))
                        if vn < 1e-6:
                            continue
                        c = float(np.dot(Pc, vc) / (Pn * vn))
                        if c > best_d[0]:
                            on = float(v[P > 0.5].mean())
                            off = float(v[P < 0.5].mean())
                            best_d = (c, (float(sx), float(sy), float(dx), float(dy), on, off))
            corr_by[d] = best_d
            if best_d[0] > best[0]:
                best = best_d
        out["corr_by_digit"] = {int(k): round(float(v[0]), 3) for k, v in corr_by.items()}
        order = sorted(corr_by.items(), key=lambda kv: -kv[1][0])
        bd, bv = order[0]
        margin = float(bv[0] - order[1][1][0]) if len(order) > 1 else 0.0
        out["corr"] = float(bv[0])
        out["margin"] = margin
        out["best_digit"] = int(bd)
        out["params"] = {"s_x": bv[1][0], "s_y": bv[1][1], "dx": bv[1][2], "dy": bv[1][3],
                         "on": bv[1][4], "off": bv[1][5]}
        if bv[0] >= pr["digit_accept_corr"] and margin >= pr["digit_accept_margin"]:
            out["number"] = str(int(bd))
        return out

    # =======================================================================
    # 5. Candidate evaluation
    # =======================================================================
    def _analyze_quad(self, frame_maps, base_map, alt_map, q_ref, rinfo, rx0, ry0):
        """Rectify a refined quad and measure geometry/stats on both maps."""
        Hm = self._homography(q_ref)
        r, g, b, red_diff, blue_diff = frame_maps
        wbase = self._warp(base_map, Hm)
        walt = self._warp(alt_map, Hm)
        geom = self._measure_ring_geometry({"base": wbase, "alt": walt})
        stat_base = self._ring_stats(wbase, geom)
        stat_alt = self._ring_stats(walt, geom)
        wR = self._warp(r, Hm)
        wB = self._warp(b, Hm)
        return {"q": q_ref, "ri": rinfo, "Hm": Hm, "wb": wbase, "wa": walt,
                "wR": wR, "wB": wB, "geom": geom, "sb": stat_base, "sa": stat_alt}

    def _evaluate(self, frame: np.ndarray, cand: dict) -> Optional[Detection]:
        pr = self.params
        color = cand["color"]
        quad_n = cand["quad_native"]
        H, W = frame.shape[:2]
        qb = _quad_bbox(quad_n)
        pad = max(14.0, 0.45 * max(qb[2] - qb[0], qb[3] - qb[1]))
        rx0 = int(max(0, math.floor(qb[0] - pad)))
        ry0 = int(max(0, math.floor(qb[1] - pad)))
        rx1 = int(min(W, math.ceil(qb[2] + pad)))
        ry1 = int(min(H, math.ceil(qb[3] + pad)))
        if rx1 - rx0 < 12 or ry1 - ry0 < 12:
            return None
        roi = frame[ry0:ry1, rx0:rx1]
        maps = self._channel_maps(roi)
        r, g, b, red_diff, blue_diff = maps
        base_map = r if color == "red" else b
        alt_map = g
        quad_roi = quad_n - np.array([rx0, ry0], dtype=np.float64)

        # ---- pass 1: refine on the base colour channel ----
        q_b, ri_b = self._refine_quad(base_map, quad_roi)
        if q_b is None or not ri_b or ri_b["ok_sides"] < 3:
            return None
        A = self._analyze_quad(maps, base_map, alt_map, q_b, ri_b, rx0, ry0)
        con_max_a = max(A["sb"]["contrast"], A["sa"]["contrast"])
        if con_max_a < float(pr["precheck_min_contrast"]) and not A["geom"]["valid"]:
            return None

        # ---- pass 2: refine on the G channel (white-core LEDs / ring outer edge) ----
        use = A
        q_g, ri_g = self._refine_quad(alt_map, quad_roi)
        if q_g is not None and ri_g and ri_g["ok_sides"] >= 3:
            B = self._analyze_quad(maps, base_map, alt_map, q_g, ri_g, rx0, ry0)
            gg = B["geom"]
            ok_g = bool(gg["x_ok"] and gg["y_ok"] and
                        pr["g_quad_scale_min"] <= gg["s_x"] <= pr["g_quad_scale_max"] and
                        pr["g_quad_scale_min"] <= gg["s_y"] <= pr["g_quad_scale_max"])
            if ok_g:
                use = B
            else:
                # keep whichever quad has valid ring geometry, else higher contrast
                if not A["geom"]["valid"] and B["geom"]["valid"]:
                    use = B
                elif A["geom"]["valid"] == B["geom"]["valid"]:
                    if max(B["sb"]["contrast"], B["sa"]["contrast"]) > con_max_a + 10:
                        use = B
        q_ref = use["q"]
        rinfo = use["ri"]
        geom = use["geom"]
        stat_base = use["sb"]
        stat_alt = use["sa"]
        Hm = use["Hm"]
        wbase = use["wb"]; walt = use["wa"]; wr = use["wR"]; wb = use["wB"]
        con_base = stat_base["contrast"]
        con_alt = stat_alt["contrast"]
        contrast = max(con_base, con_alt)
        if contrast < pr["min_ring_contrast"]:
            return None
        # ---- geometry variance gate ----
        if not (pr["geometry_scale_min"] <= geom["s_x"] <= pr["geometry_scale_max"]) or \
           not (pr["geometry_scale_min"] <= geom["s_y"] <= pr["geometry_scale_max"]):
            return None
        # ---- geometric sanity of the refined quad ----
        rough_sides, _ = _quad_sides(quad_roi)
        ref_sides, ref_angs = _quad_sides(q_ref)
        mean_side = float(np.mean(rough_sides))
        if float(np.linalg.norm(q_ref - quad_roi, axis=1).max()) > pr["max_corner_move_frac"] * mean_side:
            return None
        if float(np.mean(rinfo["rms"])) > pr["max_reproj_rms"]:
            return None
        if float(rinfo["ring_cov"]) < pr["min_ring_inlier_frac"]:
            return None
        wq = 0.5 * (ref_sides[0] + ref_sides[2])
        hq = 0.5 * (ref_sides[1] + ref_sides[3])
        if min(wq, hq) < pr["min_side_native"]:
            return None
        small_plate = min(wq, hq) < float(pr["small_plate_px"])
        q_ar = wq / max(hq, 1e-6)
        if not (pr["quad_aspect_min"] <= q_ar <= pr["quad_aspect_max"]):
            return None
        if min(ref_angs) < 45.0 or max(ref_angs) > 135.0:
            return None

        # ---- colour dominance in the ring band ----
        band = stat_base["band"] if con_base >= con_alt else stat_alt["band"]
        r_ring = float(np.median(wr[band]))
        b_ring = float(np.median(wb[band]))
        col_ratio = (r_ring / max(b_ring, 1.0)) if color == "red" else (b_ring / max(r_ring, 1.0))
        if col_ratio < pr["min_color_ratio"]:
            return None
        # ---- interior bright ratio (solid objects like the red bucket) ----
        if con_base >= con_alt:
            wsel, ssel = wbase, stat_base
        else:
            wsel, ssel = walt, stat_alt
        thr_hot = ssel["bg"] + 0.55 * ssel["contrast"]
        cen_bright = float(np.mean(wsel[self._cen] > thr_hot))
        if cen_bright > pr["max_center_bright_ratio"]:
            return None

        # ---- digit recognition on both response maps (best correlation wins) ----
        d_geom = geom if not small_plate else {"valid": False, "x_ok": False, "y_ok": False,
                                               "s_x": geom["s_x"], "s_y": geom["s_y"],
                                               "dx": 0.0, "dy": 0.0}
        d_base = self._classify_digit(wbase, stat_base, d_geom) if con_base >= pr["min_ring_contrast"] else None
        d_alt = self._classify_digit(walt, stat_alt, d_geom) if con_alt >= pr["min_ring_contrast"] else None
        candidates_d = [d for d in (d_base, d_alt) if d is not None]
        if not candidates_d:
            return None
        dinfo = max(candidates_d, key=lambda d: d["corr"])
        num_corr = float(dinfo["corr"])
        number = dinfo["number"]
        if number == "":
            # allow accepted digit from the other map if it passed
            for d in candidates_d:
                if d["number"] != "":
                    dinfo = d
                    num_corr = float(d["corr"])
                    number = d["number"]
                    break

        # ---- output corners ----
        mode = pr["corner_mode"]
        if mode == "ring_outer" and geom["valid"] and not small_plate:
            ring_rect = np.float32([[geom["x0"], geom["y0"]], [geom["x1"], geom["y0"]],
                                    [geom["x1"], geom["y1"]], [geom["x0"], geom["y1"]]])
            Hinv = np.linalg.inv(Hm).astype(np.float64)
            pts = cv2.perspectiveTransform(ring_rect.reshape(1, -1, 2).astype(np.float64), Hinv).reshape(4, 2)
            q_native = pts + np.array([rx0, ry0], dtype=np.float64)
        else:
            q_native = q_ref + np.array([rx0, ry0], dtype=np.float64)
            if small_plate:
                c_ = q_native.mean(axis=0)
                q_native = c_ + (q_native - c_) * float(pr["small_plate_corner_scale"])
        if not np.all(np.isfinite(q_native)):
            return None
        if q_native[:, 0].min() < -2 or q_native[:, 1].min() < -2 or \
           q_native[:, 0].max() > W + 2 or q_native[:, 1].max() > H + 2:
            return None
        out_sides, out_angs = _quad_sides(q_native)
        out_w = 0.5 * (out_sides[0] + out_sides[2])
        out_h = 0.5 * (out_sides[1] + out_sides[3])
        if min(out_w, out_h) < pr["min_side_native"]:
            return None
        out_ar = out_w / max(out_h, 1e-6)
        if not (pr["quad_aspect_min"] <= out_ar <= pr["quad_aspect_max"]):
            return None
        if min(out_angs) < 45.0 or max(out_angs) > 135.0:
            return None

        # ---- reject number-less weak candidates ----
        # (red plastic bucket, blue round stickers, background red/blue objects)
        if number == "":
            if contrast < float(pr["no_number_min_contrast"]) or \
               float(rinfo["ring_cov"]) < float(pr["no_number_min_ring_cov"]) or \
               (not geom["valid"]) or \
               min(out_w, out_h) < float(pr["no_number_min_ring_px"]):
                return None

        # ---- scoring ----
        ring_score = float(np.clip((contrast - 25.0) / 110.0, 0.0, 1.0))
        shape_score = float(np.clip(1.0 - float(np.mean(rinfo["rms"])) / 1.6, 0.0, 1.0))
        num_score = float(np.clip((num_corr - 0.25) / 0.65, 0.0, 1.0)) if num_corr > 0.2 else 0.0
        conf = float(np.clip(0.30 + 0.30 * ring_score + 0.10 * shape_score + 0.30 * num_score, 0.0, 1.0))
        if number == "":
            conf = min(conf, 0.62)
        if conf < pr["min_confidence"]:
            return None
        center = q_native.mean(axis=0)
        det = Detection(
            corners=q_native.astype(np.float32),
            center=(float(center[0]), float(center[1])),
            color=color,
            number=number,
            confidence=conf,
            color_score=float(np.clip(col_ratio - 1.0, 0.0, 3.0)),
            number_score=num_corr,
            scores={
                "ring_contrast": contrast,
                "ring_contrast_base": con_base,
                "ring_contrast_alt": con_alt,
                "ring_cov": float(rinfo["ring_cov"]),
                "reproj_rms": float(np.mean(rinfo["rms"])),
                "center_bright": cen_bright,
                "digit_corr": num_corr,
                "digit_margin": float(dinfo["margin"]),
                "color_ratio": col_ratio,
                "side_ratio": out_ar,
                "ring_px": float(min(out_w, out_h)),
                "halo_px": float(min(wq, hq)),
                "content_scale": float(geom["s_x"]),
                "content_scale_y": float(geom["s_y"]),
                "x_from": 1.0 if geom["x_name"] == "alt" else 0.0,
                "y_from": 1.0 if geom["y_name"] == "alt" else 0.0,
                "geom_valid": 1.0 if geom["valid"] else 0.0,
            },
        )
        return det

    # =======================================================================
    # public API
    # =======================================================================
    def detect(self, frame_bgr: np.ndarray, **overrides) -> List[Detection]:
        """Detect 2027 new armor plates in a BGR frame. Returns list[Detection]."""
        return self._detect_impl(frame_bgr, debug=False, overrides=overrides)

    def detect_debug(self, frame_bgr: np.ndarray, **overrides):
        """Like detect() but returns (detections, debug_info)."""
        return self._detect_impl(frame_bgr, debug=True, overrides=overrides)

    def _detect_impl(self, frame_bgr: np.ndarray, debug: bool = False, overrides: Optional[Dict[str, Any]] = None):
        pr = self.params
        saved = None
        if overrides:
            overrides = {k: v for k, v in overrides.items() if k in pr}
            if overrides:
                saved = {k: pr[k] for k in overrides}
                pr.update(overrides)
        try:
            if frame_bgr is None or frame_bgr.ndim != 3 or frame_bgr.shape[2] != 3:
                return ([], {}) if debug else []
            H, W = frame_bgr.shape[:2]
            dbg: Dict[str, Any] = {"candidates": [], "work_scale": 1.0}
            # ---- working-resolution frame for candidate proposal ----
            scale = 1.0
            max_dim = float(pr["work_max_dim"])
            if max(H, W) > max_dim:
                scale = max_dim / float(max(H, W))
                work = cv2.resize(frame_bgr, (int(round(W * scale)), int(round(H * scale))),
                                  interpolation=cv2.INTER_AREA)
            else:
                work = frame_bgr
            dbg["work_scale"] = scale
            r, g, b, red_diff, blue_diff = self._channel_maps(work)

            def _run_pass(red_diff_thr, red_r_thr, blue_diff_thr, blue_b_thr, kernels):
                masks = {
                    "red": ((red_diff > red_diff_thr) & (r > red_r_thr)).astype(np.uint8),
                    "blue": ((blue_diff > blue_diff_thr) & (b > blue_b_thr)).astype(np.uint8),
                }
                cands_local: List[Dict[str, Any]] = []
                for color in ("red", "blue"):
                    if np.any(masks[color]):
                        cands_local.extend(self._propose_color(masks, color, scale, kernels))
                dets_local: List[Detection] = []
                for c in cands_local:
                    try:
                        det = self._evaluate(frame_bgr, c)
                    except Exception:
                        det = None
                    if det is not None:
                        dets_local.append(det)
                dets_local.sort(key=lambda d: -d.confidence)
                out_local: List[Detection] = []
                for d in dets_local:
                    db = _quad_bbox(d.corners.astype(np.float64))
                    if any(_bbox_iou(db, _quad_bbox(o.corners.astype(np.float64))) > pr["nms_iou"] for o in out_local):
                        continue
                    out_local.append(d)
                return out_local, cands_local

            final, cands = _run_pass(pr["red_diff_thr"], pr["red_r_thr"], pr["blue_diff_thr"],
                                     pr["blue_b_thr"], pr["close_kernels"])
            dbg["pass"] = "strict"
            # Fallback for dim / native-style LED renders: looser colour mask and
            # larger closing kernels (the candidate quad then covers the LED ring).
            # Triggered when the strict pass found nothing, or only number-less
            # (possibly partial) detections while a dim LED render is suspected.
            need_loose = (not final) or (not any(d.number != "" for d in final))
            if need_loose:
                final2, cands2 = _run_pass(pr["red_diff_thr_loose"], pr["red_r_thr_loose"],
                                           pr["blue_diff_thr_loose"], pr["blue_b_thr_loose"],
                                           pr["close_kernels_loose"])
                cands = cands + cands2
                merged = final + final2
                merged.sort(key=lambda d: -d.confidence)
                final = []
                for d in merged:
                    db = _quad_bbox(d.corners.astype(np.float64))
                    if any(_bbox_iou(db, _quad_bbox(o.corners.astype(np.float64))) > pr["nms_iou"] for o in final):
                        continue
                    final.append(d)
                dbg["pass"] = "strict+loose" if final2 else "strict"
            if debug:
                dbg["candidates"] = [{"color": c["color"], "k": c["k"],
                                      "quad_native": c["quad_native"].tolist(),
                                      "bbox": list(c["bbox"])} for c in cands]
                dbg["raw_detections"] = [d.to_dict() for d in final]
                return final, dbg
            return final
        finally:
            if saved:
                pr.update(saved)


# ---------------------------------------------------------------------------
# Module-level convenience API
# ---------------------------------------------------------------------------
_DEFAULT_DETECTOR: Optional[NewArmorDetector] = None


def get_default_detector(**params) -> NewArmorDetector:
    global _DEFAULT_DETECTOR
    if _DEFAULT_DETECTOR is None or params:
        _DEFAULT_DETECTOR = NewArmorDetector(**params)
    return _DEFAULT_DETECTOR


def detect(frame_bgr: np.ndarray, **kwargs) -> List[Detection]:
    """Detect 2027 new armor plates.

    Args:
        frame_bgr: HxWx3 uint8 BGR image (any resolution).
        **kwargs : detector parameter overrides (see DEFAULT_PARAMS).

    Returns:
        list[Detection], sorted by descending confidence.
    """
    return get_default_detector().detect(frame_bgr, **kwargs)


__all__ = [
    "Detection", "NewArmorDetector", "detect", "get_default_detector",
    "DEFAULT_PARAMS", "DIGIT_PATTERNS", "RING_OUTER_W_MM", "RING_OUTER_H_MM",
    "PLATE_W_MM", "PLATE_H_MM",
]
