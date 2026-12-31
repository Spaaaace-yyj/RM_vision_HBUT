#!/usr/bin/env python3
"""Quantitative GT validation: project the official LED lattice (ring + digit)
from GT geometry and compare each projected LED centre with the rendered LED
bright-spot centroid in the image.

A mis-calibrated TF / K / kinematics shows up as a systematic offset between
the projected LED centres and the rendered bright dots.  Residuals of a few
tenths of a pixel mean the GT projection matches the renderer.

  python3 validate_gt.py --data /tmp/new_armor_sim/full \
      --scenarios n3_blue_2.8m,n3_blue_1.3m,n3_blue_7.3m,n1_red_2.8m,n4_blue_static_57deg
  python3 validate_gt.py --data /tmp/new_armor_sim/full --scenarios n3_blue_2.8m_native
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from domain_gap import load_lattice  # noqa: E402


def evaluate(gt_dir: str, ring, digit_fn, max_frames: int = 6, win: int = 4):
    gt = json.load(open(os.path.join(gt_dir, "gt.json")))
    K = np.array(gt["camera_info"]["k"], dtype=float).reshape(3, 3)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    offsets = []
    per_frame = []
    for fr in gt["frames"][:max_frames]:
        img = cv2.imread(os.path.join(gt_dir, "frames", fr["file"]))
        if img is None:
            continue
        h, w = img.shape[:2]
        gray = img.max(axis=2).astype(np.float32)  # max channel = LED brightness
        cam = fr["camera"]
        R_w_opt = np.array(cam["R_world_optical"], dtype=float)
        cam_pos = np.array(cam["pos_world"], dtype=float)
        T = np.eye(4)
        T[:3, :3] = R_w_opt.T
        T[:3, 3] = -R_w_opt.T @ cam_pos
        frame_off = []
        for p in fr["plates"]:
            if p["view_deg"] > 55 or p["area_px2"] < 1200:
                continue  # small/oblique LEDs are 1-2 px; centroid too coarse
            R = np.array(p["R_world_plate"], dtype=float)
            c = np.array(p["center_world"], dtype=float)
            pts = ring + digit_fn(int(p["number"]))
            for y, z in pts:
                pw = R @ np.array([0.00335, y * 1e-3, z * 1e-3]) + c
                po = T[:3, :3] @ pw + T[:3, 3]
                if po[2] <= 0.1:
                    continue
                u, v = fx * po[0] / po[2] + cx, fy * po[1] / po[2] + cy
                x0, x1 = int(round(u)) - win, int(round(u)) + win + 1
                y0, y1 = int(round(v)) - win, int(round(v)) + win + 1
                if x0 < 0 or y0 < 0 or x1 > w or y1 > h:
                    continue
                patch = gray[y0:y1, x0:x1]
                peak = float(patch.max())
                if peak < 40:
                    continue
                wgt = np.clip(patch - 0.5 * peak, 0.0, None)
                if wgt.sum() <= 1e-6:
                    continue
                ys, xs = np.mgrid[y0:y1, x0:x1]
                cu = float((xs * wgt).sum() / wgt.sum())
                cv_ = float((ys * wgt).sum() / wgt.sum())
                off = (cu - u, cv_ - v)
                frame_off.append(off)
                offsets.append(off)
        if frame_off:
            a = np.array(frame_off)
            per_frame.append(dict(frame=fr["frame"], n=len(a),
                                  dx=round(float(a[:, 0].mean()), 3),
                                  dy=round(float(a[:, 1].mean()), 3),
                                  rms=round(float(np.sqrt((a ** 2).sum(axis=1).mean())), 3)))
    a = np.array(offsets) if offsets else np.zeros((0, 2))
    summary = None
    if len(a):
        r = np.sqrt((a ** 2).sum(axis=1))
        summary = dict(n=len(a), mean_dx=round(float(a[:, 0].mean()), 3),
                       mean_dy=round(float(a[:, 1].mean()), 3),
                       median_radius=round(float(np.median(r)), 3),
                       p90_radius=round(float(np.percentile(r, 90)), 3),
                       rms_radius=round(float(np.sqrt((r ** 2).mean())), 3))
    return summary, per_frame


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="/tmp/new_armor_sim/full")
    ap.add_argument("--scenarios", default="n3_blue_2.8m,n3_blue_1.3m,n3_blue_7.3m,n1_red_2.8m,n4_blue_static_57deg")
    ap.add_argument("--max-frames", type=int, default=6)
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    ring, digit_fn = load_lattice()
    out = {}
    for sc in args.scenarios.split(","):
        cdir = os.path.join(args.data, sc)
        if not os.path.exists(os.path.join(cdir, "gt.json")):
            print(f"{sc:<28} (missing)")
            continue
        summary, per_frame = evaluate(cdir, ring, digit_fn, args.max_frames)
        out[sc] = dict(summary=summary, frames=per_frame)
        if summary:
            print(f"{sc:<28} LEDs={summary['n']:<4} mean(dx,dy)=({summary['mean_dx']:+.2f},{summary['mean_dy']:+.2f}) px  "
                  f"median|off|={summary['median_radius']:.2f} px  p90={summary['p90_radius']:.2f} px")
        else:
            print(f"{sc:<28} no valid LEDs")
    if args.json:
        json.dump(out, open(args.json, "w"), indent=1)


if __name__ == "__main__":
    main()
