#!/usr/bin/env python3
"""Measure the sim-vs-real appearance gap for the 2027 dot-matrix armor.

Projects the official LED lattice (ring + digit) from GT geometry onto a
recorded frame and samples pixel RGB at LED centres, digit centres and dark
screen gaps.  Prints colour/difference statistics and the fraction of LEDs that
a conventional colour-difference mask (B - max(R,G) or R - max(G,B)) would see.

Usage:
  python3 domain_gap.py --data /tmp/new_armor_sim/full --scenario n3_blue_2.8m
  python3 domain_gap.py --data /tmp/new_armor_sim/full --scenario n3_blue_2.8m_native
  python3 domain_gap.py --all-native-vs-default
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
from gt_geometry import TfLog, compute_frame_gt  # noqa: E402

SIM_REPO = os.environ.get("RM_AUTO_AIM_SIM", os.path.expanduser("~/RM_auto_aim_sim"))
ASSET_SCRIPT = os.path.join(SIM_REPO, "tools", "build_new_armor_assets.py")


def load_lattice():
    spec = importlib.util.spec_from_file_location("bna", ASSET_SCRIPT)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m.ring_leds_mm(), m.digit_leds_mm


def sample_frame(gt_doc, frame, img, ring, digit_fn):
    K = np.array(gt_doc["camera_info"]["k"], dtype=float).reshape(3, 3)
    cam = frame["camera"]
    R_w_opt = np.array(cam["R_world_optical"], dtype=float)
    cam_pos = np.array(cam["pos_world"], dtype=float)
    T = np.eye(4)
    T[:3, :3] = R_w_opt.T
    T[:3, 3] = -R_w_opt.T @ cam_pos
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    h, w = img.shape[:2]

    def proj_plate(plate, y, z, x=0.00335):
        R = np.array(plate["R_world_plate"], dtype=float)
        c = np.array(plate["center_world"], dtype=float)
        p = R @ np.array([x, y, z]) + c
        po = T[:3, :3] @ p + T[:3, 3]
        return fx * po[0] / po[2] + cx, fy * po[1] / po[2] + cy

    def at(plate, uv, r=1):
        u, v = uv
        if not (r <= u < w - r and r <= v < h - r):
            return None
        return img[int(round(v)) - r:int(round(v)) + r + 1,
                   int(round(u)) - r:int(round(u)) + r + 1].reshape(-1, 3).astype(float)

    out = {"plates": []}
    for p in frame["plates"] + frame.get("extreme", []):
        num = int(p["number"])
        dg = digit_fn(num)
        vals = {"ring": [], "digit": [], "dark": [], "ring_by_side": {"top": [], "bottom": [], "left": [], "right": []}}
        for y, z in ring:
            patch = at(p, proj_plate(p, y * 1e-3, z * 1e-3))
            if patch is None:
                continue
            vals["ring"].append(patch)
            side = "top" if z >= 0.9 * 48 else "bottom" if z <= -0.9 * 48 else "left" if y < 0 else "right"
            vals["ring_by_side"][side].append(patch)
        for y, z in dg:
            patch = at(p, proj_plate(p, y * 1e-3, z * 1e-3))
            if patch is not None:
                vals["digit"].append(patch)
        for y, z in [(-44, 40), (44, 40), (-44, -40), (44, -40), (-18, 40), (18, 40), (-44, 20), (44, 20)]:
            patch = at(p, proj_plate(p, y * 1e-3, z * 1e-3))
            if patch is not None:
                vals["dark"].append(patch)

        def mean_rgb(patch_list):
            if not patch_list:
                return None
            a = np.concatenate(patch_list)
            b, g, r = a[:, 0], a[:, 1], a[:, 2]
            return dict(r=round(float(r.mean()), 1), g=round(float(g.mean()), 1),
                        b=round(float(b.mean()), 1),
                        rmax=round(float(r.max()), 0), gmax=round(float(g.max()), 0),
                        bmax=round(float(b.max()), 0))

        def diff_stats(patch_list, color):
            if not patch_list:
                return None
            a = np.concatenate(patch_list)
            b, g, r = a[:, 0], a[:, 1], a[:, 2]
            if color == "red":
                d = r - np.maximum(g, b)
                base = r
                thr_ok = (d > 48) & (r > 105)
            else:
                d = b - np.maximum(r, g)
                base = b
                thr_ok = (d > 40) & (b > 95)
            return dict(diff_mean=round(float(d.mean()), 1), diff_max=round(float(d.max()), 1),
                        base_mean=round(float(base.mean()), 1),
                        pass_frac=round(float(thr_ok.mean()), 2))

        out["plates"].append(dict(
            plate=p["plate"], color=p["color"], number=p["number"],
            view_deg=round(p["view_deg"], 1),
            ring=mean_rgb(vals["ring"]), digit=mean_rgb(vals["digit"]),
            dark=mean_rgb(vals["dark"]),
            ring_diff=diff_stats(vals["ring"], p["color"]),
            digit_diff=diff_stats(vals["digit"], p["color"]),
            ring_sides={k: (diff_stats(v, p["color"]) or {}).get("pass_frac")
                        for k, v in vals["ring_by_side"].items() if v},
        ))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="/tmp/new_armor_sim/full")
    ap.add_argument("--scenario", default="n3_blue_2.8m")
    ap.add_argument("--frame", type=int, default=0)
    ap.add_argument("--all-native-vs-default", action="store_true")
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    ring, digit_fn = load_lattice()
    if args.all_native_vs_default:
        summaries = {}
        for name in ["n3_blue_2.8m", "n1_red_2.8m", "n4_red_2.8m", "n7_blue_2.8m",
                     "n3_blue_1.3m", "n3_blue_7.3m"]:
            for suffix in ("", "_native"):
                cdir = os.path.join(args.data, name + suffix)
                gtf = os.path.join(cdir, "gt.json")
                if not os.path.exists(gtf):
                    continue
                gt = json.load(open(gtf))
                fr = gt["frames"][0]
                img = cv2.imread(os.path.join(cdir, "frames", fr["file"]))
                r = sample_frame(gt, fr, img, ring, digit_fn)["plates"]
                if r:
                    p = max(r, key=lambda q: q.get("ring_diff", {}).get("diff_mean", 0) if q.get("ring_diff") else 0)
                    summaries[name + suffix] = dict(view=p["view_deg"], ring=p["ring"], dark=p["dark"],
                                                    ring_diff=p["ring_diff"], digit_diff=p["digit_diff"],
                                                    ring_sides=p["ring_sides"])
        print(json.dumps(summaries, indent=1, ensure_ascii=False))
        if args.json:
            json.dump(summaries, open(args.json, "w"), indent=1)
        return
    cdir = os.path.join(args.data, args.scenario)
    gt = json.load(open(os.path.join(cdir, "gt.json")))
    fr = gt["frames"][args.frame]
    img = cv2.imread(os.path.join(cdir, "frames", fr["file"]))
    res = sample_frame(gt, fr, img, ring, digit_fn)
    print(json.dumps(res, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
