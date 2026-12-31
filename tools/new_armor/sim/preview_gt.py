#!/usr/bin/env python3
"""Draw GT overlays (ring_outer green, opening orange, TL yellow) on dataset frames.

  python3 preview_gt.py --data tools/new_armor/sim/data/sample \
      --out tools/new_armor/sim/samples --montage 9
"""
from __future__ import annotations

import argparse
import glob
import json
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CN_COLOR = {"red": "红", "blue": "蓝"}


def draw_gt(img, fr):
    vis = img.copy()
    for p in fr["plates"]:
        uv = np.asarray(p["ring_outer"], dtype=np.int32)
        cv2.polylines(vis, [uv], True, (0, 220, 0), 1, cv2.LINE_AA)
        op = np.asarray(p["opening"], dtype=np.int32)
        cv2.polylines(vis, [op], True, (0, 160, 255), 1, cv2.LINE_AA)
        for k, c in enumerate(uv):
            cv2.circle(vis, (int(c[0]), int(c[1])), 3,
                       (0, 255, 255) if k == 0 else (255, 255, 255), -1, cv2.LINE_AA)
        cx, cy = uv.mean(axis=0).astype(int)
        label = f"{CN_COLOR.get(p.get('color'), '?')} {p.get('number', '?')}  {p['dist_m']:.2f}m  {p['view_deg']:.0f}deg"
        cv2.putText(vis, label, (max(4, cx - 90), max(16, cy - 44)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (0, 255, 0), 1, cv2.LINE_AA)
    for p in fr.get("extreme", []):
        uv = np.asarray(p["ring_outer"], dtype=np.int32)
        cv2.polylines(vis, [uv], True, (140, 140, 140), 1, cv2.LINE_AA)
        cx, cy = uv.mean(axis=0).astype(int)
        cv2.putText(vis, f"ext {p['view_deg']:.0f}deg", (max(4, cx - 30), max(14, cy - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (140, 140, 140), 1, cv2.LINE_AA)
    scen = os.path.basename(os.path.dirname(fr["_path"]))
    cv2.putText(vis, f"{scen}  f{fr['frame']:04d}  t={fr['sim_time']:.2f}s", (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
    return vis


def crop_plate(vis, fr, pad=1.8):
    ps = fr["plates"] or fr.get("extreme", [])
    if not ps:
        return None
    p = max(ps, key=lambda q: q["area_px2"])
    uv = np.asarray(p["ring_outer"])
    c = uv.mean(axis=0)
    half = max(uv[:, 0].max() - uv[:, 0].min(), uv[:, 1].max() - uv[:, 1].min()) * 0.5 * pad
    h, w = vis.shape[:2]
    x0, y0 = int(max(0, c[0] - half)), int(max(0, c[1] - half))
    x1, y1 = int(min(w, c[0] + half)), int(min(h, c[1] + half))
    crop = vis[y0:y1, x0:x1]
    if crop.size == 0:
        return None
    scale = 320.0 / crop.shape[0]
    return cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=os.path.join(HERE, "data", "sample"))
    ap.add_argument("--out", default=os.path.join(HERE, "samples"))
    ap.add_argument("--max", type=int, default=60)
    ap.add_argument("--montage", type=int, default=0, help="build N-thumbnail montage")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    count = 0
    for gtf in sorted(glob.glob(os.path.join(args.data, "*", "gt.json"))):
        gt = json.load(open(gtf))
        scen = gt["scenario"]
        cdir = os.path.dirname(gtf)
        for fr in gt["frames"]:
            if count >= args.max:
                break
            img = cv2.imread(os.path.join(cdir, "frames", fr["file"]))
            if img is None:
                continue
            fr["_path"] = os.path.join(cdir, "frames", fr["file"])
            vis = draw_gt(img, fr)
            name = f"gt_{count:02d}_{scen}_f{fr['frame']:04d}.jpg"
            cv2.imwrite(os.path.join(args.out, name), vis, [cv2.IMWRITE_JPEG_QUALITY, 92])
            crop = crop_plate(vis, fr)
            if crop is not None:
                cv2.imwrite(os.path.join(args.out, name.replace("gt_", "gtzoom_")), crop,
                            [cv2.IMWRITE_JPEG_QUALITY, 92])
            count += 1
    print(f"[preview_gt] wrote {count} overlays -> {args.out}")
    if args.montage:
        # 3x3 montage of representative scenarios (first frame of selected dirs)
        picks = ["n3_blue_2.8m", "n1_red_2.8m", "n4_red_2.8m", "n7_blue_2.8m",
                 "n3_blue_1.3m", "n3_blue_4.8m", "n3_blue_7.3m", "n4_blue_static_57deg",
                 "n1_blue_offaxis_right"]
        tiles = []
        for i, sc in enumerate(picks):
            gtf = os.path.join(args.data, sc, "gt.json")
            if not os.path.exists(gtf):
                continue
            gt = json.load(open(gtf))
            fr = gt["frames"][0]
            img = cv2.imread(os.path.join(args.data, sc, "frames", fr["file"]))
            fr["_path"] = os.path.join(args.data, sc, "frames", fr["file"])
            vis = draw_gt(img, fr)
            # crop around target region for readability
            ps = fr["plates"] or fr["extreme"]
            if ps:
                uv = np.asarray(ps[0]["ring_outer"])
                c = uv.mean(axis=0)
                half = 230
                h, w = vis.shape[:2]
                x0 = int(np.clip(c[0] - half, 0, w - 2 * half))
                y0 = int(np.clip(c[1] - half, 0, h - 2 * half))
                vis = vis[y0:y0 + 2 * half, x0:x0 + 2 * half]
            tiles.append(cv2.resize(vis, (460, 460), interpolation=cv2.INTER_AREA))
        if tiles:
            while len(tiles) % 3:
                tiles.append(np.zeros_like(tiles[0]))
            rows = [np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]
            mont = np.vstack(rows)
            cv2.imwrite(os.path.join(args.out, "montage_gt.jpg"), mont,
                        [cv2.IMWRITE_JPEG_QUALITY, 90])
            print(f"[preview_gt] montage -> {os.path.join(args.out, 'montage_gt.jpg')}")


if __name__ == "__main__":
    main()
