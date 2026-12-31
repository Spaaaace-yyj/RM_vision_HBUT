#!/usr/bin/env python3
"""Convert raw simulator captures into datasets: images + per-frame GT JSON.

Input : raw capture dirs written by run_capture.sh (/tmp/new_armor_sim/raw/<scenario>)
        with frames/frame_XXXX.rgb (raw BGR), meta.jsonl, camera_info.json,
        tf.jsonl, tf_static.json, run_info.json, sim.yaml.
Output: <out>/<scenario>/frames/frame_XXXX.{jpg,png}, gt.json, metadata copies;
        <out>/manifest.json.

Three selection modes:
  --select all       every captured frame (JPEG, for big evaluation sets)
  --select minimal   ~12 frames per scenario, chosen for diversity
                     (frontal / oblique / multi-plate), PNG lossless
  --select sample    up to 2 frames per scenario (best frontal + most oblique), PNG
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gt_geometry import TfLog, compute_frame_gt  # noqa: E402
from scenarios import SCENARIOS, BY_NAME  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_DIR = os.path.join(HERE, "configs")
DEFAULT_RAW_ROOT = "/tmp/new_armor_sim/raw"

CORNER_NOTE = {
    "order": "TL, TR, BR, BL (clockwise, image pixels, zero-based centres)",
    "ring_outer": "primary GT: LED ring outer envelope, tangent rectangle 112.4 x 99.6 mm "
                  "(+-56.2 mm y, +-49.8 mm z) on the screen plane x=+2.5 mm",
    "opening": "inner bezel opening 111 x 96 mm (+-55.5, +-48.0 mm) at the front bezel plane x=+5.0 mm",
    "ring_emissive": "flat emissive LED top faces, 111.5 x 98.7 mm at x=+3.35 mm",
    "brief_112.7x97.4": "BRIEF's approximate ring size (112.7 x 97.4 mm); kept for comparison only",
}


def load_raw(raw_dir: str):
    cfg_path = None
    meta = [json.loads(l) for l in open(os.path.join(raw_dir, "meta.jsonl")) if l.strip()]
    camera_info = json.load(open(os.path.join(raw_dir, "camera_info.json")))
    tflog = TfLog.load(raw_dir)
    return meta, camera_info, tflog


def convert_frame(raw_dir: str, row: dict, out_dir: str, fmt: str, quality: int) -> str:
    raw_path = os.path.join(raw_dir, "frames", row["file"])
    w, h = int(row["width"]), int(row["height"])
    img = None
    if raw_path.endswith((".rgb", ".raw")):
        img = np.fromfile(raw_path, dtype=np.uint8)
        if img.size != w * h * 3:
            raise RuntimeError(f"{raw_path}: bad raw size {img.size} != {w*h*3}")
        img = img.reshape(h, w, 3)  # recorder dumps BGR bytes
        cv2.imwrite(os.path.join(out_dir, "frames", f"frame_{row['index']:04d}.{fmt}"), img,
                    [cv2.IMWRITE_JPEG_QUALITY, quality] if fmt == "jpg" else
                    [cv2.IMWRITE_PNG_COMPRESSION, 3])
    else:
        src = cv2.imread(raw_path, cv2.IMREAD_COLOR)
        cv2.imwrite(os.path.join(out_dir, "frames", f"frame_{row['index']:04d}.{fmt}"), src,
                    [cv2.IMWRITE_JPEG_QUALITY, quality] if fmt == "jpg" else
                    [cv2.IMWRITE_PNG_COMPRESSION, 3])
    return f"frame_{row['index']:04d}.{fmt}"


def plate_stats(gt) -> dict:
    if not gt.plates:
        return {"best_view": None, "max_view": None, "n": 0, "max_area": 0.0}
    views = [p["view_deg"] for p in gt.plates]
    return {"best_view": min(views), "max_view": max(views), "n": len(gt.plates),
            "max_area": max(p["area_px2"] for p in gt.plates)}


def pick_minimal(gts, n=12):
    """Diverse subset: frontal, oblique, multi-plate, then evenly spread."""
    idxs = list(range(len(gts)))
    if len(gts) <= n:
        return idxs
    stats = [plate_stats(g) for g in gts]
    chosen = []
    with_plates = [i for i in idxs if stats[i]["n"] > 0]
    if not with_plates:
        return list(range(n))

    def add(i):
        if i not in chosen:
            chosen.append(i)

    # 1) frame with most visible plates (tie-break: largest plate)
    add(max(with_plates, key=lambda i: (stats[i]["n"], stats[i]["max_area"])))
    # 2) most oblique required plate (cap at 55 deg so it stays realistic)
    obl = [i for i in with_plates if stats[i]["best_view"] is not None]
    add(max(obl, key=lambda i: stats[i]["best_view"]))
    # 3) best frontal
    add(min(obl, key=lambda i: stats[i]["best_view"]))
    # 4) fill evenly spaced
    for k in range(n):
        if len(chosen) >= n:
            break
        add(int(round(k * (len(gts) - 1) / max(1, n - 1))))
    return sorted(chosen[:n])


def pick_sample(gts):
    """Up to two frames: frontal and (if genuinely oblique) most oblique."""
    stats = [plate_stats(g) for g in gts]
    with_plates = [i for i in range(len(gts)) if stats[i]["n"] > 0]
    if not with_plates:
        return [0]
    frontal = min(with_plates, key=lambda i: stats[i]["best_view"])
    oblique = max(with_plates, key=lambda i: stats[i]["best_view"])
    out = [frontal]
    if oblique != frontal and stats[oblique]["max_view"] >= 25.0:
        out.append(oblique)
    return sorted(out)


def build_scenario(name: str, raw_root: str, out_root: str, select: str, fmt: str,
                   quality: int, n_minimal: int, copy_tf: bool) -> dict:
    raw_dir = os.path.join(raw_root, name)
    out_dir = os.path.join(out_root, name)
    if not os.path.exists(os.path.join(raw_dir, "meta.jsonl")):
        raise FileNotFoundError(f"no raw capture for {name} at {raw_dir}")
    cfg = json.load(open(os.path.join(CONFIG_DIR, f"{name}.json")))
    target = cfg["target"]
    meta, camera_info, tflog = load_raw(raw_dir)
    os.makedirs(os.path.join(out_dir, "frames"), exist_ok=True)

    keep = list(range(len(meta)))
    if select == "minimal":
        keep = pick_minimal([compute_frame_gt(raw_dir, m, target, camera_info, tflog) for m in meta],
                            n=n_minimal)
    elif select == "sample":
        keep = pick_sample([compute_frame_gt(raw_dir, m, target, camera_info, tflog) for m in meta])
    keep_set = set(keep)

    frames = []
    for row in meta:
        if row["index"] not in keep_set:
            continue
        gt = compute_frame_gt(raw_dir, row, target, camera_info, tflog)
        for rec in gt.plates + gt.extreme:
            rec["color"] = target["color"]
            rec["number"] = str(target["number"])
        out_name = convert_frame(raw_dir, row, out_dir, fmt, quality)
        j = gt.to_json()
        j["file"] = out_name
        frames.append(j)

    gt_doc = {
        "scenario": name,
        "target": target,
        "tags": cfg.get("tags", {}),
        "dist_m": cfg.get("dist_m"),
        "notes": cfg.get("notes", ""),
        "camera_info": camera_info,
        "camera_frame": "camera_optical_frame",
        "corner_models": CORNER_NOTE,
        "render": {
            "simulator": "rm_auto_aim_sim (unmodified binary, MuJoCo 3.3.7, Xvfb + Mesa llvmpipe, camera_shader=true)",
            "width": camera_info.get("width"), "height": camera_info.get("height"),
            "tf_align": "each frame's /tf nearest to its header.stamp (see camera.tf_align_ms)",
        },
        "frames": frames,
    }
    with open(os.path.join(out_dir, "gt.json"), "w") as f:
        json.dump(gt_doc, f, indent=1)

    # keep provenance next to the images
    for fname in ["camera_info.json", "tf_static.json", "sim.yaml", "run_info.json",
                  "meta.jsonl", "sim_switches.json"]:
        src = os.path.join(raw_dir, fname)
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(out_dir, fname))
    if copy_tf and os.path.exists(os.path.join(raw_dir, "tf.jsonl")):
        shutil.copy2(os.path.join(raw_dir, "tf.jsonl"), os.path.join(out_dir, "tf.jsonl"))

    return {
        "scenario": name, "dir": out_dir, "frames": len(frames),
        "total_captured": len(meta), "target": target, "tags": cfg.get("tags", {}),
        "dist_m": cfg.get("dist_m"), "image_format": fmt,
        "files": [f["file"] for f in frames],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw-root", default=DEFAULT_RAW_ROOT)
    ap.add_argument("--out", required=True)
    ap.add_argument("--scenarios", default="all",
                    help="comma separated scenario names, or 'all'")
    ap.add_argument("--select", choices=["all", "minimal", "sample"], default="all")
    ap.add_argument("--format", choices=["jpg", "png"], default=None)
    ap.add_argument("--jpeg-quality", type=int, default=92)
    ap.add_argument("--n-minimal", type=int, default=12)
    ap.add_argument("--copy-tf", action="store_true")
    args = ap.parse_args()

    fmt = args.format or ("jpg" if args.select == "all" else "png")
    names = [s["name"] for s in SCENARIOS] if args.scenarios == "all" else args.scenarios.split(",")
    os.makedirs(args.out, exist_ok=True)
    manifest_path = os.path.join(args.out, "manifest.json")
    manifest = {"scenarios": {}}
    if os.path.exists(manifest_path):
        try:
            manifest = json.load(open(manifest_path))
            manifest.setdefault("scenarios", {})
        except Exception:
            pass
    ok = 0
    for name in names:
        if name not in BY_NAME:
            print(f"[build] skip unknown scenario {name}")
            continue
        try:
            info = build_scenario(name, args.raw_root, args.out, args.select, fmt,
                                  args.jpeg_quality, args.n_minimal, args.copy_tf)
        except FileNotFoundError as exc:
            print(f"[build] skip {name}: {exc}")
            continue
        manifest["scenarios"][name] = info
        ok += 1
        print(f"[build] {name}: {info['frames']}/{info['total_captured']} frames -> {info['dir']} ({fmt})")
    manifest.update({"selection": args.select, "image_format": fmt,
                     "raw_root": args.raw_root,
                     "corner_primary": "ring_outer (112.4 x 99.6 mm)"})
    with open(manifest_path, "w") as f:
        json.dump(manifest, f, indent=1)
    print(f"[build] wrote {ok} scenarios -> {args.out}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
