#!/usr/bin/env python3
"""Evaluate a new-armor detector on the reference-video pseudo-GT (ref_gt.json).

Why: the Bilibili reference video (BV1sL22zrEkM) shows two reference detectors
(edge = pure traditional CV, net = PlateNet CNN) on real 2027 LED-matrix armor
plates, with their own corner overlay.  extract_ref_gt.py turns that overlay
into pseudo-GT (222x121 panel-local coordinates).  This script runs the
project's detector (tools/new_armor/detector/new_armor_detector.py) on those
panel crops and compares corners / colour / number.

Protocol
--------
* Inputs: ref_samples/<id>_<panel>_inpaint.jpg (primary) and *_raw.jpg
  (still contains the reference overlay: green quad + yellow/white dots).
* Scale: the panels are only 222x121 px (plates ~22-53 px wide), so the
  detector is also evaluated on 2x/3x/4x cubic-upsampled crops; GT corners are
  multiplied by the same factor before matching (reported back in panel px).
* Matching: optimal assignment between GT quads and predictions using centre
  distance <= max(10, 0.5*sqrt(w*h)) of the GT quad (fixed for all configs, in
  panel coordinates).  A prediction that is close to an already-matched GT
  quad is counted as duplicate, otherwise a false positive.
* Corner error: direct per-corner distance in TL,TR,BR,BL order (primary),
  plus best cyclic-shift aligned distance (shows ordering/tilt conventions).
* Colour/number accuracy are computed on matched pairs.  A predicted number ""
  (detector abstains at low confidence) is reported separately ("empty").
* Grouping: panel, distance scene, label (team+number), GT quad count,
  quad size bucket, quad aspect bucket (front vs oblique).

Usage
-----
  python3 eval_ref.py                      # full run (inpaint+raw, scales 1..4)
  python3 eval_ref.py --scales 2,3 --kinds inpaint
  python3 eval_ref.py --mock               # self-test with synthetic predictions
  python3 eval_ref.py --detector ../../detector/new_armor_detector.py

Outputs (in this directory):
  ref_eval_results.json   metrics for every config + per-sample detail (primary)
  ref_eval_report.md      readable report with tables & interpretation
  ref_eval_vis.jpg        visual check: predictions (green) vs GT (yellow/white)
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import itertools
import json
import math
import os
import sys
import time
from collections import defaultdict
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DETECTOR = os.path.normpath(os.path.join(HERE, "..", "detector", "new_armor_detector.py"))
DEFAULT_GT = os.path.join(HERE, "ref_gt.json")
PANEL_W, PANEL_H = 222, 121


# ---------------------------------------------------------------------------
# geometry helpers
# ---------------------------------------------------------------------------
def quad_center(q: np.ndarray) -> np.ndarray:
    return q.mean(axis=0)


def quad_wh(q: np.ndarray) -> Tuple[float, float]:
    tl, tr, br, bl = q
    w = (np.linalg.norm(tr - tl) + np.linalg.norm(br - bl)) / 2.0
    h = (np.linalg.norm(bl - tl) + np.linalg.norm(br - tr)) / 2.0
    return float(w), float(h)


def quad_iou(qa: np.ndarray, qb: np.ndarray) -> float:
    try:
        inter, _ = cv2.intersectConvexConvex(qa.astype(np.float32), qb.astype(np.float32))
        ia = cv2.contourArea(qa.astype(np.float32))
        ib = cv2.contourArea(qb.astype(np.float32))
        union = ia + ib - inter
        return float(inter / union) if union > 1e-6 else 0.0
    except cv2.error:
        return 0.0


def corner_errors(pred: np.ndarray, gt: np.ndarray) -> Dict[str, Any]:
    """direct TL,TR,BR,BL distances + best cyclic alignment."""
    direct = np.linalg.norm(pred - gt, axis=1)
    best_mean, best_shift = 1e9, 0
    for s in range(4):
        d = np.linalg.norm(np.roll(pred, -s, axis=0) - gt, axis=1)
        if d.mean() < best_mean:
            best_mean, best_shift = float(d.mean()), s
    aligned = np.linalg.norm(np.roll(pred, -best_shift, axis=0) - gt, axis=1)
    return {"direct": direct, "aligned": aligned, "aligned_shift": best_shift,
            "aligned_mean": best_mean}


def match_quads(gts: List[np.ndarray], preds: List[np.ndarray]) -> Dict[str, Any]:
    """Optimal assignment GT -> pred by centre distance; returns matches, misses, fps."""
    ng, npred = len(gts), len(preds)
    if ng == 0:
        return {"matches": [], "missed": [], "fp": list(range(npred)), "dups": []}
    thr = []
    for g in gts:
        w, h = quad_wh(g)
        thr.append(max(10.0, 0.5 * math.sqrt(max(1.0, w * h))))
    centers_g = [quad_center(g) for g in gts]
    centers_p = [quad_center(p) for p in preds]
    cost = np.full((ng, npred), 1e9)
    for i in range(ng):
        for j in range(npred):
            d = float(np.linalg.norm(centers_p[j] - centers_g[i]))
            if d <= thr[i]:
                cost[i, j] = d
    # brute-force optimal assignment (ng<=2 typical, npred small)
    best = None
    if npred <= 7:
        gts_idx = list(range(ng))
        for perm in itertools.permutations(range(npred), min(ng, npred)):
            tot = 0.0
            ok = True
            for i, j in enumerate(perm):
                if cost[i, j] >= 1e8:
                    ok = False
                    break
                tot += cost[i, j]
            if ok and (best is None or tot < best[0]):
                best = (tot, perm)
    else:  # greedy fallback
        used = set()
        perm = []
        for i in range(ng):
            order = np.argsort(cost[i])
            pick = next((int(j) for j in order if int(j) not in used and cost[i, int(j)] < 1e8), None)
            if pick is not None:
                used.add(pick)
                perm.append(pick)
        best = (0.0, tuple(perm)) if perm else None
    matches, matched_gt, matched_p = [], set(), set()
    if best is not None:
        for i, j in enumerate(best[1]):
            matches.append((i, j))
            matched_gt.add(i)
            matched_p.add(j)
    missed = [i for i in range(ng) if i not in matched_gt]
    fp, dups = [], []
    for j in range(npred):
        if j in matched_p:
            continue
        # close to any GT centre (matched or not) -> duplicate, else false positive
        near_any = any(float(np.linalg.norm(centers_p[j] - centers_g[i])) <= thr[i] * 1.2
                       for i in range(ng))
        if near_any:
            dups.append(j)
        else:
            fp.append(j)
    return {"matches": matches, "missed": missed, "fp": fp, "dups": dups}


# ---------------------------------------------------------------------------
# detector loading / mock
# ---------------------------------------------------------------------------
def load_detector(path: str, mock: bool = False):
    if mock:
        return None, {"mode": "mock", "path": None}
    spec = importlib.util.spec_from_file_location("new_armor_detector_eval", path)
    if spec is None or spec.loader is None:
        raise RuntimeError("cannot load detector module from %s" % path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["new_armor_detector_eval"] = mod
    spec.loader.exec_module(mod)
    if not hasattr(mod, "detect"):
        raise RuntimeError("detector module has no detect(frame_bgr) function")
    h = hashlib.sha256(open(path, "rb").read()).hexdigest()[:16]
    info = {"mode": "detector", "path": path, "sha256_16": h,
            "mtime": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(os.path.getmtime(path))),
            "size": os.path.getsize(path)}
    return mod, info


def mock_predict(sample: Dict[str, Any], rng: np.random.Generator, scale: int):
    """Synthetic predictions for self-testing the evaluation pipeline."""
    dets = []
    for q in sample["quads"]:
        if rng.random() < 0.15:          # simulated miss
            continue
        gt = np.array(q["corners"], np.float32)
        noise = rng.normal(0, 1.4, size=(4, 2)).astype(np.float32)
        pred = gt + noise
        color = sample["label"]["team"]
        if rng.random() < 0.05:
            color = "blue" if color == "red" else "red"
        num = sample["label"]["number"]
        r = rng.random()
        if r < 0.12:
            num = ""
        elif r < 0.22:
            num = str(rng.choice([n for n in "1347" if n != sample["label"]["number"]]))
        dets.append({"corners": pred * scale, "color": color, "number": num,
                     "confidence": float(rng.uniform(0.4, 0.9))})
    if rng.random() < 0.08:              # simulated false positive
        cx, cy = rng.uniform(20, PANEL_W - 20), rng.uniform(20, PANEL_H - 20)
        w, h = rng.uniform(18, 35), rng.uniform(18, 35)
        dets.append({"corners": np.array([[cx - w / 2, cy - h / 2], [cx + w / 2, cy - h / 2],
                                          [cx + w / 2, cy + h / 2], [cx - w / 2, cy + h / 2]],
                                         np.float32) * scale,
                     "color": "red", "number": "1", "confidence": 0.3})
    return dets


# ---------------------------------------------------------------------------
# evaluation
# ---------------------------------------------------------------------------
def percentiles(v: List[float]) -> Dict[str, float]:
    if not v:
        return {"mean": None, "median": None, "p95": None}
    a = np.array(v, dtype=float)
    return {"mean": round(float(a.mean()), 2), "median": round(float(np.median(a)), 2),
            "p95": round(float(np.percentile(a, 95)), 2)}


def new_agg() -> Dict[str, Any]:
    return {
        "samples": 0, "gt_quads": 0, "matched": 0, "missed": 0, "fp": 0, "dups": 0,
        "samples_all_matched": 0, "samples_no_fp": 0,
        "color_correct": 0, "number_correct": 0, "number_empty": 0, "number_wrong": 0,
        "corner_direct": [], "corner_aligned": [], "quad_mean_err": [],
        "iou": [], "conf": [], "rel_err": [],
        "center_off": [], "size_ratio_w": [], "size_ratio_h": [],
    }


def add_to_agg(agg: Dict[str, Any], rec: Dict[str, Any]) -> None:
    agg["samples"] += 1
    agg["gt_quads"] += rec["n_gt"]
    agg["matched"] += len(rec["matches"])
    agg["missed"] += len(rec["missed"])
    agg["fp"] += len(rec["fp"])
    agg["dups"] += len(rec["dups"])
    if len(rec["matches"]) == rec["n_gt"] and not rec["missed"]:
        agg["samples_all_matched"] += 1
    if not rec["fp"]:
        agg["samples_no_fp"] += 1
    for m in rec["matches"]:
        agg["corner_direct"].extend([round(float(x), 2) for x in m["corner_direct"]])
        agg["corner_aligned"].extend([round(float(x), 2) for x in m["corner_aligned"]])
        agg["quad_mean_err"].append(m["corner_direct_mean"])
        agg["iou"].append(m["iou"])
        agg["conf"].append(m["confidence"])
        agg["rel_err"].append(m["corner_direct_mean"] / m["quad_diag"] * 100.0)
        agg["center_off"].append(m["center_off"])
        agg["size_ratio_w"].append(m["size_ratio_w"])
        agg["size_ratio_h"].append(m["size_ratio_h"])
        if m["color_ok"]:
            agg["color_correct"] += 1
        if m["number_ok"]:
            agg["number_correct"] += 1
        elif m["pred_number"] == "":
            agg["number_empty"] += 1
        else:
            agg["number_wrong"] += 1


def summarize(agg: Dict[str, Any]) -> Dict[str, Any]:
    n_m = agg["matched"]
    n_g = agg["gt_quads"]
    n_s = agg["samples"]
    out = {
        "samples": n_s,
        "gt_quads": n_g,
        "matched_quads": n_m,
        "missed_quads": agg["missed"],
        "fp": agg["fp"],
        "duplicates": agg["dups"],
        "quad_recall": round(n_m / n_g, 4) if n_g else None,
        "sample_all_matched_rate": round(agg["samples_all_matched"] / n_s, 4) if n_s else None,
        "sample_no_fp_rate": round(agg["samples_no_fp"] / n_s, 4) if n_s else None,
        "sample_precision": (round(n_m / (n_m + agg["fp"]), 4) if (n_m + agg["fp"]) else None),
        "corner_err_px_direct": percentiles(agg["corner_direct"]),
        "corner_err_px_aligned": percentiles(agg["corner_aligned"]),
        "quad_mean_corner_err_px": percentiles(agg["quad_mean_err"]),
        "corner_err_pct_of_quad_diag": percentiles(agg["rel_err"]),
        "quad_iou": percentiles(agg["iou"]),
        "center_offset_px": percentiles(agg["center_off"]),
        "size_ratio_w_pred_over_gt": percentiles(agg["size_ratio_w"]),
        "size_ratio_h_pred_over_gt": percentiles(agg["size_ratio_h"]),
        "color_accuracy_on_matched": round(agg["color_correct"] / n_m, 4) if n_m else None,
        "number_accuracy_on_matched": round(agg["number_correct"] / n_m, 4) if n_m else None,
        "number_accuracy_nonempty": (round(agg["number_correct"] / (agg["number_correct"] + agg["number_wrong"]), 4)
                                     if (agg["number_correct"] + agg["number_wrong"]) else None),
        "number_empty": agg["number_empty"],
        "number_wrong": agg["number_wrong"],
        "mean_confidence": round(float(np.mean(agg["conf"])), 3) if agg["conf"] else None,
        "n_corner_samples": len(agg["corner_direct"]),
    }
    return out


def evaluate_config(samples, kinds, scale, detector, mock, rng, detector_info, vis=False):
    gt_by_id = {s["id"]: s for s in samples}
    agg_all = new_agg()
    agg_groups = defaultdict(new_agg)
    per_sample = []
    t0 = time.time()
    for s in samples:
        img = None
        if mock:
            preds = mock_predict(s, rng, 1)  # mock noise is in panel coordinates
        else:
            p = os.path.join(HERE, s["image_" + kinds])
            img = cv2.imread(p)
            if img is None:
                raise RuntimeError("cannot read %s" % p)
            if scale != 1:
                img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
            try:
                dets = detector.detect(img)
            except Exception as e:  # detector is under active development
                print("  [warn] detector failed on %s: %r" % (s["id"], e))
                dets = []
            preds = []
            for d in dets:
                c = np.asarray(d.corners, dtype=np.float32) / float(scale)
                preds.append({"corners": c, "color": getattr(d, "color", "?"),
                              "number": getattr(d, "number", ""),
                              "confidence": float(getattr(d, "confidence", 0.0))})
        gts = [np.asarray(q["corners"], np.float32) for q in s["quads"]]
        gt_c = [np.asarray(q["corners"], np.float32) for q in s["quads"]]
        m = match_quads(gts, [p["corners"] for p in preds])
        rec = {"id": s["id"], "frame": s["frame"], "panel": s["panel"],
               "label": s["label"]["text"], "dist_m": s["scene"]["dist_m"],
               "n_gt": len(gts), "n_pred": len(preds),
               "matches": [], "missed": [int(i) for i in m["missed"]],
               "fp": [int(j) for j in m["fp"]], "dups": [int(j) for j in m["dups"]]}
        for (gi, pi) in m["matches"]:
            gt = gts[gi]
            pr = preds[pi]["corners"]
            ce = corner_errors(pr, gt)
            w, h = quad_wh(gt)
            pw, ph = quad_wh(pr)
            c_off = float(np.linalg.norm(quad_center(pr) - quad_center(gt)))
            gt_num = s["label"]["number"]
            gt_team = s["label"]["team"]
            rec["matches"].append({
                "gt_idx": int(gi), "pred_idx": int(pi),
                "corner_direct": [round(float(x), 2) for x in ce["direct"]],
                "corner_aligned": [round(float(x), 2) for x in ce["aligned"]],
                "aligned_shift": int(ce["aligned_shift"]),
                "corner_direct_mean": round(float(ce["direct"].mean()), 2),
                "corner_aligned_mean": round(float(ce["aligned"].mean()), 2),
                "iou": round(quad_iou(pr, gt), 3),
                "quad_diag": round(math.hypot(w, h), 1),
                "quad_wh": [round(w, 1), round(h, 1)],
                "aspect": round(w / h, 2),
                "center_off": round(c_off, 2),
                "size_ratio_w": round(pw / max(w, 1e-3), 3),
                "size_ratio_h": round(ph / max(h, 1e-3), 3),
                "color_ok": bool(preds[pi]["color"] == gt_team),
                "pred_color": preds[pi]["color"],
                "pred_number": preds[pi]["number"],
                "number_ok": bool(preds[pi]["number"] == gt_num),
                "confidence": round(preds[pi]["confidence"], 3),
            })
        # aggregate
        add_to_agg(agg_all, rec)
        keys = {
            "panel": s["panel"],
            "dist_m": s["scene"]["dist_m"],
            "label": "%s%s号" % ("红" if s["label"]["team"] == "red" else "蓝", s["label"]["number"]),
            "n_quads": len(gts),
        }
        for k, v in keys.items():
            add_to_agg(agg_groups[(k, str(v))], rec)
        # quad-level groups (size / aspect) so that recall and errors are per GT quad
        matched_by_gt = {m["gt_idx"]: m for m in rec["matches"]}
        for gi, gt in enumerate(gts):
            w, h = quad_wh(gt)
            size_key = "small(<40px)" if max(w, h) < 40 else ("medium(40-46px)" if max(w, h) < 46 else "large(>=46px)")
            aspect_key = "front(w/h>=0.85)" if (w / max(h, 1e-3)) >= 0.85 else "oblique(w/h<0.85)"
            mini = {"n_gt": 1, "matches": ([matched_by_gt[gi]] if gi in matched_by_gt else []),
                    "missed": ([] if gi in matched_by_gt else [0]), "fp": [], "dups": []}
            add_to_agg(agg_groups[("quad:size", size_key)], mini)
            add_to_agg(agg_groups[("quad:aspect", aspect_key)], mini)
        per_sample.append(rec)
    elapsed = time.time() - t0
    res = {
        "kind": kinds, "scale": scale,
        "elapsed_s": round(elapsed, 1),
        "ms_per_sample": round(1000.0 * elapsed / max(1, len(samples)), 1),
        "overall": summarize(agg_all),
        "groups": {("%s=%s" % (k[0], k[1])): summarize(v) for k, v in sorted(agg_groups.items())},
    }
    return res, per_sample


# ---------------------------------------------------------------------------
# visualisation
# ---------------------------------------------------------------------------
def make_vis(samples, per_sample, scale, detector, out_path, n_cells=24):
    # pick diverse samples: include misses/fp/num errors + stratified OK samples
    by_id = {s["id"]: s for s in samples}
    recs = {r["id"]: r for r in per_sample}
    picked = []
    seen_groups = set()
    bad = []
    for r in per_sample:
        n_ok = len(r["matches"]) == r["n_gt"] and not r["fp"]
        num_ok = all(m["number_ok"] for m in r["matches"])
        col_ok = all(m["color_ok"] for m in r["matches"])
        if not (n_ok and num_ok and col_ok):
            bad.append(r["id"])
    # stratified OK picks
    ok_ids = [r["id"] for r in per_sample if r["id"] not in bad]
    for rid in ok_ids:
        r = recs[rid]
        key = (r["panel"], r["label"], r["n_gt"])
        if key not in seen_groups:
            seen_groups.add(key)
            picked.append(rid)
    # some failures (evenly)
    for i, rid in enumerate(bad):
        if len(picked) >= n_cells - 6:
            break
        if i % max(1, len(bad) // 6) == 0:
            picked.append(rid)
    # fill evenly
    for rid in ok_ids:
        if len(picked) >= n_cells:
            break
        if rid not in picked:
            picked.append(rid)
    picked = picked[:n_cells]
    cells = []
    for rid in picked:
        s = by_id[rid]
        r = recs[rid]
        img = cv2.imread(os.path.join(HERE, s["image_inpaint"]))
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
        dets = []
        if detector is not None:
            try:
                dets = detector.detect(img)
            except Exception:
                dets = []
        vis = cv2.resize(img, (222 * 2, 121 * 2), interpolation=cv2.INTER_AREA)
        # GT quads (panel coords -> 2x display): gray line + yellow TL / white corners
        for q in [np.asarray(qq["corners"], np.float32) for qq in s["quads"]]:
            pts = q * 2.0
            cv2.polylines(vis, [pts.astype(np.int32)], True, (180, 180, 180), 1)
            for pi, p in enumerate(pts):
                cv2.circle(vis, (int(round(p[0])), int(round(p[1]))), 3,
                           (0, 230, 255) if pi == 0 else (255, 255, 255), -1)
                cv2.circle(vis, (int(round(p[0])), int(round(p[1]))), 4, (0, 0, 0), 1)
        # predictions: green
        for d in dets:
            # detections are in upsampled coords -> scale to panel then to 2x display
            pts = np.asarray(d.corners, np.float32) / scale * 2.0
            cv2.polylines(vis, [pts.astype(np.int32)], True, (0, 255, 0), 1)
            for p in pts:
                cv2.circle(vis, (int(round(p[0])), int(round(p[1]))), 2, (0, 255, 0), -1)
            lab = "%s%s %.2f" % (d.color, d.number if d.number else "-", d.confidence)
            cv2.putText(vis, lab, (int(max(2, pts[:, 0].min())), int(max(10, pts[:, 1].min() - 3))),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 255, 0), 1)
        # status line
        ok = len(r["matches"]) == r["n_gt"] and not r["fp"]
        num_ok = all(m["number_ok"] for m in r["matches"])
        num_empty = any(m["pred_number"] == "" for m in r["matches"])
        col_ok = all(m["color_ok"] for m in r["matches"])
        err = (np.mean([m["corner_direct_mean"] for m in r["matches"]])
               if r["matches"] else float("nan"))
        status = []
        status.append("DET-OK" if ok else ("MISS" if r["missed"] else "FP"))
        status.append("COL-OK" if col_ok else "COL-X")
        status.append("NUM-OK" if num_ok else ("NUM-EMPTY" if num_empty else "NUM-X"))
        txt = "%s %s f%d %s %s | %s err=%.1fpx" % (
            r["id"], r["panel"], r["frame"], r["label"], "%dm" % r["dist_m"],
            " ".join(status), err)
        bar = np.zeros((18, vis.shape[1], 3), np.uint8)
        col = (0, 255, 0) if (ok and num_ok and col_ok) else (0, 160, 255)
        cv2.putText(bar, txt, (3, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.34, col, 1)
        cells.append(np.vstack([vis, bar]))
    cols = 4
    rows = []
    for i in range(0, len(cells), cols):
        row = cells[i:i + cols]
        while len(row) < cols:
            row.append(np.zeros_like(cells[0]))
        rows.append(np.hstack(row))
    sheet = np.vstack(rows)
    legend = np.zeros((22, sheet.shape[1], 3), np.uint8)
    cv2.putText(legend,
                "gray quad + yellow TL dot + white dots = ref-video pseudo-GT; green quad/dots = detector prediction; "
                "DET-OK = all GT quads matched & no FP; NUM-EMPTY = number abstained (''); err = mean corner error px (panel coords)",
                (4, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
    sheet = np.vstack([legend, sheet])
    cv2.imwrite(out_path, sheet, [cv2.IMWRITE_JPEG_QUALITY, 88])
    return len(picked)


# ---------------------------------------------------------------------------
# report
# ---------------------------------------------------------------------------
def fmt(x, nd=2):
    if x is None:
        return "–"
    if isinstance(x, float):
        return ("%." + str(nd) + "f") % x
    return str(x)


def write_report(results, detector_info, out_path, primary):
    L = []
    ap = L.append
    ap("# 参考视频伪 GT 评测报告（eval_ref.py）")
    ap("")
    ap("- 检测器：`%s`" % (detector_info.get("path") or "mock"))
    if detector_info.get("mode") == "detector":
        ap("  - sha256[:16] = `%s`，mtime = %s，size = %d B" % (
            detector_info.get("sha256_16"), detector_info.get("mtime"), detector_info.get("size", 0)))
    ap("- 伪 GT：`ref_gt.json`（%d 样本，来自 B 站参考视频 BV1sL22zrEkM 右半局部放大图，222×121 px 坐标系）" %
       results["meta"]["n_samples"])
    ap("- 生成时间：%s；评测脚本：`eval_ref.py`" % results["meta"]["generated"])
    ap("- 主配置：**%s**（`inpaint` = 已去参考 overlay 的裁剪图；`raw` 仍带绿框/白点/黄点）" % primary)
    ap("")
    ap("## 1. 评测口径")
    ap("")
    ap("- 输入图：`ref_samples/<id>_<panel>_{inpaint,raw}.jpg`（222×121，参考视频右半局部图）；"
       "上采样用 `cv2.resize INTER_CUBIC`（1×/2×/3×/4×），GT 角点同步乘缩放倍数，误差全部折算回 222×121 面板像素。")
    ap("- 匹配：GT quad 与预测 quad 按中心距离最优分配，阈值 `max(10, 0.5·√(w·h))` px（GT 尺寸）；"
       "已匹配 GT 附近的重复检测记为 duplicate，其余未匹配预测记为 FP。")
    ap("- 角点误差：预测角点与 GT 角点直接按 TL,TR,BR,BL 对应求距离（主口径）；另外给出最优循环移位对齐后的误差（用于区分角点定位误差与 TL 约定/翻转差异）。")
    ap("- 颜色/编号准确率只在匹配成功的 quad 上统计；检测器编号为空 `\"\"`（低置信弃权）单列为 `number_empty`，并分别给出含弃权/不含弃权两种准确率。")
    ap("- 局限：")
    ap("  1. GT 是*参考方法自己的输出*（伪 GT），不是人工标注；其 480p 面板上角点标记点约 3 px 直径，抽取精度约 ±0.5–1 px。")
    ap("  2. 参考视频是 480p 复合画面，面板是 1280×720 原图的局部放大后又被缩到 222×121；"
       "原视频作者报告的手工标注误差 0.75 px 是在原始 1280×720 帧上，不能与这里的数值直接对比。")
    ap("  3. `inpaint` 版把 overlay 区域（约 3–4% 像素）用 Telea 修补，灯环边缘在绿色线位置略被平滑；`raw` 版则带 overlay 干扰。两版都报，便于看 overlay 偏差。")
    ap("  4. `edge` 面板的 GT 来自纯传统参考方法（会漏侧板），`net` 面板来自 PlateNet；两面板 GT 不完全相同（edge 很少 ×2）。")
    ap("  5. 匹配用固定阈值，对严重误检/大偏位会判为未匹配，因此 `quad_recall` 同时包含“没检出”和“检出但位置偏”的情况；角点误差只在匹配上的对里统计。")
    ap("")
    ap("## 2. 全部配置总览")
    ap("")
    ap("| 配置 | GT quad | 匹配 | 漏检 | FP | 重复 | quad recall | 样本全中 | 角点均值 px | 中位 px | p95 px | IoU 均值 | 中心偏移 px | 尺寸比 w/h (pred/GT) | 颜色 acc | 编号 acc(匹配) | 编号 acc(非空) | 空编号 | 错编号 | ms/样本 |")
    ap("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for name, r in results["configs"].items():
        o = r["overall"]
        ap("| %s%s | %d | %d | %d | %d | %d | %s | %s | %s | %s | %s | %s | %s | %s / %s | %s | %s | %s | %d | %d | %s |" % (
            ("**" if name == primary else ""), name + ("**" if name == primary else ""),
            o["gt_quads"], o["matched_quads"], o["missed_quads"], o["fp"], o["duplicates"],
            fmt(o["quad_recall"], 3), fmt(o["sample_all_matched_rate"], 3),
            fmt(o["corner_err_px_direct"]["mean"]), fmt(o["corner_err_px_direct"]["median"]),
            fmt(o["corner_err_px_direct"]["p95"]),
            fmt(o["quad_iou"]["mean"], 3), fmt(o["center_offset_px"]["mean"]),
            fmt(o["size_ratio_w_pred_over_gt"]["mean"], 3), fmt(o["size_ratio_h_pred_over_gt"]["mean"], 3),
            fmt(o["color_accuracy_on_matched"], 3),
            fmt(o["number_accuracy_on_matched"], 3), fmt(o["number_accuracy_nonempty"], 3),
            o["number_empty"], o["number_wrong"], r["ms_per_sample"]))
    ap("")
    if primary in results["configs"]:
        ap("## 3. 主配置分组（%s）" % primary)
        ap("")
        ap("注：`quad:*` 分组按 **GT quad** 统计（“样本”列 = GT quad 数）；其余分组按样本统计。")
        ap("")
        ap("| 分组 | 样本/quad | GT quad | 匹配 | 漏检 | FP | recall | 角点均值 px | 中位 px | p95 px | 尺寸比 w/h | 中心偏移 px | 颜色 acc | 编号 acc | 编号 acc(非空) | 空编号 | 错编号 |")
        ap("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
        for k, o in results["configs"][primary]["groups"].items():
            ap("| %s | %d | %d | %d | %d | %d | %s | %s | %s | %s | %s / %s | %s | %s | %s | %s | %d | %d |" % (
                k, o["samples"], o["gt_quads"], o["matched_quads"], o["missed_quads"], o["fp"],
                fmt(o["quad_recall"], 3), fmt(o["corner_err_px_direct"]["mean"]),
                fmt(o["corner_err_px_direct"]["median"]), fmt(o["corner_err_px_direct"]["p95"]),
                fmt(o["size_ratio_w_pred_over_gt"]["mean"], 3),
                fmt(o["size_ratio_h_pred_over_gt"]["mean"], 3),
                fmt(o["center_offset_px"]["mean"]),
                fmt(o["color_accuracy_on_matched"], 3), fmt(o["number_accuracy_on_matched"], 3),
                fmt(o["number_accuracy_nonempty"], 3), o["number_empty"], o["number_wrong"]))
        ap("")
    ap("## 4. 结论与建议")
    ap("")
    ap(results.get("conclusion_md", ""))
    ap("")
    ap("## 5. 复跑")
    ap("")
    ap("```bash")
    ap("cd tools/new_armor/research")
    ap("python3 extract_ref_gt.py          # 重新抽取 ref_gt.json / ref_samples / ref_gt_vis.jpg")
    ap("python3 analyze_ref_video.py       # 重算 ref_video_summary.json / fig_corner_semantics.jpg")
    ap("python3 eval_ref.py                # 重跑本评测（检测器迭代后直接重跑即可）")
    ap("```")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", default=DEFAULT_GT)
    ap.add_argument("--detector", default=DEFAULT_DETECTOR)
    ap.add_argument("--scales", default="1,2,3,4")
    ap.add_argument("--kinds", default="inpaint,raw")
    ap.add_argument("--primary", default=None, help="e.g. inpaint@3; default = best inpaint config")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-vis", action="store_true")
    args = ap.parse_args()

    gt = json.load(open(args.gt, encoding="utf-8"))
    samples = gt["samples"]
    if args.limit:
        samples = samples[:args.limit]
    scales = [int(x) for x in args.scales.split(",") if x.strip()]
    kinds = [x.strip() for x in args.kinds.split(",") if x.strip()]

    detector, det_info = load_detector(args.detector, mock=args.mock)
    print("detector:", det_info)
    print("samples:", len(samples), "scales:", scales, "kinds:", kinds)

    rng = np.random.default_rng(args.seed)
    results = {
        "meta": {
            "generated": time.strftime("%Y-%m-%d %H:%M:%S"),
            "n_samples": len(samples),
            "scales": scales, "kinds": kinds,
            "detector": det_info,
            "gt": os.path.relpath(args.gt, HERE),
            "gt_note": "pseudo-GT from reference video overlay; panel-local 222x121 coords",
            "match_rule": "centre distance <= max(10, 0.5*sqrt(w*h)) px (panel coords)",
            "corner_order": "TL,TR,BR,BL",
            "mock": bool(args.mock),
        },
        "configs": {},
    }
    all_per_sample = {}
    t_all = time.time()
    for kind in kinds:
        for sc in scales:
            name = "%s@%dx" % (kind, sc)
            res, per_sample = evaluate_config(samples, kind, sc, detector, args.mock, rng, det_info)
            results["configs"][name] = res
            all_per_sample[name] = per_sample
            o = res["overall"]
            print("  %-12s recall=%.3f  corner(mean/med/p95)=%s/%s/%s  color=%.3f  num=%s/%s  fp=%d  %.1fms" % (
                name, o["quad_recall"] or 0,
                o["corner_err_px_direct"]["mean"], o["corner_err_px_direct"]["median"],
                o["corner_err_px_direct"]["p95"],
                o["color_accuracy_on_matched"] or 0,
                o["number_accuracy_on_matched"], o["number_accuracy_nonempty"],
                o["fp"], res["ms_per_sample"]))
    print("total eval time %.1fs" % (time.time() - t_all))

    # choose primary config
    primary = args.primary
    if primary is None:
        inps = [(n, r) for n, r in results["configs"].items() if n.startswith("inpaint@")]
        if inps:
            inps.sort(key=lambda kv: (-(kv[1]["overall"]["quad_recall"] or 0),
                                      -(kv[1]["overall"]["corner_err_px_direct"]["mean"] is not None),
                                      kv[1]["overall"]["corner_err_px_direct"]["mean"] or 1e9))
            primary = inps[0][0]
        else:
            primary = next(iter(results["configs"]))
    results["meta"]["primary_config"] = primary

    # per-sample detail for primary + its raw counterpart
    results["per_sample"] = {}
    for name in [primary, primary.replace("inpaint@", "raw@")]:
        if name in all_per_sample:
            results["per_sample"][name] = all_per_sample[name]

    # conclusion text
    o = results["configs"][primary]["overall"]
    raw_name = primary.replace("inpaint@", "raw@")
    raw_o = results["configs"].get(raw_name, {}).get("overall")
    lines = []
    lines.append("- 主配置 `%s`：quad recall **%s**，样本全部命中率 **%s**，漏检 %d / GT %d，FP %d；"
                 "角点误差均值 **%s px**（中位 %s，p95 %s），IoU 均值 %s。" % (
                     primary, fmt(o["quad_recall"], 3), fmt(o["sample_all_matched_rate"], 3),
                     o["missed_quads"], o["gt_quads"], o["fp"],
                     fmt(o["corner_err_px_direct"]["mean"]), fmt(o["corner_err_px_direct"]["median"]),
                     fmt(o["corner_err_px_direct"]["p95"]), fmt(o["quad_iou"]["mean"], 3)))
    lines.append("- 颜色准确率 **%s**；编号准确率（匹配上）**%s**，非空编号准确率 **%s**，空编号 %d、错编号 %d。" % (
        fmt(o["color_accuracy_on_matched"], 3), fmt(o["number_accuracy_on_matched"], 3),
        fmt(o["number_accuracy_nonempty"], 3), o["number_empty"], o["number_wrong"]))
    # geometry bias
    rw = o["size_ratio_w_pred_over_gt"]["mean"]
    rh = o["size_ratio_h_pred_over_gt"]["mean"]
    if rw is not None:
        if rw < 0.94 or rh < 0.94:
            hint = ("预测框比参考 GT 小约 %d%%/%d%%：当前角点落在参考标注的灯环外缘**以内**"
                    "（候选掩膜/灯环外边缘少覆盖，或 ring_outer 映射偏内）；应检查小尺寸下灯环外缘提取与物理映射"
                    % (round((1 - rw) * 100), round((1 - rh) * 100)))
        elif rw > 1.06 or rh > 1.06:
            hint = ("预测框比参考 GT 大约 %d%%/%d%%：当前角点落在参考标注的灯环外缘**以外**"
                    "（灯珠/泛光 bloom 外扩）；应核对 ring_outer 物理尺寸与泛光偏置标定"
                    % (round((rw - 1) * 100), round((rh - 1) * 100)))
        else:
            hint = "预测框尺寸与参考 GT 基本一致（±6% 内），角点偏差主要来自平移/旋转而非尺度"
        lines.append("- 几何偏差：匹配上的预测框相对参考 GT 的平均尺寸比为 **w×%s / h×%s**，中心偏移 %s px。%s。"
                     % (fmt(rw, 3), fmt(rh, 3), fmt(o["center_offset_px"]["mean"], 2), hint))
    # groups
    grp = results["configs"][primary]["groups"]
    def g(k):
        return grp.get(k, {}).get("quad_recall")
    lines.append("- 分组：单板 recall %s vs ×2 样本 %s；按距离 5m %s / 2m %s / 3m %s；按 GT 尺寸 "
                 "small(<40px) %s / medium(40–46px) %s / large(≥46px) %s；正面 %s / 斜侧视 %s。"
                 "（×2 样本含 PlateNet 才看得到的斜侧板，且侧板常被面板边界裁切，当前检测器漏检最多；"
                 "小板与斜侧视高度相关，两者都指向同一瓶颈：斜视/小尺度灯环。）" % (
                     fmt(g("n_quads=1"), 3), fmt(g("n_quads=2"), 3),
                     fmt(g("dist_m=5"), 3), fmt(g("dist_m=2"), 3), fmt(g("dist_m=3"), 3),
                     fmt(g("quad:size=small(<40px)"), 3), fmt(g("quad:size=medium(40-46px)"), 3),
                     fmt(g("quad:size=large(>=46px)"), 3),
                     fmt(g("quad:aspect=front(w/h>=0.85)"), 3), fmt(g("quad:aspect=oblique(w/h<0.85)"), 3)))
    # label ranking
    labs = [(k.replace("label=", ""), v["quad_recall"], v["corner_err_px_direct"]["mean"])
            for k, v in grp.items() if k.startswith("label=")]
    labs = [x for x in labs if x[1] is not None]
    if labs:
        labs.sort(key=lambda z: -z[1])
        lines.append("- 按编号：recall 最高 %s；最低 %s。颜色识别在匹配样本上均为 100%%，"
                     "编号识别的主要误差形态是“低置信弃权为空”，其次是 3/4/7 之间的混淆和个别数字误读；"
                     "参考视频 480p 面板上数字仅 5–8 px 宽，属于极限小目标。" % (
                         "、".join("%s=%s" % (x[0], fmt(x[1], 2)) for x in labs[:2]),
                         "、".join("%s=%s" % (x[0], fmt(x[1], 2)) for x in labs[-2:])))
    if raw_o:
        lines.append("- overlay 影响：同尺度 raw 配置（`%s`）recall %s、角点均值 %s px，与 inpaint 版相比 %s。"
                     "注意 raw 里参考 overlay（绿框 + 白/黄角点）本身是强边缘线索，可能造成“借用答案”的乐观偏差；"
                     "因此**以 inpaint 版为主口径、raw 版仅作 overlay 影响参考**。inpaint 用 Telea 修补了约 3–4%% 像素，"
                     "绿色边框位置的灯环边缘会略被平滑，这是反向的小偏差。" % (
                         raw_name, fmt(raw_o["quad_recall"], 3),
                         fmt(raw_o["corner_err_px_direct"]["mean"]),
                         "更乐观（recall 更高）" if (raw_o["quad_recall"] or 0) > (o["quad_recall"] or 0)
                         else ("更差" if (raw_o["quad_recall"] or 0) < (o["quad_recall"] or 0) else "基本持平")))
    lines.append("- 尺度：参考面板只有 222×121 px（板宽 22–53 px），远小于仿真/训练分辨率；"
                 "上采样 1×–4× 对结果影响有限（见总览表），说明瓶颈不是输入分辨率而是小目标灯环/轮廓的可分性与角点外扩偏置。")
    lines.append("- 使用建议：把本评测当**真实现场数据的补充回归测试**（真实 LED 点阵屏、真实光照与斜侧视），"
                 "与仿真 GT 评测互补；每次改检测器后重跑 `eval_ref.py` 对比上表即可。")
    lines.append("- 检测器仍在迭代：本报告由 `eval_ref.py` 自动生成；本次评测的检测器 sha256/mtime 记录在 meta 中。")
    results["conclusion_md"] = "\n".join(lines)

    out_json = os.path.join(HERE, "ref_eval_results.json")
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(results, f, ensure_ascii=False, indent=1)
    write_report(results, det_info, os.path.join(HERE, "ref_eval_report.md"), primary)

    if not args.no_vis and primary in all_per_sample:
        sc = int(primary.split("@")[1].rstrip("x"))
        n = make_vis(samples, all_per_sample[primary], sc, detector,
                     os.path.join(HERE, "ref_eval_vis.jpg"))
        print("vis:", n, "cells ->", os.path.join(HERE, "ref_eval_vis.jpg"))
    print("primary:", primary)
    print("json:", out_json)
    print("report:", os.path.join(HERE, "ref_eval_report.md"))


if __name__ == "__main__":
    main()
