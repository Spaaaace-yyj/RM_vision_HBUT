#!/usr/bin/env python3
"""Evaluate the traditional-vision new-armor detector on simulated GT.

Dataset layout (see build_dataset.py): <data>/<scenario>/gt.json + frames/*.png|jpg.
For every frame the detector is called as `detect(frame_bgr)` from
tools/new_armor/detector/new_armor_detector.py (BRIEF interface); detections are
matched to GT plates (ring_outer = primary corner GT), then we report:

  * detection: recall / precision / F1, per-frame all-recalled rate, FP/frame
  * colour & number accuracy on matched detections (plus unknown-number rate)
  * corner error (px): mean / median / p95 / max, per-corner, normalized
  * pose: PnP (IPPE, ring_outer 112.4x99.6 mm model, K from /camera_info)
          distance error (m, %), normal / rotation error (deg), reprojection RMSE
  * timing: detect() mean / median / p95 ms per 1280x1024 frame
  * breakdowns by scenario, group tag, view-angle bin, distance bin, number/colour

Self-test without detector: `--detector mock-gt` (perfect oracle) and
`--detector mock-jitter` (1 px noise + 2% number errors) validate the metrics.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import statistics
import sys
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from gt_geometry import MODELS_3D, inv_tf, tf_matrix, quat_to_R  # noqa: E402

DEFAULT_DATA = "/tmp/new_armor_sim/full"
DEFAULT_DETECTOR = os.path.join(HERE, "..", "detector", "new_armor_detector.py")
DEFAULT_OUT = os.path.join(HERE, "results")

# 3D corner order matches TL, TR, BR, BL in the plate frame (X out, Y right, Z up)
OBJ_RING = MODELS_3D["ring_outer"].astype(np.float64)
OBJ_OPENING = MODELS_3D["opening"].astype(np.float64)


# ---------------------------------------------------------------------------
# detector loading / wrappers
# ---------------------------------------------------------------------------

@dataclass
class Det:
    corners: np.ndarray
    center: tuple
    color: str
    number: str
    confidence: float
    raw: object = None


class MockDetector:
    """Oracle / noisy oracle used to validate the harness itself."""

    def __init__(self, mode="gt", gt_by_file=None, seed=0):
        self.mode = mode
        self.gt_by_file = gt_by_file or {}
        self.rng = np.random.default_rng(seed)

    def set_frame_gt(self, frame_gt):
        self._face = frame_gt

    def detect(self, frame_bgr):
        # frame_gt is injected by the runner for mocks (no image inspection)
        gt = getattr(self, "_cur", None)
        if gt is None:
            return []
        dets = []
        for p in gt["plates"]:
            corners = np.array(p["ring_outer"], dtype=np.float32)
            color, number = p["color"], p["number"]
            if self.mode in ("jitter", "mock-jitter"):
                corners = corners + self.rng.normal(0.0, 1.0, corners.shape).astype(np.float32)
                if self.rng.random() < 0.02:
                    number = ""
                if self.rng.random() < 0.01:
                    color = "red" if color == "blue" else "blue"
            dets.append(Det(corners=corners, center=tuple(corners.mean(axis=0)),
                            color=color, number=number, confidence=0.9))
        return dets


class FileDetector:
    def __init__(self, path):
        if not os.path.exists(path):
            raise FileNotFoundError(
                f"detector module not found: {path}\n"
                f"  (BRIEF interface: tools/new_armor/detector/new_armor_detector.py "
                f"with detect(frame_bgr, **kwargs) -> list[Detection])")
        spec = importlib.util.spec_from_file_location("new_armor_detector", path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules["new_armor_detector"] = mod
        spec.loader.exec_module(mod)
        if not hasattr(mod, "detect"):
            raise AttributeError(f"{path} has no detect() function")
        self.mod = mod
        self.path = path

    def detect(self, frame_bgr):
        out = self.mod.detect(frame_bgr)
        return [to_det(d) for d in (out or [])]


def to_det(d) -> Det:
    corners = np.asarray(getattr(d, "corners"), dtype=np.float32).reshape(4, 2)
    center = getattr(d, "center", None)
    if center is None:
        center = tuple(corners.mean(axis=0))
    color = str(getattr(d, "color", "")).lower()
    if color in ("r", "red", "红"):
        color = "red"
    elif color in ("b", "blue", "蓝"):
        color = "blue"
    number = str(getattr(d, "number", "") or "").strip()
    conf = float(getattr(d, "confidence", 1.0) or 0.0)
    return Det(corners=corners, center=(float(center[0]), float(center[1])),
               color=color, number=number, confidence=conf, raw=d)


# ---------------------------------------------------------------------------
# geometry helpers
# ---------------------------------------------------------------------------

def quad_area(uv) -> float:
    return abs(float(cv2.contourArea(np.asarray(uv, dtype=np.float32))))


def convex_iou(a, b) -> float:
    a = cv2.convexHull(np.asarray(a, dtype=np.float32))
    b = cv2.convexHull(np.asarray(b, dtype=np.float32))
    aa = abs(float(cv2.contourArea(a)))
    ab = abs(float(cv2.contourArea(b)))
    if aa <= 0 or ab <= 0:
        return 0.0
    inter, _ = cv2.intersectConvexConvex(a, b)
    inter = float(inter)
    return inter / (aa + ab - inter + 1e-9)


def cyclic_corner_errors(det_corners, gt_corners):
    """Min mean corner error over the 8 cyclic/reversed corner orderings."""
    best = (1e9, 0, False)
    n = 4
    for reverse in (False, True):
        base = det_corners[::-1] if reverse else det_corners
        for shift in range(n):
            cand = np.roll(base, shift, axis=0)
            e = float(np.mean(np.linalg.norm(cand - gt_corners, axis=1)))
            if e < best[0]:
                best = (e, shift, reverse)
    return best


def reorder_corners(det_corners, shift, reverse):
    base = det_corners[::-1] if reverse else det_corners
    return np.roll(base, shift, axis=0)


def rvec_tvec_to_Rt(rvec, tvec):
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))
    return R, np.asarray(tvec, dtype=np.float64).reshape(3)


def pnp_ring(corners, K, obj=OBJ_RING):
    """Planar PnP with IPPE; returns dict or None."""
    img = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    try:
        n, rvecs, tvecs, reproj = cv2.solvePnPGeneric(
            obj, img, K, None, flags=cv2.SOLVEPNP_IPPE)
    except cv2.error:
        return None
    if not n:
        return None
    best = None
    sols = []
    for k in range(n):
        R, t = rvec_tvec_to_Rt(rvecs[k], tvecs[k])
        proj, _ = cv2.projectPoints(obj, rvecs[k], tvecs[k], K, None)
        rmse = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - img) ** 2, axis=1))))
        sols.append(dict(R=R, t=t, rmse=rmse, dist=float(np.linalg.norm(t))))
        if best is None or rmse < best["rmse"]:
            best = sols[-1]
    best = dict(best)
    best["all"] = sols
    best["solutions"] = len(sols)
    if len(sols) > 1:
        other = sorted(sols, key=lambda s: s["rmse"])[1]
        best["alt_dist"] = other["dist"]
        best["dist_ambiguous"] = abs(other["dist"] - best["dist"]) > 0.1
    return best


def rot_angle_deg(Ra, Rb):
    """Geodesic angle between two rotations (deg)."""
    R = Ra @ Rb.T
    c = (np.trace(R) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


# ---------------------------------------------------------------------------
# matching
# ---------------------------------------------------------------------------

@dataclass
class MatchConfig:
    iou_min: float = 0.25
    # centre distance tolerance as a fraction of sqrt(GT plate area)
    norm_dist_max: float = 0.35
    min_area_px2: float = 120.0


def match_frame(gt_frame, dets, cfg: MatchConfig):
    """Match detections to camera-facing GT plates.

    Returns dict with matches [(gt_rec, required_flag, det_idx, iou, norm_dist)],
    fp indices, fn required plates, optional matched count.
    """
    plates = [dict(p, _required=True) for p in gt_frame["plates"]]
    plates += [dict(p, _required=False) for p in gt_frame.get("extreme", [])]
    pairs = []
    for gi, p in enumerate(plates):
        gt_uv = np.asarray(p["ring_outer"], dtype=np.float32)
        gt_cent = gt_uv.mean(axis=0)
        gsize = math.sqrt(max(1.0, float(p["area_px2"])))
        for di, d in enumerate(dets):
            iou = convex_iou(gt_uv, d.corners)
            dist = float(np.linalg.norm(np.asarray(d.center) - gt_cent))
            nd = dist / gsize
            if iou >= cfg.iou_min or nd <= cfg.norm_dist_max:
                if p["area_px2"] < cfg.min_area_px2 and iou < 0.1:
                    continue
                pairs.append((nd, -iou, gi, di, iou, nd))
    pairs.sort(key=lambda t: (t[0], t[1]))
    used_g, used_d = set(), set()
    matches = []
    for _, _, gi, di, iou, nd in pairs:
        if gi in used_g or di in used_d:
            continue
        used_g.add(gi)
        used_d.add(di)
        matches.append((plates[gi], plates[gi]["_required"], di, iou, nd))
    fp = [di for di in range(len(dets)) if di not in used_d]
    fn = [p for gi, p in enumerate(plates) if p["_required"] and gi not in used_g]
    return dict(matches=matches, fp=fp, fn=fn)


# ---------------------------------------------------------------------------
# per-frame evaluation
# ---------------------------------------------------------------------------

def eval_dataset(data_roots, scenarios_filter, detector, args):
    gt_files = []
    for root in data_roots:
        for dirpath, _dirnames, filenames in os.walk(root):
            if "gt.json" in filenames:
                gt_files.append(os.path.join(dirpath, "gt.json"))
    gt_files.sort()
    if scenarios_filter:
        keep = set(scenarios_filter)
        gt_files = [p for p in gt_files if json.load(open(p))["scenario"] in keep]
    if not gt_files:
        raise SystemExit(f"no gt.json found under {data_roots}")

    mcfg = MatchConfig(iou_min=args.iou_min, norm_dist_max=args.norm_dist_max)
    frame_records = []
    tp_records = []
    fp_records = []
    fn_records = []
    timing = []
    errors = []
    frames_paths = []
    total_frames = 0
    mock = isinstance(detector, MockDetector)

    for gtf in gt_files:
        gt = json.load(open(gtf))
        scen = gt["scenario"]
        cdir = os.path.dirname(gtf)
        K = np.array(gt["camera_info"]["k"], dtype=np.float64).reshape(3, 3)
        for fr in gt["frames"]:
            if args.max_frames and total_frames >= args.max_frames:
                break
            img_path = os.path.join(cdir, "frames", fr["file"])
            img = cv2.imread(img_path, cv2.IMREAD_COLOR)
            if img is None:
                print(f"[eval] missing image {img_path}", file=sys.stderr)
                continue
            total_frames += 1
            t0 = time.perf_counter()
            try:
                if mock:
                    detector._cur = fr
                dets = detector.detect(img)
            except Exception as exc:  # noqa: BLE001
                errors.append(dict(scenario=scen, frame=fr["frame"], error=repr(exc)))
                dets = []
            dt_ms = (time.perf_counter() - t0) * 1000.0
            timing.append(dt_ms)
            if total_frames == 1:
                # first call may include lazy init; do not report it in timing stats
                timing.pop()
            m = match_frame(fr, dets, mcfg)
            required = len(fr["plates"])
            matched_req = [x for x in m["matches"] if x[1]]
            rec = dict(
                scenario=scen, tags=gt.get("tags", {}), frame=fr["frame"], file=fr["file"],
                image=img_path, sim_time=fr["sim_time"],
                n_gt_required=required, n_gt_extreme=len(fr.get("extreme", [])),
                n_det=len(dets), n_tp=len(matched_req),
                n_optional_tp=len(m["matches"]) - len(matched_req),
                n_fp=len(m["fp"]), n_fn=len(m["fn"]),
                detect_ms=dt_ms,
                fp=[dict(center=list(map(float, dets[di].center)), color=dets[di].color,
                         number=dets[di].number, conf=dets[di].confidence)
                    for di in m["fp"]],
                fn=[dict(plate=p["plate"], view_deg=p["view_deg"], dist_m=p["dist_m"])
                    for p in m["fn"]],
            )
            frame_records.append(rec)
            frames_paths.append((scen, fr, m, dets, img))
            for p, is_req, di, iou, nd in m["matches"]:
                d = dets[di]
                gt_uv = np.asarray(p["ring_outer"], dtype=np.float32)
                # corner ordering: allow cyclic shift / reversal, flag mismatches
                best_err, shift, rev = cyclic_corner_errors(d.corners, gt_uv)
                exact = np.linalg.norm(d.corners - gt_uv, axis=1)
                ordered = reorder_corners(d.corners, shift, rev)
                order_ok = (shift == 0 and not rev)
                per_corner = np.linalg.norm(ordered - gt_uv, axis=1)
                diag = float(np.linalg.norm(gt_uv[2] - gt_uv[0]))
                tprec = dict(
                    scenario=scen, tags=gt.get("tags", {}), frame=fr["frame"], file=fr["file"],
                    plate=p["plate"], required=is_req, view_deg=p["view_deg"],
                    dist_m=p["dist_m"], iou=iou, norm_dist=nd,
                    color_gt=p["color"], color_det=d.color,
                    number_gt=p["number"], number_det=d.number,
                    color_ok=(d.color == p["color"]), number_ok=(d.number == p["number"]),
                    conf=d.confidence, order_ok=order_ok,
                    corner_mean=float(per_corner.mean()),
                    corner_rms=float(np.sqrt(np.mean(per_corner ** 2))),
                    corner_max=float(per_corner.max()),
                    corner_per_corner=[float(v) for v in per_corner],
                    corner_mean_exact=float(exact.mean()),
                    corner_norm=float(per_corner.mean() / max(1e-6, diag)),
                    gt_diag_px=diag, gt_area_px2=p["area_px2"],
                    det_center=list(map(float, d.center)),
                    det_corners=ordered.tolist(),
                )
                # ---- PnP against GT pose --------------------------------
                if args.pnp:
                    gt_cam = fr["camera"]
                    R_w_opt = np.array(gt_cam["R_world_optical"], dtype=float)
                    cam_pos = np.array(gt_cam["pos_world"], dtype=float)
                    R_gt = R_w_opt.T @ np.array(p["R_world_plate"], dtype=float)
                    t_gt = R_w_opt.T @ (np.array(p["center_world"], dtype=float) - cam_pos)
                    sol = pnp_ring(ordered, K)
                    if sol is not None:
                        dist_err = sol["dist"] - float(p["dist_m"])
                        per_sol = []
                        for ss in sol["all"]:
                            nerr = float(math.degrees(math.acos(max(
                                -1.0, min(1.0, float(np.dot(ss["R"][:, 0], R_gt[:, 0])))))))
                            per_sol.append(dict(
                                dist=ss["dist"], rmse=ss["rmse"],
                                norm_err=nerr, rot_err=rot_angle_deg(ss["R"], R_gt),
                                dist_err=ss["dist"] - float(p["dist_m"])))
                        best_sol = min(per_sol, key=lambda z: z["rmse"])
                        min_sol = min(per_sol, key=lambda z: z["rot_err"])
                        tprec.update(
                            pnp_ok=True,
                            pnp_dist=sol["dist"], pnp_dist_err=float(dist_err),
                            pnp_dist_rel=float(dist_err / float(p["dist_m"])),
                            pnp_norm_err_deg=best_sol["norm_err"],
                            pnp_rot_err_deg=best_sol["rot_err"],
                            pnp_rmse=sol["rmse"],
                            pnp_ambiguous=bool(sol.get("dist_ambiguous", False)),
                            pnp_best_branch_norm_err_deg=min_sol["norm_err"],
                            pnp_best_branch_rot_err_deg=min_sol["rot_err"],
                            pnp_best_branch_dist_err_m=min_sol["dist_err"],
                            pnp_flip=bool(best_sol["rot_err"] > 45.0 and min_sol["rot_err"] <= 45.0),
                            pnp_solutions=len(per_sol),
                        )
                    else:
                        tprec.update(pnp_ok=False)
                tp_records.append(tprec)
            for di in m["fp"]:
                fp_records.append(dict(scenario=scen, frame=fr["frame"],
                                       center=list(map(float, dets[di].center)),
                                       color=dets[di].color, number=dets[di].number,
                                       conf=dets[di].confidence))
            for p in m["fn"]:
                fn_records.append(dict(scenario=scen, frame=fr["frame"], plate=p["plate"],
                                       view_deg=p["view_deg"], dist_m=p["dist_m"],
                                       area_px2=p["area_px2"]))
        if args.max_frames and total_frames >= args.max_frames:
            break

    return dict(frames=frame_records, tps=tp_records, fps=fp_records, fns=fn_records,
                timing=timing, errors=errors, gt_files=gt_files,
                frames_paths=frames_paths, mock=mock)


# ---------------------------------------------------------------------------
# aggregate metrics
# ---------------------------------------------------------------------------

def pct(vals, q):
    if not vals:
        return None
    vals = sorted(vals)
    k = (len(vals) - 1) * q
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    if lo == hi:
        return vals[lo]
    return vals[lo] + (vals[hi] - vals[lo]) * (k - lo)


def summarize(frames, tps, fps, fns, timing):
    n_req = sum(f["n_gt_required"] for f in frames)
    tp = len([t for t in tps if t["required"]])
    tp_opt = len([t for t in tps if not t["required"]])
    fp_n = len(fps)
    fn_n = len(fns)
    rec = tp / n_req if n_req else None
    prec = tp / (tp + fp_n) if (tp + fp_n) else None
    f1 = (2 * rec * prec / (rec + prec)) if rec and prec else None
    frames_with_gt = [f for f in frames if f["n_gt_required"] > 0]
    frames_all = [f for f in frames_with_gt if f["n_tp"] == f["n_gt_required"]]
    frames_any_fp = [f for f in frames if f["n_fp"] > 0]
    ce = [t["corner_mean"] for t in tps]
    ce_rms = [t["corner_rms"] for t in tps]
    ce_norm = [t["corner_norm"] for t in tps]
    c_max = [t["corner_max"] for t in tps]
    per_corner = np.array([t["corner_per_corner"] for t in tps]) if tps else np.zeros((0, 4))
    out = {
        "frames": len(frames),
        "frames_with_gt": len(frames_with_gt),
        "gt_required": n_req,
        "tp": tp, "fp": fp_n, "fn": fn_n, "tp_optional": tp_opt,
        "recall": rec, "precision": prec, "f1": f1,
        "frame_all_recalled_rate": len(frames_all) / len(frames_with_gt) if frames_with_gt else None,
        "frames_with_fp": len(frames_any_fp),
        "fp_per_frame": fp_n / len(frames) if frames else None,
        "color_acc": (sum(1 for t in tps if t["color_ok"]) / len(tps)) if tps else None,
        "number_acc": (sum(1 for t in tps if t["number_ok"]) / len(tps)) if tps else None,
        "both_acc": (sum(1 for t in tps if t["color_ok"] and t["number_ok"]) / len(tps)) if tps else None,
        "number_unknown_rate": (sum(1 for t in tps if not t["number_det"]) / len(tps)) if tps else None,
        "order_mismatch": sum(1 for t in tps if not t["order_ok"]),
        "corner_mean_px": statistics.mean(ce) if ce else None,
        "corner_median_px": statistics.median(ce) if ce else None,
        "corner_p95_px": pct(ce, 0.95),
        "corner_max_px": max(ce) if ce else None,
        "corner_rms_mean_px": statistics.mean(ce_rms) if ce_rms else None,
        "corner_max_of_max_px": max(c_max) if c_max else None,
        "corner_norm_mean": statistics.mean(ce_norm) if ce_norm else None,
        "corner_per_corner_mean_px": per_corner.mean(axis=0).tolist() if len(per_corner) else None,
        "detect_ms_mean": statistics.mean(timing) if timing else None,
        "detect_ms_median": statistics.median(timing) if timing else None,
        "detect_ms_p95": pct(timing, 0.95),
        "detect_fps": (1000.0 / statistics.mean(timing)) if timing else None,
    }
    pnps = [t for t in tps if t.get("pnp_ok")]
    if pnps:
        de = [abs(t["pnp_dist_err"]) for t in pnps]
        ds = [t["pnp_dist_err"] for t in pnps]
        out.update({
            "pnp_n": len(pnps),
            "pnp_dist_abs_err_m_mean": statistics.mean(de),
            "pnp_dist_abs_err_m_median": statistics.median(de),
            "pnp_dist_abs_err_m_p95": pct(de, 0.95),
            "pnp_dist_err_m_mean": statistics.mean(ds),
            "pnp_dist_rel_abs_mean": statistics.mean([abs(t["pnp_dist_rel"]) for t in pnps]),
            "pnp_norm_err_deg_mean": statistics.mean([t["pnp_norm_err_deg"] for t in pnps]),
            "pnp_norm_err_deg_median": statistics.median([t["pnp_norm_err_deg"] for t in pnps]),
            "pnp_rot_err_deg_mean": statistics.mean([t["pnp_rot_err_deg"] for t in pnps]),
            "pnp_rot_err_deg_median": statistics.median([t["pnp_rot_err_deg"] for t in pnps]),
            "pnp_rmse_px_mean": statistics.mean([t["pnp_rmse"] for t in pnps]),
            "pnp_ambiguous_rate": sum(1 for t in pnps if t["pnp_ambiguous"]) / len(pnps),
            "pnp_flip_rate": sum(1 for t in pnps if t.get("pnp_flip")) / len(pnps),
            "pnp_best_branch_norm_err_deg_mean": statistics.mean(
                [t["pnp_best_branch_norm_err_deg"] for t in pnps]),
            "pnp_best_branch_norm_err_deg_median": statistics.median(
                [t["pnp_best_branch_norm_err_deg"] for t in pnps]),
            "pnp_best_branch_rot_err_deg_median": statistics.median(
                [t["pnp_best_branch_rot_err_deg"] for t in pnps]),
            "pnp_best_branch_dist_abs_err_m_mean": statistics.mean(
                [abs(t["pnp_best_branch_dist_err_m"]) for t in pnps]),
        })
    return out


def build_groups(frames, tps, fps, fns):
    """Breakdowns: by scenario, group tag, view-angle bin, distance bin, number/colour."""
    groups = {}
    scen_names = sorted({f["scenario"] for f in frames})
    for s in scen_names:
        groups[("scenario", s)] = dict(
            frames=[f for f in frames if f["scenario"] == s],
            tps=[t for t in tps if t["scenario"] == s],
            fps=[f for f in fps if f["scenario"] == s],
            fns=[f for f in fns if f["scenario"] == s])
    tagsets = {}
    for f in frames:
        g = f.get("tags", {}).get("group")
        if g:
            tagsets.setdefault(g, set()).add(f["scenario"])
    for g, scens in tagsets.items():
        groups[("tag", g)] = dict(
            frames=[f for f in frames if f["scenario"] in scens],
            tps=[t for t in tps if t["scenario"] in scens],
            fps=[f for f in fps if f["scenario"] in scens],
            fns=[f for f in fns if f["scenario"] in scens])
    view_bins = [(0, 20), (20, 40), (40, 60), (60, 70), (70, 90)]
    for lo, hi in view_bins:
        sel = [t for t in tps if lo <= t["view_deg"] < hi]
        fn_sel = [f for f in fns if lo <= f["view_deg"] < hi]
        # recall in bin requires GT counts; approximate via TP + FN of required plates in bin
        gt_n = len(sel) + len(fn_sel)
        groups[("view", f"{lo}-{hi}")] = dict(
            frames=[], tps=sel, fps=[], fns=fn_sel,
            gt_required=gt_n, tp=len(sel), fn=len(fn_sel))
    for lo, hi in [(0, 2.0), (2.0, 3.0), (3.0, 4.0), (4.0, 6.0), (6.0, 9.0)]:
        sel = [t for t in tps if lo <= t["dist_m"] < hi]
        fn_sel = [f for f in fns if lo <= f["dist_m"] < hi]
        gt_n = len(sel) + len(fn_sel)
        groups[("dist", f"{lo:.0f}-{hi:.0f}m")] = dict(
            frames=[], tps=sel, fps=[], fns=fn_sel, gt_required=gt_n, tp=len(sel), fn=len(fn_sel))
    for num in ["1", "3", "4", "7"]:
        fp_sel = [t for t in tps if t["number_gt"] == num]
        fn_sel = []  # FN records don't carry number; recall by number is in scenario groups
        groups[("number", num)] = dict(frames=[], tps=fp_sel, fps=[], fns=fn_sel,
                                       gt_required=None)
    for col in ["red", "blue"]:
        sel = [t for t in tps if t["color_gt"] == col]
        groups[("color", col)] = dict(frames=[], tps=sel, fps=[], fns=[],
                                      gt_required=None)
    return groups


def group_summary(name, g):
    tps = g["tps"]
    if "gt_required" in g and g["gt_required"] is not None:
        gt_n = g["gt_required"]
        tp = g["tp"]
        prec = tp / (tp + len(g["fps"])) if (tp + len(g["fps"])) else None
        return dict(name=name, gt_required=gt_n, tp=tp, fn=len(g["fns"]), fp=len(g["fps"]),
                    recall=tp / gt_n if gt_n else None, precision=prec,
                    color_acc=(sum(1 for t in tps if t["color_ok"]) / len(tps)) if tps else None,
                    number_acc=(sum(1 for t in tps if t["number_ok"]) / len(tps)) if tps else None,
                    corner_mean_px=statistics.mean([t["corner_mean"] for t in tps]) if tps else None,
                    corner_p95_px=pct([t["corner_mean"] for t in tps], 0.95),
                    pnp_dist_abs_err_m_mean=(statistics.mean([abs(t["pnp_dist_err"]) for t in tps
                                                              if t.get("pnp_ok")])
                                             if any(t.get("pnp_ok") for t in tps) else None))
    s = summarize(g["frames"], g["tps"], g["fps"], g["fns"], [])
    return dict(name=name, **{k: s.get(k) for k in [
        "frames", "gt_required", "tp", "fp", "fn", "recall", "precision", "f1",
        "frame_all_recalled_rate", "color_acc", "number_acc",
        "corner_mean_px", "corner_median_px", "corner_p95_px", "corner_max_px",
        "pnp_dist_abs_err_m_mean", "pnp_norm_err_deg_mean", "pnp_rot_err_deg_mean"]})


# ---------------------------------------------------------------------------
# visualisation
# ---------------------------------------------------------------------------

COLORS = dict(gt=(0, 220, 0), det=(0, 255, 255), tp=(0, 220, 0), fp=(0, 0, 255),
              opening=(0, 160, 255))


def draw_overlay(img, gt_frame, mcfg, dets, m):
    vis = img.copy()
    for p in gt_frame["plates"]:
        uv = np.asarray(p["ring_outer"], dtype=np.int32)
        cv2.polylines(vis, [uv], True, COLORS["gt"], 1, cv2.LINE_AA)
        op = np.asarray(p["opening"], dtype=np.int32)
        cv2.polylines(vis, [op], True, COLORS["opening"], 1, cv2.LINE_AA)
        c = uv.mean(axis=0).astype(int)
        cv2.putText(vis, f"GT p{p['plate']} {p['view_deg']:.0f}deg", (c[0] - 40, c[1] - 42),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, COLORS["gt"], 1, cv2.LINE_AA)
    matched_d = {di for _, _, di, _, _ in m["matches"]}
    for di, d in enumerate(dets):
        col = COLORS["tp"] if di in matched_d else COLORS["fp"]
        uv = np.asarray(d.corners, dtype=np.int32)
        cv2.polylines(vis, [uv], True, col, 2, cv2.LINE_AA)
        for k, c in enumerate(uv):
            cv2.circle(vis, (int(c[0]), int(c[1])), 3,
                       (0, 255, 255) if k == 0 else (255, 255, 255), -1, cv2.LINE_AA)
        num = d.number if d.number else "?"
        label = f"{'R' if d.color == 'red' else 'B' if d.color == 'blue' else '?'} {num} {d.confidence:.2f}"
        cv2.putText(vis, label, (int(uv[:, 0].min()), int(uv[:, 1].max()) + 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    return vis


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------

def fmt(v, nd=3):
    if v is None:
        return "-"
    if isinstance(v, float):
        return f"{v:.{nd}f}"
    return str(v)


def write_markdown(path, summary, group_rows, timing_info, detector_name):
    lines = ["# Detector evaluation on simulated new-armor dataset", ""]
    lines.append(f"- detector: `{detector_name}`")
    lines.append(f"- frames: {summary['frames']} (with visible GT plates: {summary['frames_with_gt']}), "
                 f"GT required plates: {summary['gt_required']}")
    lines.append(f"- TP {summary['tp']} / FP {summary['fp']} / FN {summary['fn']} "
                 f"(+{summary['tp_optional']} extreme-oblique optional)")
    lines.append(f"- recall **{fmt(summary['recall'])}**, precision **{fmt(summary['precision'])}**, "
                 f"F1 **{fmt(summary['f1'])}**, frames fully recalled "
                 f"**{fmt(summary['frame_all_recalled_rate'])}**, frames with FP {summary['frames_with_fp']}")
    lines.append(f"- colour acc **{fmt(summary['color_acc'])}**, number acc **{fmt(summary['number_acc'])}** "
                 f"(both **{fmt(summary['both_acc'])}**, unknown-number {fmt(summary['number_unknown_rate'])})")
    lines.append(f"- corner error px: mean **{fmt(summary['corner_mean_px'],2)}**, median "
                 f"**{fmt(summary['corner_median_px'],2)}**, p95 **{fmt(summary['corner_p95_px'],2)}**, "
                 f"max {fmt(summary['corner_max_px'],2)}; RMS mean {fmt(summary['corner_rms_mean_px'],2)}; "
                 f"normalised mean {fmt(summary['corner_norm_mean'],5)}; corner-order mismatches {summary['order_mismatch']}")
    if summary.get("pnp_n"):
        lines.append(f"- PnP (IPPE, min-reproj branch): distance |err| mean "
                     f"**{fmt(summary['pnp_dist_abs_err_m_mean'],3)} m** "
                     f"(median {fmt(summary['pnp_dist_abs_err_m_median'],3)} m, p95 "
                     f"{fmt(summary['pnp_dist_abs_err_m_p95'],3)} m, rel "
                     f"{fmt(summary['pnp_dist_rel_abs_mean']*100,2)}%), normal err "
                     f"median **{fmt(summary['pnp_norm_err_deg_median'],2)} deg**, "
                     f"reproj RMSE {fmt(summary['pnp_rmse_px_mean'],2)} px; planar branch flips "
                     f"**{fmt(summary['pnp_flip_rate']*100,1)}%** "
                     f"(best-branch normal err median {fmt(summary['pnp_best_branch_norm_err_deg_median'],2)} deg, "
                     f"best-branch distance |err| mean {fmt(summary['pnp_best_branch_dist_abs_err_m_mean'],3)} m)")
    if summary.get("detect_ms_mean") is not None:
        lines.append(f"- timing: mean **{fmt(summary['detect_ms_mean'],1)} ms**, median "
                     f"{fmt(summary['detect_ms_median'],1)} ms, p95 {fmt(summary['detect_ms_p95'],1)} ms "
                     f"(~{fmt(summary['detect_fps'],1)} FPS, image {timing_info.get('width')}x{timing_info.get('height')})")
    lines.append("")
    lines.append("## Breakdowns")
    lines.append("")
    lines.append("| axis | group | frames | GT req | TP | FN | FP | recall | precision | color acc | number acc | corner mean px | corner p95 px | PnP dist |err| m |")
    lines.append("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for axis, rows in group_rows:
        for r in rows:
            lines.append("| {axis} | {name} | {frames} | {gt} | {tp} | {fn} | {fp} | {rec} | {prec} | {col} | {num} | {cm} | {cp} | {pd} |".format(
                axis=axis, name=r["name"], frames=fmt(r.get("frames")), gt=fmt(r.get("gt_required")),
                tp=fmt(r.get("tp")), fn=fmt(r.get("fn")), fp=fmt(r.get("fp")),
                rec=fmt(r.get("recall"), 3), prec=fmt(r.get("precision"), 3),
                col=fmt(r.get("color_acc"), 3), num=fmt(r.get("number_acc"), 3),
                cm=fmt(r.get("corner_mean_px"), 2), cp=fmt(r.get("corner_p95_px"), 2),
                pd=fmt(r.get("pnp_dist_abs_err_m_mean"), 3)))
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", nargs="+", default=[DEFAULT_DATA],
                    help="dataset root(s) with <scenario>/gt.json")
    ap.add_argument("--detector", default=None,
                    help="path to new_armor_detector.py, or mock-gt / mock-jitter")
    ap.add_argument("--scenarios", default="", help="comma separated scenario filter")
    ap.add_argument("--out", default=None, help="output dir for results json/md/viz")
    ap.add_argument("--tag", default="", help="tag used in output file names")
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--pnp", dest="pnp", action="store_true", default=True)
    ap.add_argument("--no-pnp", dest="pnp", action="store_false")
    ap.add_argument("--iou-min", type=float, default=0.25)
    ap.add_argument("--norm-dist-max", type=float, default=0.35)
    ap.add_argument("--viz", type=int, default=0, help="write N overlay images (0=none)")
    ap.add_argument("--viz-dir", default=None)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    spec = args.detector
    if spec in ("mock-gt", "mock-jitter"):
        detector = MockDetector(mode=spec.split("-")[1], seed=args.seed)
        detector_name = spec
    else:
        path = spec or DEFAULT_DETECTOR
        detector = FileDetector(os.path.abspath(path))
        detector_name = os.path.relpath(os.path.abspath(path), os.path.join(HERE, "..", "..", ".."))

    out_dir = args.out or DEFAULT_OUT
    os.makedirs(out_dir, exist_ok=True)
    tag = args.tag or os.path.splitext(os.path.basename(detector_name))[0] or "detector"
    scen_filter = [s for s in args.scenarios.split(",") if s] or None

    res = eval_dataset(args.data, scen_filter, detector, args)
    frames, tps, fps, fns, timing = res["frames"], res["tps"], res["fps"], res["fns"], res["timing"]
    summary = summarize(frames, tps, fps, fns, timing)
    groups = build_groups(frames, tps, fps, fns)
    group_rows = {}
    for (axis, name), g in groups.items():
        group_rows.setdefault(axis, []).append(group_summary(name, g))
    for axis in group_rows:
        group_rows[axis].sort(key=lambda r: r["name"])

    # image size / timing context
    w = h = None
    if res["gt_files"]:
        gi = json.load(open(res["gt_files"][0]))
        w, h = gi["camera_info"].get("width"), gi["camera_info"].get("height")

    result = dict(
        detector=detector_name, detector_path=(getattr(detector, "path", None)),
        data=args.data, scenarios=scen_filter,
        match_config=dict(iou_min=args.iou_min, norm_dist_max=args.norm_dist_max),
        summary=summary,
        groups={axis: rows for axis, rows in group_rows.items()},
        errors=res["errors"],
        frame_records=frames, tp_records=tps, fp_records=fps, fn_records=fns,
    )
    json_path = os.path.join(out_dir, f"eval_{tag}.json")
    with open(json_path, "w") as f:
        json.dump(result, f, indent=1)
    md_path = os.path.join(out_dir, f"eval_{tag}.md")
    write_markdown(md_path, summary, list(group_rows.items()),
                   dict(width=w, height=h), detector_name)

    # ---- visualisations ---------------------------------------------------
    if args.viz:
        viz_dir = args.viz_dir or os.path.join(out_dir, f"viz_{tag}")
        os.makedirs(viz_dir, exist_ok=True)
        fp = res["frames_paths"]
        idx = np.linspace(0, len(fp) - 1, min(args.viz, len(fp))).round().astype(int).tolist()
        for k in idx:
            scen, fr, m, dets, img = fp[k]
            vis = draw_overlay(img, fr, MatchConfig(args.iou_min, args.norm_dist_max), dets, m)
            cv2.imwrite(os.path.join(viz_dir, f"{k:03d}_{scen}_f{fr['frame']:04d}.jpg"), vis,
                        [cv2.IMWRITE_JPEG_QUALITY, 92])

    # ---- console summary --------------------------------------------------
    print(f"\n=== detector: {detector_name} ===")
    print(f"frames={summary['frames']} gt_required={summary['gt_required']} "
          f"TP={summary['tp']} FP={summary['fp']} FN={summary['fn']} "
          f"recall={fmt(summary['recall'])} precision={fmt(summary['precision'])} "
          f"F1={fmt(summary['f1'])}")
    print(f"color_acc={fmt(summary['color_acc'])} number_acc={fmt(summary['number_acc'])} "
          f"both={fmt(summary['both_acc'])}")
    print(f"corner(px): mean={fmt(summary['corner_mean_px'],2)} median={fmt(summary['corner_median_px'],2)} "
          f"p95={fmt(summary['corner_p95_px'],2)} max={fmt(summary['corner_max_px'],2)} "
          f"norm={fmt(summary['corner_norm_mean'],5)}")
    if summary.get("pnp_n"):
        print(f"PnP: dist|err|={fmt(summary['pnp_dist_abs_err_m_mean'],3)}m "
              f"median={fmt(summary['pnp_dist_abs_err_m_median'],3)}m "
              f"p95={fmt(summary['pnp_dist_abs_err_m_p95'],3)}m "
              f"rel={fmt(summary['pnp_dist_rel_abs_mean']*100,2)}% "
              f"normal(best-branch)={fmt(summary['pnp_best_branch_norm_err_deg_median'],2)}deg "
              f"flip={fmt(summary['pnp_flip_rate']*100,1)}% "
              f"rmse={fmt(summary['pnp_rmse_px_mean'],2)}px")
    print(f"timing: {fmt(summary['detect_ms_mean'],1)} ms/frame mean, "
          f"p95 {fmt(summary['detect_ms_p95'],1)} ms")
    if res["errors"]:
        print(f"detector exceptions: {len(res['errors'])}; first: {res['errors'][0]['error']}")
    print(f"-> {json_path}\n-> {md_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
