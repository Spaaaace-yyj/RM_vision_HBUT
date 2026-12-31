#!/usr/bin/env python3
"""Analyse the reference video + the extracted pseudo-GT.

Outputs:
  ref_video_summary.json  - timeline, label runs, edge-vs-PlateNet stats,
                            quad-extraction success rates, corner semantics stats
  fig_corner_semantics.jpg - visual evidence for what the corner markers mean
                             (green outline vs marker dots vs LED ring)

Run after extract_ref_gt.py (it reads ref_gt.json + ref_samples/).
"""
import json
import math
import os
import sys
from collections import Counter, defaultdict

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import extract_ref_gt as E  # noqa: E402

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
VIDEO = "/tmp/ref480.m4s"


# ---------------------------------------------------------------------------
# 1. Video-level label / timeline statistics
# ---------------------------------------------------------------------------
def label_runs(labels, panel, min_len=1):
    runs = []
    for fi in sorted(labels[panel]):
        r = labels[panel][fi]
        key = (r["tag"], r.get("team", "?"), r.get("digit", "?"), r.get("count", 0))
        if runs and runs[-1]["key"] == key:
            runs[-1]["end"] = fi
        else:
            runs.append({"key": key, "start": fi, "end": fi})
    out = []
    for r in runs:
        n = r["end"] - r["start"] + 1
        if n < min_len:
            continue
        tag, team, digit, count = r["key"]
        txt = "未检出" if tag == "none" else ("(transition)" if tag == "trans" else
              ("红" if team == "red" else "蓝" if team == "blue" else "?") + digit
              + "号" + ("×2" if count == 2 else ""))
        out.append({"t_start": round(r["start"] / 30.0, 2),
                    "t_end": round(r["end"] / 30.0, 2),
                    "frames": [r["start"], r["end"]],
                    "dist_m": E.scene_of(r["start"])["dist_m"],
                    "text": txt, "count": count if tag == "ok" else 0})
    return out


def video_stats(labels):
    st = {}
    for panel in E.PANELS:
        L = labels[panel]
        tags = Counter(r["tag"] for r in L.values())
        labs = Counter((r["team"], r["digit"], r["count"]) for r in L.values() if r["tag"] == "ok")
        per_scene = {}
        for _, _, lens, dist, view in E.SCENES:
            fr = [f for f in L if E.scene_of(f)["dist_m"] == dist]
            ok = [L[f] for f in fr if L[f]["tag"] == "ok"]
            x2 = sum(1 for r in ok if r["count"] == 2)
            per_scene["%dm" % dist] = {
                "frames": len(fr), "x2_frames": x2,
                "x2_frac": round(x2 / max(1, len(ok)), 3),
                "none_frames": sum(1 for f in fr if L[f]["tag"] == "none"),
            }
        st[panel] = {
            "tag_counts": dict(tags),
            "label_counts": {"%s%s%s" % (t, d, "x2" if c == 2 else ""): n
                             for (t, d, c), n in sorted(labs.items())},
            "per_scene": per_scene,
        }
    # edge vs net
    agree = disagree_teamdigit = count_lt = count_gt = both_ok = 0
    edge_none_net_ok = edge_single_net_x2 = 0
    for fi in range(2850):
        a, b = labels["edge"][fi], labels["net"][fi]
        if a["tag"] == "none" and b["tag"] == "ok":
            edge_none_net_ok += 1
        if a["tag"] == "ok" and b["tag"] == "ok":
            both_ok += 1
            if (a["team"], a["digit"]) == (b["team"], b["digit"]):
                agree += 1
            else:
                disagree_teamdigit += 1
            if a["count"] < b["count"]:
                count_lt += 1
                if a["count"] == 1 and b["count"] == 2:
                    edge_single_net_x2 += 1
            elif a["count"] > b["count"]:
                count_gt += 1
    st["edge_vs_net"] = {
        "both_ok_frames": both_ok,
        "same_team_and_number": agree,
        "different_team_or_number": disagree_teamdigit,
        "edge_count_lt_net": count_lt,
        "edge_single_net_x2": edge_single_net_x2,
        "edge_count_gt_net": count_gt,
        "edge_none_net_ok": edge_none_net_ok,
    }
    return st


# ---------------------------------------------------------------------------
# 2. Quad extraction success over all frames
# ---------------------------------------------------------------------------
def extraction_stats(labels, det):
    out = {}
    for panel in E.PANELS:
        L = labels[panel]
        d = det[panel]
        rec = {}
        for count in (1, 2):
            fr = [f for f in range(2850) if L[f]["tag"] == "ok" and L[f]["count"] == count]
            match = sum(1 for f in fr if len(d[f]["quads"]) == count)
            rec["count%d_frames" % count] = len(fr)
            rec["count%d_quads_matched" % count] = match
            rec["count%d_rate" % count] = round(match / max(1, len(fr)), 3)
        out[panel] = rec
    return out


# ---------------------------------------------------------------------------
# 3. Corner semantics: green line fit vs marker dot centres, LED-ring boundary
# ---------------------------------------------------------------------------
def fit_green_edge(F, p0, p1, gex_thr=8.0, max_off=2.2):
    """Sub-pixel-ish green line fit along one quad edge (returns line point/dir)."""
    L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    if L < 10:
        return None
    ux, uy = (p1[0] - p0[0]) / L, (p1[1] - p0[1]) / L
    nx, ny = -uy, ux
    gex = F["gex"]
    h, w = gex.shape
    pts, wts = [], []
    n = max(10, int(L))
    for k in range(n + 1):
        t = 0.12 + 0.76 * k / n
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        best = None
        for o in np.linspace(-max_off, max_off, 9):
            xi, yi = int(round(x + nx * o)), int(round(y + ny * o))
            if 0 <= xi < w and 0 <= yi < h:
                v = float(gex[yi, xi])
                if best is None or v > best[0]:
                    best = (v, x + nx * o, y + ny * o)
        if best is not None and best[0] > gex_thr:
            pts.append((best[1], best[2]))
            wts.append(best[0])
    if len(pts) < 0.45 * (n + 1):
        return None
    pts = np.array(pts)
    wts = np.array(wts)
    wts = wts / wts.sum()
    mean = (pts * wts[:, None]).sum(axis=0)
    d = pts - mean
    cov = (d * wts[:, None]).T @ d
    evals, evecs = np.linalg.eigh(cov)
    dirv = evecs[:, np.argmax(evals)]
    # orient along edge
    if dirv[0] * ux + dirv[1] * uy < 0:
        dirv = -dirv
    return {"point": mean, "dir": dirv, "support": len(pts) / (n + 1)}


def intersect_lines(l1, l2):
    p, d = l1["point"], l1["dir"]
    q, e = l2["point"], l2["dir"]
    den = d[0] * e[1] - d[1] * e[0]
    if abs(den) < 1e-6:
        return None
    t = ((q[0] - p[0]) * e[1] - (q[1] - p[1]) * e[0]) / den
    return p + t * d


def signed_dist_to_poly(poly, x, y):
    """positive inside."""
    inside = cv2.pointPolygonTest(poly.astype(np.float32), (float(x), float(y)), True)
    return inside


def semantics_analysis(samples, video):
    cap = cv2.VideoCapture(video)
    offs = []          # (dx, dy, dist) green-intersection minus marker centre
    green_support = []
    led_stats = []
    dot_stats = []
    aspect_front = []
    for s in samples:
        cap.set(cv2.CAP_PROP_POS_FRAMES, s["frame"])
        ok, im = cap.read()
        x0, y0, x1, y1 = s["panel_crop_box"]
        c = im[y0:y1, x0:x1]
        F = E.feature_maps(c)
        for q in s["quads"]:
            pts = [tuple(p) for p in q["corners"]]
            lines = []
            for e in range(4):
                l = fit_green_edge(F, pts[e], pts[(e + 1) % 4])
                lines.append(l)
                if l is not None:
                    green_support.append(l["support"])
            for e in range(4):
                l1, l2 = lines[e], lines[(e + 1) % 4]
                if l1 is None or l2 is None:
                    continue
                inter = intersect_lines(l1, l2)
                if inter is None:
                    continue
                gt = pts[(e + 1) % 4]
                dx, dy = float(inter[0] - gt[0]), float(inter[1] - gt[1])
                if math.hypot(dx, dy) < 6:
                    offs.append((dx, dy, math.hypot(dx, dy)))
            # LED ring boundary evidence: ring LEDs inside/around quad
            poly = np.array(pts, np.float32)
            H, W = c.shape[:2]
            m_in = np.zeros((H, W), np.uint8)
            cv2.fillPoly(m_in, [poly.astype(np.int32)], 1)
            k5 = np.ones((7, 7), np.uint8)
            m_dil = cv2.dilate(m_in, k5)
            m_ero = cv2.erode(m_in, np.ones((3, 3), np.uint8))
            led = F["led"]
            ring_band = m_dil.astype(bool) & ~m_ero.astype(bool)
            n_ring = int((led & ring_band).sum())
            n_out = int((led & m_dil.astype(bool) & ~m_in.astype(bool)).sum())
            n_in = int((led & m_ero.astype(bool)).sum())
            if n_ring + n_in > 30:
                led_stats.append({"ring_led": n_ring, "inner_led": n_in,
                                  "outside_led": n_out,
                                  "outside_frac": n_out / max(1, n_out + n_in + n_ring)})
            # marker dot sizes: white dots (3) & TL marker (yellow/olive) pixels
            dot_sizes = []
            for p in pts:
                xi, yi = int(round(p[0])), int(round(p[1]))
                if 4 <= xi < W - 4 and 4 <= yi < H - 4:
                    sub = c[yi - 3:yi + 4, xi - 3:xi + 4].astype(float)
                    mn = sub.min(axis=2); mx = sub.max(axis=2)
                    wm = (mn > 178) & ((mx - mn) < 60)
                    dot_sizes.append(int(wm.sum()))
            if len(dot_sizes) == 4:
                dot_stats.append(dot_sizes)
            # near-frontal quads: use aspect w/h
            TR, BR, BL = pts[1], pts[2], pts[3]
            w_avg = (math.hypot(TR[0] - pts[0][0], TR[1] - pts[0][1])
                     + math.hypot(BR[0] - BL[0], BR[1] - BL[1])) / 2
            h_avg = (math.hypot(BL[0] - pts[0][0], BL[1] - pts[0][1])
                     + math.hypot(BR[0] - TR[0], BR[1] - TR[1])) / 2
            ang = abs(math.atan2(TR[1] - pts[0][1], TR[0] - pts[0][0]))
            if ang < 0.12 and w_avg > 35:
                aspect_front.append(w_avg / h_avg)
    offs = np.array(offs)
    res = {
        "green_line_vs_marker_offset_px": {
            "n_corners": int(len(offs)),
            "mean_dx": round(float(offs[:, 0].mean()), 2),
            "mean_dy": round(float(offs[:, 1].mean()), 2),
            "mean_abs_dx": round(float(np.abs(offs[:, 0]).mean()), 2),
            "mean_abs_dy": round(float(np.abs(offs[:, 1]).mean()), 2),
            "mean_dist": round(float(offs[:, 2].mean()), 2),
            "median_dist": round(float(np.median(offs[:, 2])), 2),
            "p90_dist": round(float(np.percentile(offs[:, 2], 90)), 2),
        },
        "green_line_support_mean": round(float(np.mean(green_support)), 2) if green_support else None,
        "led_ring_boundary": {
            "n_quads": len(led_stats),
            "mean_outside_frac": round(float(np.mean([d["outside_frac"] for d in led_stats])), 3),
            "mean_ring_led_px": round(float(np.mean([d["ring_led"] for d in led_stats])), 1),
            "mean_inner_led_px": round(float(np.mean([d["inner_led"] for d in led_stats])), 1),
        },
        "marker_dot_px": {
            "n_quads": len(dot_stats),
            "mean_white_dot_px": round(float(np.mean(dot_stats)), 2) if dot_stats else None,
            "tl_marker_px_mean": None,
        },
        "aspect_frontal_mean_w_over_h": round(float(np.mean(aspect_front)), 3) if aspect_front else None,
        "aspect_frontal_n": len(aspect_front),
        "official_opening_aspect": round(111 / 96, 3),
        "official_ring_outer_aspect": round(112.7 / 97.4, 3),
    }
    return res, offs


# ---------------------------------------------------------------------------
# 4. Evidence figure
# ---------------------------------------------------------------------------
def make_evidence_figure(samples, video):
    cap = cv2.VideoCapture(video)
    # pick: (a) 3m strong green (large red plate), (b) a blue 3m plate, (c) a x2 frame
    picks = []
    for s in samples:
        if s["n_quads"] == 2 and s["scene"]["dist_m"] == 3 and s["panel"] == "net":
            picks.append(("x2 双板 (PlateNet, 3m)", s))
            break
    for want in [("red", "4"), ("blue", "3")]:
        for s in samples:
            if s["n_quads"] == 1 and s["panel"] == "edge" and s["scene"]["dist_m"] == 3 \
                    and s["label"]["team"] == want[0] and s["label"]["number"] == want[1]:
                picks.append(("单板 %s%s (边缘版, 3m)" % want, s))
                break
    panels = []
    for title, s in picks:
        cap.set(cv2.CAP_PROP_POS_FRAMES, s["frame"])
        ok, im = cap.read()
        x0, y0, x1, y1 = s["panel_crop_box"]
        c = im[y0:y1, x0:x1]
        F = E.feature_maps(c)
        big = cv2.resize(c, None, fx=5, fy=5, interpolation=cv2.INTER_NEAREST)
        # green pixels overlay
        gmask = F["gex"] > 8
        gvis = np.zeros_like(big)
        gvis[cv2.resize(gmask.astype(np.uint8), None, fx=5, fy=5,
                        interpolation=cv2.INTER_NEAREST) > 0] = (0, 255, 0)
        zoom = big.copy()
        for q in s["quads"]:
            pts = np.array(q["corners"]) * 5
            cv2.polylines(zoom, [pts.astype(np.int32)], True, (255, 0, 255), 1)
            for pi, p in enumerate(pts):
                cv2.drawMarker(zoom, (int(round(p[0])), int(round(p[1]))),
                               (0, 0, 255) if pi == 0 else (255, 0, 0),
                               cv2.MARKER_CROSS, 9, 1)
            # fit green edges and draw intersections
            lines = []
            for e in range(4):
                l = fit_green_edge(F, q["corners"][e], q["corners"][(e + 1) % 4])
                lines.append(l)
                if l is not None:
                    p, d = l["point"], l["dir"]
                    a = (p - 20 * d) * 5; b = (p + 20 * d) * 5
                    cv2.line(zoom, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])),
                             (0, 200, 255), 1)
            for e in range(4):
                if lines[e] is None or lines[(e + 1) % 4] is None:
                    continue
                inter = intersect_lines(lines[e], lines[(e + 1) % 4])
                if inter is not None:
                    cv2.circle(zoom, (int(round(inter[0] * 5)), int(round(inter[1] * 5))),
                               4, (255, 0, 0), 1)
        # label strip
        strip = np.zeros((26, big.shape[1], 3), np.uint8)
        cv2.putText(strip, "%s | f%d %s %s %s | magenta=GT quad, red/blue cross=GT corners, "
                           "orange=green-line fit, cyan dot=line intersection" %
                    (title, s["frame"], s["panel"], s["label"]["text"],
                     "%dmm/约%dm" % (s["scene"]["lens_mm"], s["scene"]["dist_m"])),
                    (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
        panels.append(np.vstack([zoom, gvis, strip]))
    fig = np.hstack(panels)
    cv2.imwrite(os.path.join(OUT_DIR, "fig_corner_semantics.jpg"), fig,
                [cv2.IMWRITE_JPEG_QUALITY, 90])
    return [p[0] for p in picks]


# ---------------------------------------------------------------------------
def main():
    print("parsing labels & video stats ...")
    LM = E.LabelModel(VIDEO)
    labels = LM.labels
    summary = {"video": {"source": VIDEO, "frames": LM.n, "fps": 30,
                         "resolution": [852, 480]},
               "scenes": [{"dist_m": d, "lens_mm": l, "view": v,
                           "t": [a / 30.0, b / 30.0], "frames": [a, b]}
                          for a, b, l, d, v in E.SCENES],
               "labels": video_stats(labels)}
    summary["labels"]["edge_runs"] = label_runs(labels, "edge", min_len=6)
    summary["labels"]["net_runs"] = label_runs(labels, "net", min_len=6)

    print("extraction rates over all frames ...")
    cap = cv2.VideoCapture(VIDEO)
    det = {p: {} for p in E.PANELS}
    for fi in range(LM.n):
        ok, im = cap.read()
        if not ok:
            break
        for pnm, (x0, y0, x1, y1) in E.PANELS.items():
            c = im[y0:y1, x0:x1]
            lb = labels[pnm][fi]
            sel, _, _ = E.find_quads(c, n_expected=lb["count"] if lb["tag"] == "ok" else None)
            det[pnm][fi] = {"quads": sel}
    summary["quad_extraction"] = extraction_stats(labels, det)

    print("corner semantics analysis ...")
    gt = json.load(open(os.path.join(OUT_DIR, "ref_gt.json")))
    samples = gt["samples"]
    sem, offs = semantics_analysis(samples, VIDEO)
    summary["corner_semantics"] = sem
    picks = make_evidence_figure(samples, VIDEO)
    summary["evidence_figure_examples"] = picks

    # save raw offsets for reproducibility
    np.save("/tmp/ref_corner_offsets.npy", offs) if offs.size else None
    with open(os.path.join(OUT_DIR, "ref_video_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)
    print(json.dumps({"edge_vs_net": summary["labels"]["edge_vs_net"],
                      "quad_extraction": summary["quad_extraction"],
                      "corner_semantics": sem}, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
