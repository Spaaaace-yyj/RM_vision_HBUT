#!/usr/bin/env python3
"""Run the traditional-CV 2027 new-armor detector on a video and produce:
  * annotated demonstration video (green quad, yellow TL dot / white corner dots,
    "红 1 号" style label; Chinese text via PIL + Noto Sans CJK)
  * per-frame JSON detections (corner coordinates in ORIGINAL video pixels)
  * summary metrics (detection rate, distractor/false-positive check, colour /
    number stability, corner temporal jitter, timing, per-segment / per-size stats)
  * a few representative annotated PNG frames

Examples
--------
  # full 4K video, 4 workers, 720p annotated H.264 output (recommended)
  python3 run_video.py --input /home/twy/下载/rm_pick_test.mp4 \
      --output outputs/demo_rm_pick_test_720p.mp4 --json outputs/rm_pick_test_detections.json \
      --stats outputs/metrics.json --out-width 1280 --workers 4 \
      --debug-dir outputs/frames --save-png-times 0,4,10,18,26,34,38,42,46

  # quick preview (stride 4, 640p)
  python3 run_video.py --input /home/twy/下载/rm_pick_test.mp4 --output outputs/preview.mp4 --stride 4 --out-width 960
"""
from __future__ import annotations

import argparse
import json
import math
import os
import statistics
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import new_armor_detector as nad  # noqa: E402

# ---------------------------------------------------------------------------
# Known distractor regions in the user's 4K video (original 3840x2160 pixels)
# red plastic bucket, blue plastic bin, small red/blue background objects.
# Used only for the false-positive audit; detection itself never sees them.
# ---------------------------------------------------------------------------
DISTRACTORS_4K = {
    "red_bucket": (2700, 1085, 2825, 1190),
    "blue_bin": (295, 1030, 575, 1215),
    "red_bg_small1": (2735, 795, 2790, 850),
    "red_bg_small2": (3130, 1015, 3155, 1065),
    "blue_bg_small1": (2940, 1275, 3000, 1375),
}

FONT_CANDIDATES = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Black.ttc",
    "/usr/share/fonts/truetype/arphic/uming.ttc",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
]


def _find_font() -> Optional[str]:
    for p in FONT_CANDIDATES:
        if os.path.exists(p):
            return p
    return None


# ---------------------------------------------------------------------------
# Worker: detection over a chunk of frame indices
# ---------------------------------------------------------------------------
def _detect_chunk(args):
    input_path, indices, params = args
    det = nad.NewArmorDetector(**params)
    cap = cv2.VideoCapture(input_path)
    out = []
    last = -2
    for idx in indices:
        if idx != last + 1:
            cap.set(cv2.CAP_PROP_POS_FRAMES, idx)
        ok, frame = cap.read()
        last = idx
        if not ok or frame is None:
            out.append((idx, None, 0.0, 0))
            continue
        t0 = time.perf_counter()
        dets = det.detect(frame)
        ms = (time.perf_counter() - t0) * 1000.0
        n_cands = 0
        out.append((idx, [d.to_dict() for d in dets], ms, n_cands))
    cap.release()
    return out


# ---------------------------------------------------------------------------
# Annotation (PIL for CJK labels, cv2 primitives)
# ---------------------------------------------------------------------------
class Annotator:
    def __init__(self, out_width: int, font_path: Optional[str] = None):
        self.out_width = out_width
        self.font_path = font_path if font_path is not None else _find_font()
        self._fonts: Dict[int, Any] = {}
        self._pil = None
        try:
            from PIL import Image, ImageDraw, ImageFont  # type: ignore
            self._pil = (Image, ImageDraw, ImageFont)
        except Exception:
            self._pil = None

    def _font(self, size: int):
        if self._pil is None or self.font_path is None:
            return None
        if size not in self._fonts:
            try:
                self._fonts[size] = self._pil[2].truetype(self.font_path, size)
            except Exception:
                self._fonts[size] = None
        return self._fonts[size]

    def draw(self, frame_bgr: np.ndarray, dets: List[Dict[str, Any]], frame_idx: int,
             t_sec: float, fps: float) -> np.ndarray:
        H, W = frame_bgr.shape[:2]
        scale = self.out_width / float(W)
        out_h = int(round(H * scale))
        img = cv2.resize(frame_bgr, (self.out_width, out_h), interpolation=cv2.INTER_AREA)
        lw = max(1, int(round(2.0 * max(0.6, scale * 1.6))))
        r_dot = max(3, int(round(5.0 * max(0.6, scale * 1.6))))
        for d in dets:
            corners = np.asarray(d["corners"], dtype=np.float32) * scale
            pts = corners.reshape(-1, 1, 2).astype(np.int32)
            cv2.polylines(img, [pts], True, (0, 255, 0), lw, cv2.LINE_AA)
            for i, (x, y) in enumerate(corners):
                col = (0, 255, 255) if i == 0 else (255, 255, 255)  # TL yellow, others white
                cv2.circle(img, (int(round(x)), int(round(y))), r_dot + 1, (0, 0, 0), -1, cv2.LINE_AA)
                cv2.circle(img, (int(round(x)), int(round(y))), r_dot, col, -1, cv2.LINE_AA)
        # labels (PIL for CJK; cv2 fallback)
        labels = []
        for d in dets:
            corners = np.asarray(d["corners"], dtype=np.float32) * scale
            color = d.get("color", "")
            num = d.get("number", "")
            cn = "红" if color == "red" else "蓝"
            txt = f"{cn} {num} 号" if num else f"{cn} ? 号"
            # anchor: bottom-right of the quad
            x1 = float(corners[:, 0].max())
            y1 = float(corners[:, 1].max())
            labels.append((txt, color, x1, y1))
        if self._pil is not None and self.font_path is not None:
            Image, ImageDraw, ImageFont = self._pil
            pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            drw = ImageDraw.Draw(pil)
            fsize = max(15, int(round(self.out_width / 60.0)))
            font = self._font(fsize)
            fhud = self._font(max(13, int(round(fsize * 0.75))))
            if font is not None:
                for txt, color, x1, y1 in labels:
                    tx = int(min(max(4, x1 + 6), self.out_width - 6 * len(txt) - 8))
                    ty = int(min(max(4, y1 + 4), out_h - fsize - 4))
                    rgb = (235, 55, 55) if color == "red" else (60, 110, 235)
                    drw.text((tx, ty), txt, font=font, fill=rgb, stroke_width=2, stroke_fill=(0, 0, 0))
                if fhud is not None:
                    hud = f"RM 2027 新装甲检测 · 传统视觉   |   检测 {len(dets)}   |   {t_sec:5.2f}s"
                    drw.text((10, 8), hud, font=fhud, fill=(230, 230, 230), stroke_width=2, stroke_fill=(0, 0, 0))
            img = cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)
        else:
            for txt, color, x1, y1 in labels:
                en = ("RED" if color == "red" else "BLUE")
                tx, ty = int(min(max(4, x1 + 6), self.out_width - 80)), int(min(max(4, y1 + 4), out_h - 12))
                cv2.putText(img, f"{en} {txt.split(' ')[1] if ' ' in txt else ''}", (tx, ty),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(img, f"{en} {txt.split(' ')[1] if ' ' in txt else ''}", (tx, ty),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (235, 55, 55) if color == "red" else (60, 110, 235),
                            1, cv2.LINE_AA)
            cv2.putText(img, f"RM 2027 detector | det {len(dets)} | {t_sec:.2f}s", (10, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, f"RM 2027 detector | det {len(dets)} | {t_sec:.2f}s", (10, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (235, 235, 235), 1, cv2.LINE_AA)
        return img


class VideoSink:
    """Write BGR frames to mp4. Prefers GStreamer x264 (small H.264 files),
    falls back to OpenCV mp4v."""

    def __init__(self, path: str, width: int, height: int, fps: float, bitrate_kbps: int = 3000):
        self.path = path
        self.width = width
        self.height = height
        self.fps = fps
        self.proc = None
        self.writer = None
        self.kind = "none"
        os.makedirs(os.path.dirname(os.path.abspath(path)) or ".", exist_ok=True)
        gst = self._try_gst(path, width, height, fps, bitrate_kbps)
        if gst is not None:
            self.proc = gst
            self.kind = "gstreamer-x264"
        else:
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            self.writer = cv2.VideoWriter(path, fourcc, fps, (width, height))
            if self.writer.isOpened():
                self.kind = "opencv-mp4v"
            else:
                self.writer = None

    def _try_gst(self, path, width, height, fps, bitrate_kbps):
        import shutil
        if shutil.which("gst-launch-1.0") is None:
            return None
        num, den = (fps, 1) if abs(fps - round(fps)) < 1e-6 else (int(round(fps * 1000)), 1000)
        cmd = [
            "gst-launch-1.0", "-q", "-e", "fdsrc", "fd=0", "!",
            "rawvideoparse", "format=bgr", f"width={width}", f"height={height}",
            f"framerate={num}/{den}", "!", "videoconvert", "!",
            "x264enc", "speed-preset=veryfast", f"bitrate={int(bitrate_kbps)}", "key-int-max=60", "!",
            "mp4mux", "!", "filesink", f"location={path}",
        ]
        try:
            return subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
        except Exception:
            return None

    def write(self, frame: np.ndarray):
        if self.proc is not None:
            self.proc.stdin.write(np.ascontiguousarray(frame).tobytes())
        elif self.writer is not None:
            self.writer.write(frame)

    def close(self):
        if self.proc is not None:
            try:
                self.proc.stdin.close()
            except Exception:
                pass
            try:
                self.proc.wait(timeout=120)
            except Exception:
                self.proc.kill()
            self.proc = None
        if self.writer is not None:
            self.writer.release()
            self.writer = None


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------
def _corner_jitter(track: List[Tuple[int, np.ndarray]]) -> List[float]:
    """Second-difference noise estimate (px) for a run of (frame, corners)."""
    vals = []
    for i in range(1, len(track) - 1):
        f0, c0 = track[i - 1]
        f1, c1 = track[i]
        f2, c2 = track[i + 1]
        if f1 - f0 != f2 - f1:
            continue
        d2 = c2 - 2.0 * c1 + c0
        vals.append(float(np.sqrt(np.mean(d2 ** 2) / 6.0)))
    return vals


def compute_metrics(frames: List[Dict[str, Any]], fps_src: float, elapsed_detect: float,
                    width: int, height: int, distractor_boxes: Optional[Dict[str, Tuple[int, int, int, int]]] = None):
    def to_orig_box(b):
        if width == 3840 and height == 2160:
            return b
        sx, sy = width / 3840.0, height / 2160.0
        return (b[0] * sx, b[1] * sy, b[2] * sx, b[3] * sy)

    dboxes = {k: to_orig_box(v) for k, v in (distractor_boxes or {}).items()}
    n_frames = len(frames)
    # typical frame step (stride) of the processed frames, used for track linking
    _diffs = [frames[i + 1]["frame"] - frames[i]["frame"] for i in range(len(frames) - 1)]
    step = int(statistics.median(_diffs)) if _diffs else 1
    step = max(1, step)
    max_gap = step + 1
    n_any = 0
    n_front = 0
    n_side_only = 0
    n_det = 0
    n_front_det = 0
    n_side_det = 0
    color_counts: Dict[str, int] = {}
    num_counts: Dict[str, int] = {}
    front_num_counts: Dict[str, int] = {}
    fp_distractor: Dict[str, int] = {}
    fp_other = 0
    timings: List[float] = []
    front_tracks: List[List[Tuple[int, np.ndarray]]] = []
    side_tracks: List[List[Tuple[int, np.ndarray]]] = []
    active_front: Optional[Tuple[int, np.ndarray, int]] = None
    active_side: Optional[Tuple[int, np.ndarray, int]] = None
    per_sec: Dict[int, Dict[str, Any]] = {}
    size_bins = [0, 40, 55, 70, 10000]
    size_stats = {i: {"n": 0, "num_known": 0, "num_correct1": 0} for i in range(len(size_bins) - 1)}

    for fr in frames:
        idx = fr["frame"]
        t = fr["t"]
        dets = fr["detections"]
        timings.append(fr.get("ms", 0.0))
        sec = int(t)
        ps = per_sec.setdefault(sec, {"frames": 0, "with_det": 0, "front": 0, "num_known": 0, "num1": 0})
        ps["frames"] += 1
        if dets:
            n_any += 1
            ps["with_det"] += 1
        fronts = []
        sides = []
        for d in dets:
            n_det += 1
            c = np.asarray(d["corners"], dtype=np.float64)
            size = float(min(np.linalg.norm(c[1] - c[0]), np.linalg.norm(c[3] - c[0])))
            center = c.mean(axis=0)
            is_front = size >= 35.0
            # distractor audit (only for detections in the known static regions)
            hit = None
            for name, (x0, y0, x1, y1) in dboxes.items():
                if x0 <= center[0] <= x1 and y0 <= center[1] <= y1:
                    hit = name
                    break
            if hit is not None:
                fp_distractor[hit] = fp_distractor.get(hit, 0) + 1
            color_counts[d["color"]] = color_counts.get(d["color"], 0) + 1
            num_counts[d["number"]] = num_counts.get(d["number"], 0) + 1
            if is_front:
                fronts.append(d)
                n_front_det += 1
                ps["front"] += 1
                front_num_counts[d["number"]] = front_num_counts.get(d["number"], 0) + 1
                if d["number"]:
                    ps["num_known"] += 1
                if d["number"] == "1":
                    ps["num1"] += 1
                bi = bisect_bin(size_bins, size)
                size_stats[bi]["n"] += 1
                if d["number"]:
                    size_stats[bi]["num_known"] += 1
                if d["number"] == "1":
                    size_stats[bi]["num_correct1"] += 1
            else:
                sides.append(d)
                n_side_det += 1
        if fronts:
            n_front += 1
            best = max(fronts, key=lambda d: d["confidence"])
            c = np.asarray(best["corners"], dtype=np.float64)
            if active_front is not None and idx - active_front[0] <= max_gap and \
                    np.linalg.norm(c.mean(axis=0) - active_front[1].mean(axis=0)) < 42.0 and \
                    best["color"] == active_front[2]:
                active_front = (idx, c, best["color"])
                front_tracks[-1].append((idx, c))
            else:
                front_tracks.append([(idx, c)])
                active_front = (idx, c, best["color"])
        else:
            active_front = None
            if sides:
                n_side_only += 1
        if sides:
            bests = max(sides, key=lambda d: d["confidence"])
            c = np.asarray(bests["corners"], dtype=np.float64)
            if active_side is not None and idx - active_side[0] <= max_gap and \
                    np.linalg.norm(c.mean(axis=0) - active_side[1].mean(axis=0)) < 42.0:
                active_side = (idx, c, 0)
                side_tracks[-1].append((idx, c))
            else:
                side_tracks.append([(idx, c)])
                active_side = (idx, c, 0)
        else:
            active_side = None

    # NMS check on "other" false positives: detections that are neither front/side
    # plates nor in distractor boxes.  In this video all non-distractor detections
    # should sit on the robot; we conservatively report the count of tiny detections.
    front_jit = [v for tr in front_tracks for v in _corner_jitter(tr)]
    side_jit = [v for tr in side_tracks for v in _corner_jitter(tr)]

    def pct(vals, q):
        if not vals:
            return None
        return float(np.percentile(vals, q))

    def summary_jit(vals):
        if not vals:
            return {}
        return {"n": len(vals), "median_px": round(float(np.median(vals)), 3),
                "p90_px": round(pct(vals, 90), 3), "rms_px": round(float(np.sqrt(np.mean(np.square(vals)))), 3)}

    front_total = max(n_front_det, 1)
    num_known = sum(v for k, v in front_num_counts.items() if k)
    out = {
        "video": {"width": width, "height": height, "fps_src": fps_src, "frames_processed": n_frames},
        "detection": {
            "frames_with_any": n_any,
            "frame_detection_rate": round(n_any / max(n_frames, 1), 4),
            "frames_with_front_plate": n_front,
            "front_plate_frame_rate": round(n_front / max(n_frames, 1), 4),
            "frames_side_plate_only": n_side_only,
            "detections_total": n_det,
            "front_detections": n_front_det,
            "side_detections": n_side_det,
            "front_per_frame": round(n_front_det / max(n_frames, 1), 3),
            "side_per_frame": round(n_side_det / max(n_frames, 1), 3),
            "detections_per_frame_hist": _hist([len(f["detections"]) for f in frames]),
        },
        "false_positives": {
            "distractor_region_hits": fp_distractor,
            "distractor_hits_total": int(sum(fp_distractor.values())),
            "note": "static distractor boxes: red plastic bucket, blue bin, small red/blue background objects",
        },
        "color_number": {
            "color_counts": color_counts,
            "number_counts_all": num_counts,
            "front_number_counts": front_num_counts,
            "front_number_known_rate": round(num_known / front_total, 4),
            "front_number_1_rate": round(front_num_counts.get("1", 0) / front_total, 4),
            "note": "ground truth for the user video: red 1 only (front + side plates)",
        },
        "corner_jitter": {
            "front": summary_jit(front_jit),
            "side": summary_jit(side_jit),
            "note": "per-corner high-frequency jitter estimate = RMS of 2nd temporal difference / sqrt(6) on consecutive tracked frames, in original pixels",
        },
        "timing": {
            "mean_ms": round(float(np.mean(timings)), 2) if timings else None,
            "median_ms": round(float(np.median(timings)), 2) if timings else None,
            "p95_ms": round(pct(timings, 95), 2) if timings else None,
            "detect_elapsed_s": round(elapsed_detect, 1),
            "throughput_fps": round(n_frames / elapsed_detect, 2) if elapsed_detect > 0 else None,
        },
        "by_second": {
            str(k): {**v,
                     "front_rate": round(v["front"] / max(v["frames"], 1), 2),
                     "num1_rate": round(v["num1"] / max(v["front"], 1), 2) if v["front"] else None}
            for k, v in sorted(per_sec.items())
        },
        "front_by_size_px": {
            f"{size_bins[i]}-{size_bins[i+1] if size_bins[i+1] < 1000 else '+'}": {
                "n": size_stats[i]["n"],
                "number_known_rate": round(size_stats[i]["num_known"] / max(size_stats[i]["n"], 1), 3),
                "number_1_rate": round(size_stats[i]["num_correct1"] / max(size_stats[i]["n"], 1), 3),
            } for i in range(len(size_bins) - 1)
        },
    }
    return out


def bisect_bin(bins, v):
    for i in range(len(bins) - 1):
        if bins[i] <= v < bins[i + 1]:
            return i
    return len(bins) - 2


def _hist(vals):
    h: Dict[str, int] = {}
    for v in vals:
        h[str(v)] = h.get(str(v), 0) + 1
    return dict(sorted(h.items(), key=lambda kv: int(kv[0])))


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="RM 2027 new-armor detector: video evaluation + annotation")
    ap.add_argument("--input", required=True, help="input video path")
    ap.add_argument("--output", default="", help="annotated output video (mp4)")
    ap.add_argument("--json", default="", help="per-frame detections JSON")
    ap.add_argument("--stats", default="", help="summary metrics JSON")
    ap.add_argument("--out-width", type=int, default=1280, help="annotated video width (default 1280)")
    ap.add_argument("--max-width", type=int, default=0,
                    help="detection processing width: if >0 and input wider, frames are downscaled for detection; "
                         "corners are mapped back to ORIGINAL pixel coordinates (default 0 = native)")
    ap.add_argument("--start", type=float, default=0.0, help="start time in seconds")
    ap.add_argument("--end", type=float, default=-1.0, help="end time in seconds (-1 = EOF)")
    ap.add_argument("--stride", type=int, default=1, help="process every Nth frame (default 1)")
    ap.add_argument("--workers", type=int, default=1, help="parallel detection workers (default 1)")
    ap.add_argument("--bitrate", type=int, default=3000, help="output video bitrate kbps (gstreamer x264)")
    ap.add_argument("--fps", type=float, default=0.0, help="output video fps (default src_fps/stride if stride>1 else src_fps)")
    ap.add_argument("--params", default="", help="JSON file with detector parameter overrides")
    ap.add_argument("--debug-dir", default="", help="directory to write representative annotated PNG frames")
    ap.add_argument("--save-png-times", default="0,4,10,18,26,34,38,42,46", help="comma separated times (s) for PNG frames")
    ap.add_argument("--no-video", action="store_true", help="skip annotated video")
    ap.add_argument("--no-json", action="store_true", help="skip per-frame JSON")
    ap.add_argument("--no-stats", action="store_true", help="skip metrics")
    ap.add_argument("--distractors", action="store_true", default=True, help="audit known distractor regions (default on for 4K video)")
    ap.add_argument("--no-distractors", dest="distractors", action="store_false")
    args = ap.parse_args()

    params: Dict[str, Any] = {}
    if args.params:
        with open(args.params) as f:
            params = json.load(f)
    # allow --max-width to downscale the detection frame
    if args.max_width and args.max_width > 0:
        params["work_max_dim"] = int(args.max_width)

    cap = cv2.VideoCapture(args.input)
    if not cap.isOpened():
        raise SystemExit(f"cannot open video: {args.input}")
    src_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    src_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    src_fps = float(cap.get(cv2.CAP_PROP_FPS)) or 30.0
    n_total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    f_start = int(round(max(0.0, args.start) * src_fps))
    f_end = n_total if args.end < 0 else min(n_total, int(round(args.end * src_fps)))
    stride = max(1, int(args.stride))
    indices = list(range(f_start, f_end, stride))
    if not indices:
        raise SystemExit("no frames selected")
    print(f"[run_video] {args.input}: {src_w}x{src_h} @ {src_fps:.2f} fps, {n_total} frames; "
          f"processing {len(indices)} frames (stride {stride}), workers={args.workers}", flush=True)

    # ---------------- detection (parallel chunks) ----------------
    t_start = time.perf_counter()
    det_map: Dict[int, Dict[str, Any]] = {}
    if args.workers <= 1 or len(indices) < 8:
        chunks = [indices]
    else:
        n_ch = min(args.workers, len(indices))
        # contiguous chunks for efficient sequential video decoding
        size = int(math.ceil(len(indices) / n_ch))
        chunks = [indices[i:i + size] for i in range(0, len(indices), size)]
    results = []
    if len(chunks) == 1:
        results.extend(_detect_chunk((args.input, chunks[0], params)))
    else:
        import multiprocessing as mp
        ctx = mp.get_context("fork") if hasattr(mp, "get_context") else mp
        with ProcessPoolExecutor(max_workers=len(chunks), mp_context=ctx) as ex:
            for r in ex.map(_detect_chunk, [(args.input, ch, params) for ch in chunks]):
                results.extend(r)
    elapsed_detect = time.perf_counter() - t_start
    for idx, dets, ms, _nc in results:
        det_map[idx] = {"detections": dets if dets is not None else [], "ms": ms}
    print(f"[run_video] detection done in {elapsed_detect:.1f}s "
          f"({len(results) / max(elapsed_detect, 1e-6):.2f} frames/s)", flush=True)

    # ---------------- annotation pass + frame JSON ----------------
    out_fps = args.fps if args.fps > 0 else (src_fps / stride if stride > 1 else src_fps)
    video_path = args.output
    if video_path and not args.no_video:
        pass
    else:
        video_path = ""
    width_out = min(int(args.out_width), src_w) if args.out_width else src_w
    height_out = int(round(src_h * width_out / float(src_w)))
    ann = Annotator(width_out)
    sink = VideoSink(video_path, width_out, height_out, out_fps, args.bitrate) if video_path else None
    if sink is not None:
        print(f"[run_video] annotated video: {video_path} ({width_out}x{height_out} @ {out_fps:.2f} fps, {sink.kind})", flush=True)

    png_times = []
    for tok in (args.save_png_times or "").split(","):
        tok = tok.strip()
        if tok:
            try:
                png_times.append(float(tok))
            except ValueError:
                pass
    frames_json: List[Dict[str, Any]] = []
    cap = cv2.VideoCapture(args.input)
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
    cur = -1
    saved_png = set()
    t_ann = time.perf_counter()
    for k, idx in enumerate(indices):
        if cur < idx:
            # sequential read/grab to idx
            if idx - cur > 12:
                cap.set(cv2.CAP_PROP_POS_FRAMES, idx)
                cur = idx - 1
            while cur < idx:
                ok = cap.grab()
                if not ok:
                    break
                cur += 1
        ok, frame = cap.read()
        cur = idx
        if not ok or frame is None:
            continue
        info = det_map.get(idx, {"detections": [], "ms": 0.0})
        dets = info["detections"]
        t_sec = idx / src_fps
        if not args.no_json or sink is not None or args.debug_dir or png_times:
            frames_json.append({
                "frame": idx, "t": round(t_sec, 4),
                "detections": dets,
                "ms": round(float(info["ms"]), 2),
            })
        if sink is not None:
            img = ann.draw(frame, dets, idx, t_sec, out_fps)
            sink.write(img)
        if args.debug_dir:
            for tt in png_times:
                if tt not in saved_png and abs(t_sec - tt) <= 0.5 * stride / src_fps + 1e-6:
                    img = ann.draw(frame, dets, idx, t_sec, out_fps)
                    os.makedirs(args.debug_dir, exist_ok=True)
                    p = os.path.join(args.debug_dir, f"frame_{idx:05d}_t{t_sec:05.2f}s.png")
                    cv2.imwrite(p, img)
                    saved_png.add(tt)
                    print(f"[run_video] saved {p} ({len(dets)} dets)", flush=True)
    cap.release()
    if sink is not None:
        sink.close()
        size_mb = os.path.getsize(video_path) / (1024 * 1024)
        print(f"[run_video] video written ({size_mb:.1f} MB, {sink.kind}) in {time.perf_counter() - t_ann:.1f}s", flush=True)
    else:
        print(f"[run_video] annotation pass done in {time.perf_counter() - t_ann:.1f}s", flush=True)

    # ---------------- JSON + metrics ----------------
    if args.json and not args.no_json:
        os.makedirs(os.path.dirname(os.path.abspath(args.json)) or ".", exist_ok=True)
        with open(args.json, "w") as f:
            json.dump({"input": args.input, "width": src_w, "height": src_h, "fps": src_fps,
                       "stride": stride, "detector_params": {**nad.DEFAULT_PARAMS, **params},
                       "frames": frames_json}, f, ensure_ascii=False)
        print(f"[run_video] JSON: {args.json} ({len(frames_json)} frames)", flush=True)
    if args.stats and not args.no_stats:
        dboxes = DISTRACTORS_4K if args.distractors else None
        metrics = compute_metrics(frames_json, src_fps, elapsed_detect, src_w, src_h, dboxes)
        metrics["outputs"] = {"video": video_path or None, "json": args.json or None,
                              "debug_dir": args.debug_dir or None}
        metrics["params"] = {k: (list(v) if isinstance(v, tuple) else v) for k, v in {**nad.DEFAULT_PARAMS, **params}.items()}
        os.makedirs(os.path.dirname(os.path.abspath(args.stats)) or ".", exist_ok=True)
        with open(args.stats, "w") as f:
            json.dump(metrics, f, ensure_ascii=False, indent=2)
        print("[run_video] summary metrics:")
        print(json.dumps({k: metrics[k] for k in ("detection", "false_positives", "color_number",
                                                  "corner_jitter", "timing") if k in metrics},
                         ensure_ascii=False, indent=2))
        print(f"[run_video] metrics JSON: {args.stats}", flush=True)


if __name__ == "__main__":
    main()
