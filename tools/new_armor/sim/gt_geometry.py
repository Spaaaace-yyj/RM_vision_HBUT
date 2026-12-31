#!/usr/bin/env python3
"""Ground-truth geometry for the RM 2027 new-armor simulation evaluation.

Everything here is derived from the simulator's *published* state, never from
pixels:

  * target kinematics: exact formulas from `src/new_armor.cpp`
    (rotor angle theta(t) = initial_angle + angular_speed * t; plate i at
    Rz(theta) * (r*cos(i*pi/2), r*sin(i*pi/2), h) with orientation
    Rz(theta) * Rz(i*pi/2) * Ry(-tilt); local +X = front normal, +Y = viewer
    right, +Z = up);
  * camera pose: composed from `/tf` (world->base->yaw->pitch) and `/tf_static`
    (pitch->camera->camera_optical) recorded next to every frame;
  * projection: pinhole, zero-based pixel centres, K from `/camera_info`
    (the simulator publishes distortion = 0 and renders with exactly this K).

Corner semantics (same as BRIEF):
  ring_outer : outer envelope of the 64-LED ring, i.e. tangent rectangle of the
               LED lens bases: +-56.2 mm (y) x +-49.8 mm (z), on the LED base
               plane x = +2.5 mm (screen plane).  Mesh-true size 112.4 x 99.6 mm.
  opening    : inner bezel opening 111 x 96 mm at the front bezel plane x=+5 mm
               (+-55.5, +-48.0 mm; virtual corner = intersection of the straight
               top/left edges, chamfer 5 mm).
  ring_emissive: flat emissive top face of the LED lenses (r_top=1.45 mm):
               111.5 x 98.7 mm at x = +3.35 mm (alternative reference).
All three are 4 coplanar points; ring_outer is the primary GT per BRIEF.
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field

import numpy as np

# ---------------------------------------------------------------------------
# geometry primitives
# ---------------------------------------------------------------------------

def Rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def Ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def quat_to_R(q) -> np.ndarray:
    """Quaternion (w, x, y, z) -> 3x3 rotation (same convention as MuJoCo)."""
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n == 0:
        return np.eye(3)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def tf_matrix(t, q) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_to_R(q)
    T[:3, 3] = [float(v) for v in t]
    return T


def inv_tf(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ T[:3, 3]
    return out


# ---------------------------------------------------------------------------
# recorded TF access
# ---------------------------------------------------------------------------

@dataclass
class TfLog:
    """Dynamic /tf log + static transforms; lookup by image stamp."""
    rows: list = field(default_factory=list)      # [(stamp_ns, {child: T})]
    static: dict = field(default_factory=dict)    # {child: T}

    @classmethod
    def load(cls, capture_dir: str) -> "TfLog":
        log = cls()
        static_path = os.path.join(capture_dir, "tf_static.json")
        static_tfs = None
        if os.path.exists(static_path):
            try:
                static_tfs = json.load(open(static_path)).get("transforms")
            except Exception:
                static_tfs = None
        if not static_tfs or not {"camera_link", "camera_optical_frame"} <= {t["child"] for t in static_tfs}:
            # recorder killed mid-write: fall back to the full copy in run_info.json
            ri = os.path.join(capture_dir, "run_info.json")
            if os.path.exists(ri):
                try:
                    static_tfs = json.load(open(ri)).get("tf_static", {}).get("transforms")
                except Exception:
                    static_tfs = None
        if static_tfs:
            for tr in static_tfs:
                # key by child; static chain pitch->camera->optical, pitch->muzzle
                log.static[tr["child"]] = tf_matrix(tr["t"], tr["q"])
        if "camera_link" not in log.static or "camera_optical_frame" not in log.static:
            # Another node on the same DDS domain (e.g. a bringup static_transform_publisher)
            # may have overwritten /tf_static; the sim's gimbal TF constants are fixed.
            log.static["camera_link"] = tf_matrix([0.14, 0.0, 0.08], [1.0, 0.0, 0.0, 0.0])
            log.static["camera_optical_frame"] = tf_matrix([0.04, 0.0, 0.0],
                                                           [-0.5, 0.5, -0.5, 0.5])
            log.static.setdefault("muzzle_link", tf_matrix([0.48, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]))
        tf_path = os.path.join(capture_dir, "tf.jsonl")
        if os.path.exists(tf_path):
            for line in open(tf_path):
                line = line.strip()
                if not line:
                    continue
                msg = json.loads(line)
                m = {}
                for tr in msg["transforms"]:
                    m[(tr["parent"], tr["child"])] = tf_matrix(tr["t"], tr["q"])
                log.rows.append((msg["stamp_ns"], m))
        log.rows.sort(key=lambda r: r[0])
        return log

    def world_to_optical(self, stamp_ns: int, stamp_tol_ns: int = 500_000_000):
        """Return (T_opt_world, T_world_opt, alignment_error_ns).

        The GT captures keep the gimbal static, so the nearest /tf message is
        used; a generous 500 ms tolerance covers the recorder stopping a few
        /tf messages before the final image.  The actual gap is stored per
        frame as camera.tf_align_ms (should be a few ms for all normal frames).

        TF messages follow the ROS convention: a transform parent->child maps
        child-frame points into the parent frame, so chaining
        world->base->yaw->pitch->camera->optical gives T_world_optical (maps
        optical coordinates to world; its translation is the camera position in
        world and its columns are the optical axes in world).  Projection needs
        T_opt_world = inv(T_world_optical).
        """
        if not self.rows:
            raise RuntimeError("no /tf rows recorded")
        stamps = [r[0] for r in self.rows]
        # binary search nearest
        import bisect
        i = bisect.bisect_left(stamps, stamp_ns)
        cand = [j for j in (i - 1, i) if 0 <= j < len(stamps)]
        j = min(cand, key=lambda k: abs(stamps[k] - stamp_ns))
        err = stamps[j] - stamp_ns
        if abs(err) > stamp_tol_ns:
            raise RuntimeError(
                f"no /tf within {stamp_tol_ns/1e6:.1f} ms of image stamp ({err/1e6:.2f} ms)")
        m = self.rows[j][1]
        # world -> base -> yaw -> pitch
        T = m[("world", "base_link")] @ m[("base_link", "yaw_link")] @ m[("yaw_link", "pitch_link")]
        # pitch -> camera -> optical
        T = T @ self.static["camera_link"] @ self.static["camera_optical_frame"]
        return inv_tf(T), T, err


# ---------------------------------------------------------------------------
# target kinematics / model
# ---------------------------------------------------------------------------

# official model geometry (mm -> m), from tools/build_new_armor_assets.py
HALF_Y_RING = 0.0562     # LED ring outer envelope (base lens radius 1.95 mm)
HALF_Z_RING = 0.0498
HALF_Y_OPEN = 0.0555     # 111 mm inner bezel opening
HALF_Z_OPEN = 0.0480     # 96 mm
HALF_Y_EMIT = 0.05574    # flat emissive top face (r_top=1.45 mm)
HALF_Z_EMIT = 0.04934
X_SCREEN = 0.0025        # LED base / screen plane
X_BEZEL = 0.0050         # front bezel / opening plane
X_EMIT = 0.00335         # LED top face plane


def rect3d(half_y: float, half_z: float, x: float) -> np.ndarray:
    """TL, TR, BR, BL in the plate frame (X normal out, Y viewer right, Z up)."""
    return np.array([
        [x, -half_y, +half_z],
        [x, +half_y, +half_z],
        [x, +half_y, -half_z],
        [x, -half_y, -half_z],
    ], dtype=np.float64)


MODELS_3D = {
    "ring_outer": rect3d(HALF_Y_RING, HALF_Z_RING, X_SCREEN),     # primary (112.4 x 99.6 mm)
    "opening": rect3d(HALF_Y_OPEN, HALF_Z_OPEN, X_BEZEL),         # 111 x 96 mm
    "ring_emissive": rect3d(HALF_Y_EMIT, HALF_Z_EMIT, X_EMIT),    # 111.5 x 98.7 mm
    "brief_112.7x97.4": rect3d(0.05635, 0.0487, X_SCREEN),        # BRIEF's approximate number
}


def plate_poses(target: dict, t_sim: float):
    """World poses of the 4 new-armor plates at sim time t.

    target keys: x,y,z,r1,r2,h1,h2,tilt(deg),speed(rad/s),angle(rad)
    Returns list of dicts: center(3), R(3x3), normal(3), view_dir(3), id.
    """
    cx, cy, cz = float(target["x"]), float(target["y"]), float(target["z"])
    theta = float(target["angle"]) + float(target["speed"]) * t_sim
    tilt = math.radians(float(target["tilt"]))
    plates = []
    for i in range(4):
        phase = i * math.pi / 2
        r = float(target["r2"] if i % 2 else target["r1"])
        h = float(target["h2"] if i % 2 else target["h1"])
        center = np.array([cx, cy, cz]) + Rz(theta) @ np.array([r * math.cos(phase), r * math.sin(phase), h])
        R = Rz(theta) @ Rz(phase) @ Ry(-tilt)
        plates.append(dict(id=i, center=center, R=R, normal=R[:, 0].copy()))
    return plates


# ---------------------------------------------------------------------------
# projection / per-frame GT
# ---------------------------------------------------------------------------

def project_points(points_plate: np.ndarray, center, R, T_w_opt, K):
    """Project plate-frame points to image. Returns (uv[N,2], z_opt[N], p_opt[N,3])."""
    p_w = (R @ points_plate.T).T + center
    p_opt = (T_w_opt[:3, :3] @ p_w.T).T + T_w_opt[:3, 3]
    z = p_opt[:, 2]
    uv = np.empty((len(points_plate), 2))
    fx, fy, cx, cy = K
    uv[:, 0] = fx * p_opt[:, 0] / z + cx
    uv[:, 1] = fy * p_opt[:, 1] / z + cy
    return uv, z, p_opt


def poly_area(uv: np.ndarray) -> float:
    x, y = uv[:, 0], uv[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def clip_poly_area(uv: np.ndarray, w: int, h: int) -> float:
    """Area of convex polygon clipped to the image rectangle (Sutherland-Hodgman)."""
    def clip(poly, inside, inter):
        out = []
        n = len(poly)
        for k in range(n):
            a, b = poly[k], poly[(k + 1) % n]
            ia, ib = inside(a), inside(b)
            if ia:
                out.append(a)
                if not ib:
                    out.append(inter(a, b))
            elif ib:
                out.append(inter(a, b))
        return out

    def inter_x(x0):
        def f(a, b):
            t = (x0 - a[0]) / (b[0] - a[0])
            return np.array([x0, a[1] + t * (b[1] - a[1])])
        return f

    def inter_y(y0):
        def f(a, b):
            t = (y0 - a[1]) / (b[1] - a[1])
            return np.array([a[0] + t * (b[0] - a[0]), y0])
        return f

    poly = [np.array(p, dtype=float) for p in uv]
    for inside, inter in [
        (lambda p: p[0] >= 0, inter_x(0.0)),
        (lambda p: p[0] <= w - 1, inter_x(w - 1.0)),
        (lambda p: p[1] >= 0, inter_y(0.0)),
        (lambda p: p[1] <= h - 1, inter_y(h - 1.0)),
    ]:
        if len(poly) < 3:
            return 0.0
        poly = clip(poly, inside, inter)
    if len(poly) < 3:
        return 0.0
    return abs(poly_area(np.array(poly)))


@dataclass
class FrameGt:
    frame: int
    file: str
    stamp_ns: int
    sim_time: float
    target: dict = field(default_factory=dict)
    camera: dict = field(default_factory=dict)
    plates: list = field(default_factory=list)
    extreme: list = field(default_factory=list)

    def to_json(self):
        return {
            "frame": self.frame, "file": self.file, "stamp_ns": self.stamp_ns,
            "sim_time": self.sim_time, "target": self.target,
            "camera": self.camera, "plates": self.plates, "extreme": self.extreme,
        }


def compute_frame_gt(capture_dir: str, meta: dict, target: dict, camera_info: dict,
                     tf_log: TfLog, require_facing: float = 0.0) -> FrameGt:
    """Compute GT plates for one recorded frame.

    target: scenario target dict (number, color, x, y, z, r1, r2, h1, h2,
            tilt, speed, angle, whiteness).
    Returns all plates facing the camera with a non-trivial projected area in
    `plates` (view angle <= 70 deg, clipped area >= 200 px^2, centre in image)
    and the remaining camera-facing/edge plates in `extreme` (for optional
    credit and for debugging; not required for recall).
    """
    w, h = int(meta["width"]), int(meta["height"])
    K = (camera_info["k"][0], camera_info["k"][4], camera_info["k"][2], camera_info["k"][5])
    T_w_opt, T_world_opt, tf_err = tf_log.world_to_optical(int(meta["stamp_ns"]))
    cam_pos = T_world_opt[:3, 3]           # camera optical centre in world
    t_sim = float(meta["sim_time"])
    plates = plate_poses(target, t_sim)
    out = FrameGt(frame=int(meta["index"]), file=meta["file"], stamp_ns=int(meta["stamp_ns"]),
                  sim_time=t_sim)
    out.target = dict(number=int(target["number"]), color=str(target["color"]),
                      rot_angle_rad=float(target["angle"]) + float(target["speed"]) * t_sim)
    R_w_opt = T_world_opt[:3, :3]
    fwd = R_w_opt[:, 2]                    # optical +Z (forward) in world
    out.camera = {
        "pos_world": cam_pos.tolist(),
        "R_world_optical": R_w_opt.tolist(),
        "K": list(K), "width": w, "height": h,
        "tf_align_ms": tf_err * 1e-6,
        "yaw_deg": math.degrees(math.atan2(fwd[1], fwd[0])),
        "pitch_deg": math.degrees(math.asin(max(-1.0, min(1.0, fwd[2])))),
    }
    for p in plates:
        v = cam_pos - p["center"]
        dist = float(np.linalg.norm(v))
        v_hat = v / dist
        cos_view = float(np.dot(p["normal"], v_hat))
        view_deg = math.degrees(math.acos(max(-1.0, min(1.0, cos_view))))
        if cos_view <= 0:
            continue  # back-facing
        uv_ring, z_ring, _ = project_points(MODELS_3D["ring_outer"], p["center"], p["R"], T_w_opt, K)
        if np.any(z_ring <= 0.05):
            continue
        uv_open, _, _ = project_points(MODELS_3D["opening"], p["center"], p["R"], T_w_opt, K)
        uv_emit, _, _ = project_points(MODELS_3D["ring_emissive"], p["center"], p["R"], T_w_opt, K)
        uv_brief, _, _ = project_points(MODELS_3D["brief_112.7x97.4"], p["center"], p["R"], T_w_opt, K)
        uv_center = np.array([[uv_ring[:, 0].mean(), uv_ring[:, 1].mean()]])
        area = abs(poly_area(uv_ring))
        area_clip = clip_poly_area(uv_ring, w, h)
        c_in = bool(0 <= uv_center[0, 0] < w and 0 <= uv_center[0, 1] < h)
        center_opt = T_w_opt[:3, :3] @ p["center"] + T_w_opt[:3, 3]
        # center projected through the true 3D centre (parallax-correct)
        u_c = K[0] * center_opt[0] / center_opt[2] + K[2]
        v_c = K[1] * center_opt[1] / center_opt[2] + K[3]
        rec = {
            "plate": p["id"],
            "view_deg": view_deg,
            "dist_m": dist,
            "center_world": p["center"].tolist(),
            "R_world_plate": p["R"].tolist(),
            "center_px": [float(u_c), float(v_c)],
            "ring_outer": uv_ring.tolist(),
            "opening": uv_open.tolist(),
            "ring_emissive": uv_emit.tolist(),
            "brief_112.7x97.4": uv_brief.tolist(),
            "area_px2": area,
            "area_clipped_px2": area_clip,
            "in_frame": c_in,
        }
        required = (view_deg <= 70.0 and area_clip >= 200.0 and c_in and
                    area_clip >= 0.5 * area)
        if required:
            out.plates.append(rec)
        else:
            out.extreme.append(rec)
    return out
