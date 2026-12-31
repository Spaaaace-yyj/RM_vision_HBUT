#!/usr/bin/env python3
"""End-to-end self-aim verification against the RM auto_aim simulator.

Three sources:
  --source gt        Aim from simulator ground truth (target kinematics + /clock
                     + /tf), publish /gimbal/target_yaw, /gimbal/target_pitch,
                     /gimbal/fire.  Validates the whole sim self-aim loop and gives
                     an upper-bound hit rate; no detector needed.
  --source detector  Aim from /image_raw with tools/new_armor/detector
                     (detect -> PnP -> world target -> ballistic aim -> fire).
  --source monitor   Do not publish gimbal commands; only record /sim/statistics,
                     /sim/projectile_hit and optional external topics (e.g. the
                     C++ /detector/armors, /tracker/target) for the bringup launch.

Aiming model (matches the simulator, see projectile_pool.cpp / gimbal.xml):
  * pivot at base + (0, 0, 0.26) m (base->yaw 0.12, yaw->pitch 0.14);
  * muzzle at pitch frame (0.48, 0, 0) m, projectile speed 25 m/s along muzzle +X;
  * gravity -9.81 m/s^2 on projectiles -> low-arc ballistic pitch;
  * yaw/pitch servo max speed 8 rad/s; fire 15 Hz; hitbox 135x125 mm on each plate.
Publishing yaw/pitch/fire requires the simulator in auto mode (initial_mode: auto).

Outputs `<out>/report.json`, `<out>/trace.jsonl`, `<out>/hits.jsonl`.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Float64, String, UInt64
from tf2_msgs.msg import TFMessage

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.dirname(HERE)
sys.path.insert(0, SIM_DIR)
from gt_geometry import (Rz, Ry, MODELS_3D, inv_tf, plate_poses, project_points,
                         tf_matrix)  # noqa: E402
from eval_detector import FileDetector, MockDetector, pnp_ring  # noqa: E402

PIVOT_Z = 0.12 + 0.14
MUZZLE_X = 0.48
BULLET_SPEED = 25.0
GRAVITY = 9.81
PITCH_MIN, PITCH_MAX = -0.523598775598299, 0.785398163397448
FIRE_ANGLE_TOL = 0.010          # rad, fire only when |aim error| below this
LATENCY = 0.02                  # s, small processing/latency allowance


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def ballistic_pitch(d: float, h: float, v: float = BULLET_SPEED, g: float = GRAVITY):
    """Low-arc pitch (rad) and flight time so a projectile from height 0 hits
    height h at horizontal distance d.  h is target height minus muzzle height."""
    if d <= 1e-3 or v <= 1e-6:
        return None
    a = g * d * d / (2.0 * v * v)
    b = -d
    c = a + h
    disc = b * b - 4.0 * a * c
    if disc < 0:
        return None
    sd = math.sqrt(disc)
    sols = []
    for T in ((-b + sd) / (2 * a), (-b - sd) / (2 * a)):
        p = math.atan(T)
        cp = math.cos(p)
        if cp <= 1e-6:
            continue
        tof = d / (v * cp)
        if tof > 0:
            sols.append((tof, p))
    return min(sols) if sols else None


def solve_aim(target_w, pivot, base_R, v=BULLET_SPEED, g=GRAVITY):
    """Yaw/pitch so the bullet launched at the muzzle hits target_w.

    Iterates the muzzle position (which itself rotates with yaw/pitch) and the
    ballistic low-arc solution for the horizontal distance/height from the
    muzzle to the target.
    """
    pivot = np.asarray(pivot, dtype=float)
    target_w = np.asarray(target_w, dtype=float)
    dvec = target_w - pivot
    yaw = math.atan2(dvec[1], dvec[0])
    pitch = 0.0
    tof = 0.0
    M = pivot.copy()
    for _ in range(6):
        M = pivot + base_R @ (Rz(yaw) @ Ry(pitch) @ np.array([MUZZLE_X, 0.0, 0.0]))
        dv = target_w - M
        d = math.hypot(dv[0], dv[1])
        res = ballistic_pitch(d, dv[2], v, g)
        if res is None:
            return None
        new_tof, new_pitch = res
        new_yaw = math.atan2(dv[1], dv[0])
        converged = abs(new_yaw - yaw) < 1e-6 and abs(new_pitch - pitch) < 1e-6
        yaw, pitch, tof = new_yaw, new_pitch, new_tof
        if converged:
            break
    if not (PITCH_MIN <= pitch <= PITCH_MAX):
        return None
    return dict(yaw=wrap(yaw), pitch=pitch, tof=tof, muzzle=M)


class SelfAim(Node):
    def __init__(self, args):
        super().__init__("new_armor_self_aim")
        self.args = args
        self.out = args.out
        os.makedirs(self.out, exist_ok=True)
        self.trace_f = open(os.path.join(self.out, "trace.jsonl"), "w")
        self.hits_f = open(os.path.join(self.out, "hits.jsonl"), "w")
        self.start_wall = time.time()
        self.tf_dyn = {}
        self.tf_static = {}
        self.camera_info = None
        self.clock_ns = 0
        self.joints = None
        self.yaw_actual = 0.0
        self.pitch_actual = 0.0
        self.stats = None
        self.stats_count = 0
        self.stats_first_wall = None
        self.hit_events = []
        self.shot_count = 0
        self.msg_counts = collections.Counter()
        self.watch_last = {}
        self.watch_examples = collections.defaultdict(list)
        self.last_clock_wall = time.time()
        self.images = 0
        self.new_image = False
        self.img = None
        self.img_stamp = 0.0
        self.img_wall = 0.0
        self.last_det_wall = 0.0
        self.last_target = None
        self.target_hist = collections.deque(maxlen=16)
        self.track = None
        self.trace_rows = 0
        self.aim_errors = []
        # detector / GT state
        self.target_cfg = None
        cfg_path = os.path.join(SIM_DIR, "configs", f"{args.scenario}.json")
        if os.path.exists(cfg_path):
            self.target_cfg = json.load(open(cfg_path))["target"]
        # 跟踪质量诊断（monitor 模式记录 /tracker/target 与 /detector/armors 的统计）
        self.mon = dict(
            armors_msgs=0, armors_empty=0, armors_age=[],
            target_msgs=0, target_tracking=0, target_age=[], target_ids=collections.Counter(),
            center_err=[], yaw_err_deg=[], vyaw_err=[], plate_err=[], plate_err_max=[],
            aim_miss=[], aim_lat=[], aim_rad=[], aim_vert=[],
            lost_events=0, track_gaps=[], tracking_time=0.0,
            _prev_trk=False, _first_trk_wall=None, _last_trk_wall=None, _trk_since=None,
        )
        self.tracker_f = None
        self.detector = None
        self.aim_plate = None
        self.det_stats = collections.Counter()
        self.det_times = []

        # ---- subscriptions ------------------------------------------------
        self.create_subscription(Image, "/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/tf", self.on_tf,
                                 QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(TFMessage, "/tf_static", self.on_tf_static,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Clock, "/clock", self.on_clock,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(JointState, "/joint_states", self.on_joints, 20)
        self.create_subscription(String, "/sim/statistics", self.on_stats, 20)
        self.create_subscription(String, "/sim/projectile_hit", self.on_hit, 50)
        self.create_subscription(UInt64, "/sim/armor_hit_count", self.on_hitcount, 10)
        self.create_subscription(Float64, "/sim/armor_hit_rate", self.on_hitrate, 10)
        self.switches = {}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, key in [("/sim/new_armor_enabled", "new_armor_enabled"),
                           ("/sim/armor_enabled", "armor_enabled")]:
            self.create_subscription(Bool, topic, lambda msg, k=key: self.on_switch(k, msg), latched)

        # ---- publishers (only for active aiming) --------------------------
        self.pub_yaw = self.pub_pitch = self.pub_fire = None
        if args.source in ("gt", "detector"):
            cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.VOLATILE)
            self.pub_yaw = self.create_publisher(Float64, "/gimbal/target_yaw", cmd_qos)
            self.pub_pitch = self.create_publisher(Float64, "/gimbal/target_pitch", cmd_qos)
            self.pub_fire = self.create_publisher(Bool, "/gimbal/fire", cmd_qos)

        # ---- optional watched topics (e.g. C++ /detector/armors) ----------
        if args.watch:
            self.setup_watch(args.watch)

        if args.source == "detector":
            det_spec = args.detector or os.path.join(SIM_DIR, "..", "detector",
                                                     "new_armor_detector.py")
            if det_spec in ("mock-gt", "mock-jitter"):
                self.detector = MockDetector(mode=det_spec.split("-")[1])
            else:
                self.detector = FileDetector(os.path.abspath(det_spec))
            self.get_logger().info(f"detector: {det_spec}")

        # control timer (50 Hz) and trace timer (5 Hz)
        self.create_timer(0.02, self.tick)
        self.create_timer(0.2, self.trace_tick)

    # ------------------------------------------------------------------ subs
    def on_tf(self, msg):
        for tr in msg.transforms:
            self.tf_dyn[(tr.header.frame_id, tr.child_frame_id)] = tf_matrix(
                [tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z],
                [tr.transform.rotation.w, tr.transform.rotation.x,
                 tr.transform.rotation.y, tr.transform.rotation.z])

    def on_tf_static(self, msg):
        for tr in msg.transforms:
            self.tf_static[tr.child_frame_id] = tf_matrix(
                [tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z],
                [tr.transform.rotation.w, tr.transform.rotation.x,
                 tr.transform.rotation.y, tr.transform.rotation.z])

    def on_info(self, msg):
        self.camera_info = dict(k=list(msg.k), width=msg.width, height=msg.height,
                                stamp_ns=int(msg.header.stamp.sec) * 10**9 + msg.header.stamp.nanosec)

    def on_clock(self, msg):
        self.clock_ns = int(msg.clock.sec) * 10**9 + msg.clock.nanosec
        self.last_clock_wall = time.time()
        self.msg_counts["clock"] += 1

    def on_joints(self, msg):
        if len(msg.position) >= 2:
            self.joints = dict(stamp_ns=int(msg.header.stamp.sec) * 10**9 + msg.header.stamp.nanosec,
                               yaw=float(msg.position[0]), pitch=float(msg.position[1]))
            self.yaw_actual, self.pitch_actual = self.joints["yaw"], self.joints["pitch"]
        self.msg_counts["joint_states"] += 1

    def on_stats(self, msg):
        self.msg_counts["statistics"] += 1
        try:
            self.stats = json.loads(msg.data)
            self.stats_count += 1
            if self.stats_first_wall is None:
                self.stats_first_wall = time.time()
        except Exception:
            pass

    def on_hit(self, msg):
        self.msg_counts["projectile_hit"] += 1
        try:
            ev = json.loads(msg.data)
        except Exception:
            ev = {"raw": msg.data}
        ev["_wall"] = time.time()
        self.hit_events.append(ev)
        self.hits_f.write(json.dumps(ev) + "\n")
        self.hits_f.flush()

    def on_hitcount(self, msg):
        self.msg_counts["armor_hit_count"] += 1
        self.shot_count = int(msg.data)

    def on_hitrate(self, msg):
        self.msg_counts["armor_hit_rate"] += 1

    def on_switch(self, key, msg):
        self.switches[key] = bool(msg.data)

    def on_image(self, msg):
        h, w = int(msg.height), int(msg.width)
        if msg.encoding == "rgb8":
            rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
            bgr = rgb[:, :, ::-1].copy()
        elif msg.encoding == "bgr8":
            bgr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
        else:
            return
        self.images += 1
        self.msg_counts["image"] += 1
        self.img = bgr
        self.img_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.img_wall = time.time()
        self.new_image = True

    def setup_watch(self, topics):
        types = {}
        for _ in range(3):
            try:
                out = subprocess.run(["ros2", "topic", "list", "-t"], capture_output=True,
                                     text=True, timeout=6).stdout
                for line in out.splitlines():
                    parts = line.split()
                    if len(parts) >= 2:
                        types[parts[0]] = parts[1].strip("[]")
            except Exception:
                pass
            if all(t.split(":")[0] in types for t in topics):
                break
            time.sleep(0.5)
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.utilities import get_message
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        for spec in topics:
            topic, _, tstr = spec.partition(":")
            if not tstr:
                tstr = types.get(topic)
            if not tstr:
                self.get_logger().warn(f"watch: cannot resolve type for {topic}")
                continue
            try:
                cls = get_message(tstr)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"watch: cannot import {tstr}: {exc}")
                continue
            self.create_subscription(cls, topic,
                                     lambda msg, t=topic: self.on_watch(t, msg, message_to_ordereddict),
                                     qos)
            self.get_logger().info(f"watching {topic} ({tstr})")
        if any(t.split(":")[0] == "/tracker/target" for t in topics):
            self.tracker_f = open(os.path.join(self.out, "tracker.jsonl"), "w")

    def on_watch(self, topic, msg, convert):
        self.msg_counts[topic] += 1
        try:
            d = convert(msg)
        except Exception:
            d = {"raw": str(msg)}
        self.watch_last[topic] = dict(wall=time.time(), data=d)
        if len(self.watch_examples[topic]) < 5:
            self.watch_examples[topic].append(d)
        # ---- 跟踪/检测质量诊断（C++ 闭环）----
        if topic == "/detector/armors":
            self.mon["armors_msgs"] += 1
            if not d.get("armors"):
                self.mon["armors_empty"] += 1
            stamp = self._stamp_sec(d)
            if stamp is not None and self.clock_ns:
                self.mon["armors_age"].append(self.now_sim() - stamp)
        elif topic == "/tracker/target":
            self.mon["target_msgs"] += 1
            self.mon["target_ids"][str(d.get("id", ""))] += 1
            trk = bool(d.get("tracking")) and int(d.get("armors_num", 0)) > 0
            now_w = time.time()
            prev = self.mon["_prev_trk"]
            if trk and not prev:
                if self.mon["_last_trk_wall"] is not None:
                    gap = now_w - self.mon["_last_trk_wall"]
                    if gap > 0.15:
                        self.mon["track_gaps"].append(gap)
                if self.mon["_first_trk_wall"] is None:
                    self.mon["_first_trk_wall"] = now_w
                self.mon["_trk_since"] = now_w
            if trk:
                self.mon["_last_trk_wall"] = now_w
            elif prev:
                self.mon["lost_events"] += 1
                if self.mon["_trk_since"] is not None:
                    self.mon["tracking_time"] += now_w - self.mon["_trk_since"]
                    self.mon["_trk_since"] = None
            self.mon["_prev_trk"] = trk

            stamp = self._stamp_sec(d)
            row = dict(t=(stamp if stamp is not None else self.now_sim()),
                       wall=now_w, tracking=trk, id=str(d.get("id", "")),
                       n=int(d.get("armors_num", 0)))
            if trk:
                self.mon["target_tracking"] += 1
                if stamp is None:
                    stamp = self.now_sim()
                if self.clock_ns:
                    self.mon["target_age"].append(self.now_sim() - stamp)
                errs = self._monitor_target(d, stamp)
                if errs:
                    row.update(errs)
            if self.tracker_f:
                self.tracker_f.write(json.dumps(row) + "\n")

    # --------------------------------------------------- tracker diagnostics
    @staticmethod
    def _stamp_sec(data):
        try:
            st = data["header"]["stamp"]
            return float(st["sec"]) + float(st["nanosec"]) * 1e-9
        except Exception:
            return None

    def world_to_odom(self, p_world):
        """world 坐标 -> 跟踪器/云台使用的 odom 坐标（base_link + [0,0,0.26]）。"""
        T = self.tf_dyn.get(("world", "base_link"))
        if T is None:
            return None
        R_b = T[:3, :3]
        p_b = T[:3, 3]
        return R_b.T @ (np.asarray(p_world, dtype=float) - p_b) - np.array([0.0, 0.0, 0.26])

    def gt_plate_centers_odom(self, t_sim):
        if not self.target_cfg:
            return None
        try:
            plates = plate_poses(self.target_cfg, t_sim)
        except Exception:
            return None
        out = []
        for p in plates:
            q = self.world_to_odom(p["center"])
            if q is None:
                return None
            out.append(q)
        return out

    def _monitor_target(self, d, t_stamp):
        """把 /tracker/target 的整车状态与仿真 GT 对比（中心误差/朝向误差/板位置误差）。"""
        gt = self.gt_plate_centers_odom(t_stamp)
        if gt is None:
            return None
        try:
            pos = d.get("position", {})
            center = np.array([float(pos["x"]), float(pos["y"]), float(pos["z"])])
            yaw = float(d.get("yaw", 0.0))
            r1 = float(d.get("radius_1", 0.2))
            r2 = float(d.get("radius_2", 0.2))
            vyaw = float(d.get("v_yaw", 0.0))
            n = int(d.get("armors_num", 4))
            dz = float(d.get("dz", 0.0))
            dz_list = list(d.get("dz_list", []) or [])
        except Exception:
            return
        if n <= 0:
            return
        gt_arr = np.array(gt)
        gt_center = gt_arr.mean(axis=0)
        tracked = []
        for i in range(n):
            ang = yaw + i * 2.0 * math.pi / n
            r = r2 if (n == 4 and i % 2 == 1) else r1
            if i < len(dz_list):
                z = center[2] + float(dz_list[i])
            else:
                z = center[2] + (dz if (n == 4 and i % 2 == 1) else 0.0)
            tracked.append(np.array([center[0] - r * math.cos(ang),
                                     center[1] - r * math.sin(ang), z]))
        self.mon["center_err"].append(float(np.linalg.norm(center - gt_center)))
        errs = [min(float(np.linalg.norm(tp - g)) for g in gt_arr) for tp in tracked]
        self.mon["plate_err"].append(sum(errs) / len(errs))
        self.mon["plate_err_max"].append(max(errs))
        if self.target_cfg and "speed" in self.target_cfg:
            self.mon["vyaw_err"].append(abs(vyaw - float(self.target_cfg["speed"])))
        # 朝向误差（四板对称 -> 取模 pi/2）
        rad_t = math.atan2(tracked[0][1] - center[1], tracked[0][0] - center[0])
        rad_gt = [math.atan2(g[1] - gt_center[1], g[0] - gt_center[0]) for g in gt_arr]
        diff = min((wrap(rad_t - a) for a in rad_gt), key=abs)
        diff = ((diff + math.pi / 4) % (math.pi / 2)) - math.pi / 4
        self.mon["yaw_err_deg"].append(math.degrees(diff))
        # ---- 预测脱靶量：复现控制器的"弹丸到达时刻"瞄准点，与 GT 板位置比较 ----
        fly = None
        try:
            h_ball = center[2] + dz / 2.0
            res = ballistic_pitch(max(math.hypot(center[0], center[1]) - r1, 0.2),
                                  h_ball, BULLET_SPEED, GRAVITY)
            if res is not None:
                fly = res[0]
        except Exception:
            fly = None
        if fly is None:
            fly = math.hypot(center[0], center[1]) / BULLET_SPEED
        msg_age = max(0.0, self.now_sim() - t_stamp)
        delay = fly + msg_age
        ayaw = yaw + vyaw * delay
        c_yaw = math.atan2(center[1], center[0])
        best_i, best_d, best_ty = 0, 1e9, 0.0
        for i in range(n):
            ty = (ayaw + i * 2.0 * math.pi / n) % (2.0 * math.pi)
            dd = min(abs(ty - c_yaw), abs(ty - (c_yaw + 2.0 * math.pi)))
            if dd < best_d:
                best_i, best_d, best_ty = i, dd, ty
        r_i = r2 if (n == 4 and best_i % 2 == 1) else r1
        h_off = (float(dz_list[best_i]) if best_i < len(dz_list)
                 else (dz if (n == 4 and best_i % 2 == 1) else 0.0))
        ang = ayaw + best_i * 2.0 * math.pi / n
        pred = np.array([center[0] - r_i * math.cos(ang),
                         center[1] - r_i * math.sin(ang), center[2] + h_off])
        gt_imp = self.gt_plate_centers_odom(t_stamp + delay)
        miss = None
        if gt_imp is not None:
            gt_arr2 = np.array(gt_imp)
            dists = [float(np.linalg.norm(pred - g)) for g in gt_arr2]
            kbest = int(np.argmin(dists))
            miss = dists[kbest]
            gbest = gt_arr2[kbest]
            dvec = pred - gbest
            los2 = gbest[:2] / max(1e-6, float(np.linalg.norm(gbest[:2])))
            lat = float(dvec[0] * (-los2[1]) + dvec[1] * los2[0])
            rad = float(dvec[0] * los2[0] + dvec[1] * los2[1])
            self.mon["aim_miss"].append(miss)
            self.mon["aim_lat"].append(lat)
            self.mon["aim_rad"].append(rad)
            self.mon["aim_vert"].append(float(dvec[2]))
        return dict(center_err_cm=100.0 * float(np.linalg.norm(center - gt_center)),
                    yaw_err_deg=math.degrees(diff),
                    plate_err_cm=100.0 * (sum(errs) / len(errs)),
                    plate_err_max_cm=100.0 * max(errs),
                    aim_miss_cm=(100.0 * miss if miss is not None else None),
                    yaw=float(yaw), vyaw=float(vyaw),
                    pos=[float(center[0]), float(center[1]), float(center[2])])

    # ------------------------------------------------------------- geometry
    def camera_pose(self):
        need = [("world", "base_link"), ("base_link", "yaw_link"), ("yaw_link", "pitch_link")]
        if any(k not in self.tf_dyn for k in need) or "camera_optical_frame" not in self.tf_static:
            return None
        T_w_base = self.tf_dyn[("world", "base_link")]
        T_w_pitch = T_w_base @ self.tf_dyn[("base_link", "yaw_link")] @ self.tf_dyn[("yaw_link", "pitch_link")]
        T_w_opt = T_w_pitch @ self.tf_static["camera_link"] @ self.tf_static["camera_optical_frame"]
        base_pos = T_w_base[:3, 3]
        base_R = T_w_base[:3, :3]
        pivot = base_pos + base_R @ np.array([0.0, 0.0, PIVOT_Z])
        return dict(T_w_base=T_w_base, T_w_opt=T_w_opt, T_opt_w=T_w_opt, T_w_opt_inv=inv_tf(T_w_opt),
                    cam_pos=T_w_opt[:3, 3], R_w_opt=T_w_opt[:3, :3], R_opt_w=T_w_opt[:3, :3].T,
                    base_pos=base_pos, base_R=base_R, pivot=pivot)

    def now_sim(self) -> float:
        return self.clock_ns * 1e-9

    # --------------------------------------------------------------- aiming
    def publish_aim(self, yaw, pitch, fire):
        if self.pub_yaw is None:
            return
        m = Float64()
        m.data = float(yaw)
        self.pub_yaw.publish(m)
        m.data = float(pitch)
        self.pub_pitch.publish(m)
        b = Bool()
        b.data = bool(fire)
        self.pub_fire.publish(b)

    def tick(self):
        if self.args.source == "monitor":
            return
        if self.args.source == "gt":
            self.tick_gt()
        elif self.args.source == "detector":
            self.tick_detector()

    def tick_gt(self):
        pose = self.camera_pose()
        if pose is None or self.target_cfg is None:
            return
        t_now = self.now_sim()
        plates = plate_poses(self.target_cfg, t_now)
        cam_pos = pose["cam_pos"]
        # choose the most frontal camera-facing plate
        best = None
        for p in plates:
            v = cam_pos - p["center"]
            dist = float(np.linalg.norm(v))
            cos_view = float(np.dot(p["normal"], v / dist))
            if cos_view <= 0.35:
                continue
            view = math.degrees(math.acos(max(-1.0, min(1.0, cos_view))))
            if best is None or view < best["view"]:
                best = dict(p=p, view=view, dist=dist)
        if best is None:
            self.publish_aim(self.yaw_actual, self.pitch_actual, False)
            self.last_target = None
            return
        p = best["p"]
        # rotor centre and tangential velocity of the plate centre
        rotor = np.array([float(self.target_cfg["x"]), float(self.target_cfg["y"]),
                          float(self.target_cfg["z"])])
        omega = np.array([0.0, 0.0, float(self.target_cfg["speed"])])
        vel = np.cross(omega, p["center"] - rotor)
        # iterate lead + ballistic solution
        lead_guess = 0.12
        sol = None
        for _ in range(3):
            t_pred = t_now + LATENCY + lead_guess
            target_w = p["center"] + vel * (t_pred - t_now)
            sol = solve_aim(target_w, pose["pivot"], pose["base_R"])
            if sol is None:
                break
            lead_guess = sol["tof"]
        if sol is None:
            self.publish_aim(self.yaw_actual, self.pitch_actual, False)
            return
        err_yaw = wrap(sol["yaw"] - self.yaw_actual)
        err_pitch = sol["pitch"] - self.pitch_actual
        aimed = abs(err_yaw) < FIRE_ANGLE_TOL and abs(err_pitch) < FIRE_ANGLE_TOL
        fire = bool(self.args.fire and aimed)
        self.publish_aim(sol["yaw"], sol["pitch"], fire)
        self.last_target = dict(kind="gt", plate=p["id"], view_deg=best["view"],
                                dist=best["dist"], target_world=p["center"].tolist(),
                                yaw=sol["yaw"], pitch=sol["pitch"], tof=sol["tof"],
                                err_yaw=err_yaw, err_pitch=err_pitch, fire=fire,
                                color=self.target_cfg["color"], number=str(self.target_cfg["number"]))
        if fire:
            self.aim_errors.append((abs(err_yaw), abs(err_pitch)))

    # --------------------------------------------------- detector tracking
    def _fit_motion(self):
        """Fit p(dt) = p0 + v*dt + 0.5*a*dt^2 to the current target history.

        The plate centre moves on a circle (r=0.2 m, w=1.65 rad/s); the image is
        ~0.2-0.3 s old under software rendering, so a linear extrapolation over
        0.4 s cuts the corner by ~5 cm.  A quadratic fit (curvature) brings the
        prediction error down to ~1-2 cm.
        """
        hist = self.target_hist
        t_last = hist[-1][0]
        ts = np.array([q[0] - t_last for q in hist])
        Ps = np.array([q[1] for q in hist])
        if len(hist) == 1:
            return Ps[-1].copy(), np.zeros(3), np.zeros(3)
        if len(hist) == 2:
            dt = ts[-1] - ts[0]
            v = (Ps[-1] - Ps[0]) / dt if abs(dt) > 1e-6 else np.zeros(3)
            if np.linalg.norm(v) > 0.7:
                v = np.zeros(3)
            return Ps[-1].copy(), v, np.zeros(3)
        A = np.stack([np.ones_like(ts), ts, 0.5 * ts * ts], axis=1)
        coef, *_ = np.linalg.lstsq(A, Ps, rcond=None)
        p0, v, a = coef[0], coef[1], coef[2]
        if np.linalg.norm(v) > 0.7:
            v = np.zeros(3)
        if np.linalg.norm(a) > 3.0:
            a = np.zeros(3)
        return p0, v, a

    def _candidate_dets(self, img, pose):
        """Run detector + PnP; return candidates with a world-frame target point."""
        K = np.array(self.camera_info["k"], dtype=float).reshape(3, 3)
        out = []
        if isinstance(self.detector, MockDetector):
            # GT-derived mock detections at the image timestamp (for harness tests)
            cfg = json.load(open(os.path.join(SIM_DIR, "configs", f"{self.args.scenario}.json")))
            tg = cfg["target"]
            plates = plate_poses(tg, self.img_stamp)
            for p in plates:
                v = pose["cam_pos"] - p["center"]
                cos_view = float(np.dot(p["normal"], v / np.linalg.norm(v)))
                if cos_view <= 0.35:
                    continue
                uv, z, _ = project_points(MODELS_3D["ring_outer"], p["center"], p["R"],
                                          pose["T_w_opt_inv"], (K[0, 0], K[1, 1], K[0, 2], K[1, 2]))
                from eval_detector import Det
                d = Det(corners=uv.astype(np.float32), center=tuple(uv.mean(axis=0)),
                        color=tg["color"], number=str(tg["number"]), confidence=1.0)
                sol = pnp_ring(d.corners, K)
                if sol is None:
                    continue
                target_w = pose["cam_pos"] + pose["R_w_opt"] @ sol["t"]
                out.append(dict(det=d, sol=sol, world=target_w,
                                area=abs(float(cv2.contourArea(uv.astype(np.float32)))),
                                dist=sol["dist"], view_deg=math.degrees(math.acos(max(-1.0, min(1.0, cos_view))))))
            return out, len(plates)
        dets = self.detector.detect(img)
        for d in dets:
            area = abs(float(cv2.contourArea(np.asarray(d.corners, dtype=np.float32))))
            if d.confidence < 0.15 or area < 150:
                continue
            sol = pnp_ring(d.corners, K)
            if sol is None or not (0.35 < sol["dist"] < 14.0):
                continue
            target_w = pose["cam_pos"] + pose["R_w_opt"] @ sol["t"]
            th = sol["t"] / np.linalg.norm(sol["t"])
            cos_view = float(np.dot(sol["R"][:, 0], -th))
            out.append(dict(det=d, sol=sol, world=target_w, area=area, dist=sol["dist"],
                            view_deg=math.degrees(math.acos(max(-1.0, min(1.0, cos_view))))))
        return out, len(dets)

    def tick_detector(self):
        if self.detector is None or self.camera_info is None:
            return
        pose = self.camera_pose()
        if pose is None:
            return
        if self.new_image:
            self.new_image = False
            t0 = time.perf_counter()
            try:
                cands, n_dets = self._candidate_dets(self.img, pose)
            except Exception as exc:  # noqa: BLE001
                self.det_stats["exceptions"] += 1
                self.get_logger().warn(f"detect failed: {exc!r}")
                cands, n_dets = [], 0
            dt_ms = (time.perf_counter() - t0) * 1000.0
            self.det_times.append(dt_ms)
            self.det_stats["frames"] += 1
            self.det_stats["dets"] += n_dets
            t_img = self.img_stamp
            prev = self.track
            choice = None
            if prev is not None and len(self.target_hist) >= 1 and 0.0 <= (t_img - prev["t_img"]) < 0.9:
                dt = max(0.0, t_img - self.target_hist[-1][0])
                p0, v_prev, a_prev = self._fit_motion()
                dt = max(0.0, t_img - self.target_hist[-1][0])
                pred = p0 + v_prev * dt + 0.5 * a_prev * dt * dt
                gate = 0.16 if len(self.target_hist) < 2 else 0.10
                cands_sorted = sorted(cands, key=lambda c: float(np.linalg.norm(c["world"] - pred)))
                if cands_sorted and float(np.linalg.norm(cands_sorted[0]["world"] - pred)) < gate:
                    choice = cands_sorted[0]
            if choice is None and cands:
                w, h = self.camera_info["width"], self.camera_info["height"]
                cx, cy = 0.5 * w, 0.5 * h
                diag = math.hypot(w, h)

                def score(c):
                    cc = np.asarray(c["det"].center, dtype=float)
                    return (c["det"].confidence + 0.25 * min(1.0, c["area"] / 3000.0)
                            - 0.35 * math.hypot(cc[0] - cx, cc[1] - cy) / (0.5 * diag))
                choice = max(cands, key=score)
                self.target_hist.clear()  # target switch -> restart velocity estimate
            if choice is not None:
                self.target_hist.append((t_img, choice["world"]))
                while self.target_hist and t_img - self.target_hist[0][0] > 0.65:
                    self.target_hist.popleft()
                p0, vel, acc = self._fit_motion()
                self.track = dict(world=choice["world"], t_img=t_img, vel=vel, acc=acc,
                                  last_det_wall=time.time(), det=choice["det"],
                                  sol=choice["sol"], view_deg=choice["view_deg"],
                                  dist=choice["dist"], area=choice["area"],
                                  n_dets=n_dets, det_ms=dt_ms, n_hist=len(self.target_hist))
        tr = self.track
        if tr is None or (time.time() - tr["last_det_wall"] > 0.6):
            if tr is not None and time.time() - tr["last_det_wall"] > 0.35:
                self.track = None
                self.target_hist.clear()
                self.publish_aim(self.yaw_actual, self.pitch_actual, False)
                self.last_target = None
            return
        t_now = self.now_sim()
        if t_now < tr["t_img"]:
            t_now = tr["t_img"]
        lead_guess = 0.12
        target_pred = tr["world"]
        sol = None
        p0, v_fit, a_fit = self._fit_motion() if self.target_hist else (tr["world"], tr["vel"], tr["acc"])
        t_fit = self.target_hist[-1][0] if self.target_hist else tr["t_img"]
        for _ in range(3):
            t_pred = t_now + LATENCY + lead_guess
            dt = float(np.clip(t_pred - t_fit, 0.0, 0.85))
            target_pred = p0 + v_fit * dt + 0.5 * a_fit * dt * dt
            sol = solve_aim(target_pred, pose["pivot"], pose["base_R"])
            if sol is None:
                break
            lead_guess = sol["tof"]
        if sol is None:
            self.publish_aim(self.yaw_actual, self.pitch_actual, False)
            return
        err_yaw = wrap(sol["yaw"] - self.yaw_actual)
        err_pitch = sol["pitch"] - self.pitch_actual
        aged = t_now - tr["t_img"]
        aimed = (abs(err_yaw) < FIRE_ANGLE_TOL and abs(err_pitch) < FIRE_ANGLE_TOL
                 and len(self.target_hist) >= self.args.min_hist and aged < 0.75)
        fire = bool(self.args.fire and aimed)
        self.publish_aim(sol["yaw"], sol["pitch"], fire)
        self.last_target = dict(kind="det", color=tr["det"].color, number=tr["det"].number,
                                conf=tr["det"].confidence, pnp_dist=tr["sol"]["dist"],
                                view_deg=tr["view_deg"], target_world=tr["world"].tolist(),
                                target_pred=target_pred.tolist(), vel=tr["vel"].tolist(),
                                yaw=sol["yaw"], pitch=sol["pitch"], tof=sol["tof"],
                                err_yaw=err_yaw, err_pitch=err_pitch, fire=fire,
                                det_ms=tr["det_ms"], n_dets=tr["n_dets"],
                                age=float(t_now - tr["t_img"]))
        if fire:
            self.aim_errors.append((abs(err_yaw), abs(err_pitch)))

    # ---------------------------------------------------------------- trace
    def trace_tick(self):
        row = dict(
            wall=time.time(), t_sim=self.now_sim(), source=self.args.source,
            actual_yaw=self.yaw_actual, actual_pitch=self.pitch_actual,
            target=self.last_target,
            stats=self.stats,
            watch_counts={k: self.msg_counts[k] for k in self.msg_counts if k.startswith("/")},
        )
        self.trace_f.write(json.dumps(row) + "\n")
        if self.trace_rows % 25 == 0:
            self.trace_f.flush()
        self.trace_rows += 1

    def done(self) -> bool:
        if self.args.seconds and (time.time() - self.start_wall) >= self.args.seconds:
            return True
        if time.time() - self.start_wall > 3.0 and time.time() - self.last_clock_wall > 2.5:
            return True  # simulator gone
        return False

    def report(self):
        stats = self.stats or {}
        hits = self.hit_events
        new_armor_hits = [h for h in hits if h.get("target_type") == "new_armor"]
        by_type = collections.Counter(h.get("target_type", "?") for h in hits)
        by_plate = collections.Counter(h.get("armor_index") for h in new_armor_hits)
        rep = dict(
            source=self.args.source, mode=self.args.mode, scenario=self.args.scenario,
            detector=(getattr(self.detector, "path", None) or self.args.detector),
            duration_wall=time.time() - self.start_wall,
            sim_time=self.now_sim(),
            frames_seen=self.images,
            stats_latest=stats,
            stats_count=self.stats_count,
            shots_from_stats=stats.get("shots"),
            hits_from_stats=stats.get("hits"),
            hit_rate_from_stats=stats.get("hit_rate"),
            stats_new_armor_plate_hits=stats.get("new_armor_plate_hits"),
            projectile_hit_events=len(hits),
            projectile_hit_by_target_type=dict(by_type),
            new_armor_hits=len(new_armor_hits),
            new_armor_hits_by_plate=dict(by_plate),
            new_armor_hit_rate=(len(new_armor_hits) / stats["shots"]) if stats.get("shots") else None,
            aim_errors=dict(
                n=len(self.aim_errors),
                yaw_deg_mean=(math.degrees(sum(e[0] for e in self.aim_errors) / len(self.aim_errors))
                              if self.aim_errors else None),
                pitch_deg_mean=(math.degrees(sum(e[1] for e in self.aim_errors) / len(self.aim_errors))
                                if self.aim_errors else None),
            ),
            detector_stats=(dict(self.det_stats) if self.det_stats else None),
            detector_ms_mean=(sum(self.det_times) / len(self.det_times)) if self.det_times else None,
            watch=dict(
                counts={k: v for k, v in self.msg_counts.items() if k.startswith("/")},
                last={k: v for k, v in self.watch_last.items()},
                examples={k: v for k, v in self.watch_examples.items()},
            ),
            switches=self.switches,
            target_cfg=self.target_cfg,
            monitor=self._monitor_summary(),
        )
        # compact stats history for the report: latest hits
        rep["hit_events"] = hits[-50:]
        return rep

    @staticmethod
    def _stat(vals, q=0.9):
        """均值/分位数/最大值，空列表返回 None。"""
        if not vals:
            return None
        s = sorted(vals)
        idx = min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))
        return dict(mean=sum(s) / len(s), p90=s[idx], max=s[-1], n=len(s))

    def _monitor_summary(self):
        m = self.mon
        dur = max(1e-6, time.time() - self.start_wall)
        # 结束时刻仍在跟踪则把最后一段也算上
        onesided = lambda v: [abs(x) for x in v]
        ms = lambda v: [1000.0 * x for x in v]
        cm = lambda v: [100.0 * x for x in v]
        track_time = m["tracking_time"]
        if m["_trk_since"] is not None:
            track_time += time.time() - m["_trk_since"]
        first_track = m["_first_trk_wall"]
        after_lock = (time.time() - first_track) if first_track is not None else 0.0
        return dict(
            armors_msgs=m["armors_msgs"],
            armors_empty=m["armors_empty"],
            armors_rate_hz=m["armors_msgs"] / dur,
            armors_age_ms=self._stat(ms(m["armors_age"])),
            target_msgs=m["target_msgs"],
            target_tracking=m["target_tracking"],
            tracking_ratio=(m["target_tracking"] / m["target_msgs"]) if m["target_msgs"] else None,
            tracking_time_s=track_time,
            first_tracking_s=(first_track - self.start_wall) if first_track is not None else None,
            tracking_ratio_after_lock=(track_time / after_lock) if after_lock > 0.2 else None,
            lost_events=m["lost_events"],
            track_gaps_s=self._stat(m["track_gaps"]),
            target_rate_hz=m["target_msgs"] / dur,
            target_ids=dict(m["target_ids"]),
            target_age_ms=self._stat(ms(m["target_age"])),
            center_err_cm=self._stat(cm(m["center_err"])),
            aim_miss_cm=self._stat(cm(m["aim_miss"])),
            aim_lat_cm=self._stat(cm(m["aim_lat"])),
            aim_rad_cm=self._stat(cm(m["aim_rad"])),
            aim_vert_cm=self._stat(cm(m["aim_vert"])),
            yaw_err_deg=self._stat(onesided(m["yaw_err_deg"])),
            vyaw_err_rad_s=self._stat(onesided(m["vyaw_err"])),
            plate_err_cm=self._stat(cm(m["plate_err"])),
            plate_err_max_cm=self._stat(cm(m["plate_err_max"])),
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", choices=["gt", "detector", "monitor"], required=True)
    ap.add_argument("--scenario", default="n3_blue_2.8m")
    ap.add_argument("--mode", default="py")
    ap.add_argument("--detector", default=None, help="detector path or mock-gt/mock-jitter")
    ap.add_argument("--out", required=True)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--fire", dest="fire", action="store_true", default=True)
    ap.add_argument("--no-fire", dest="fire", action="store_false")
    ap.add_argument("--min-hist", type=int, default=2,
                    help="detector mode: minimum track samples before firing (velocity/curvature fit)")
    ap.add_argument("--watch", action="append", default=[],
                    help="extra topic to monitor, e.g. /detector/armors:auto_aim_interfaces/msg/Armors")
    ap.add_argument("--watch-topic", action="append", default=[],
                    help="shorthand: monitor topic and auto-resolve its type via ros2 topic list -t")
    args, ros_args = ap.parse_known_args()
    args.watch = (args.watch or []) + [f"{t}:" for t in (args.watch_topic or [])]
    os.makedirs(args.out, exist_ok=True)
    rclpy.init(args=ros_args)
    node = SelfAim(args)
    t0 = time.time()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.done():
                break
            if time.time() - t0 > args.seconds + 15:
                break
    except Exception as exc:  # noqa: BLE001
        print(f"[self_aim] spin error: {exc!r}", flush=True)
    rep = node.report()
    with open(os.path.join(args.out, "report.json"), "w") as f:
        json.dump(rep, f, indent=1, default=str)
    print("\n=== self_aim report ===")
    print(f"source={rep['source']} scenario={rep['scenario']} sim_time={rep['sim_time']:.2f}s "
          f"frames={rep['frames_seen']}")
    print(f"stats: shots={rep['shots_from_stats']} hits={rep['hits_from_stats']} "
          f"hit_rate={rep['hit_rate_from_stats']} new_armor_plate_hits={rep['stats_new_armor_plate_hits']}")
    print(f"projectile_hit events={rep['projectile_hit_events']} by_type={rep['projectile_hit_by_target_type']} "
          f"new_armor_hits={rep['new_armor_hits']} by_plate={rep['new_armor_hits_by_plate']}")
    if rep["aim_errors"]["n"]:
        print(f"aim error while firing: yaw={rep['aim_errors']['yaw_deg_mean']:.3f}deg "
              f"pitch={rep['aim_errors']['pitch_deg_mean']:.3f}deg (n={rep['aim_errors']['n']})")
    if rep["detector_stats"]:
        print(f"detector: {rep['detector_stats']} mean {rep['detector_ms_mean']:.1f} ms")
    if rep["watch"]["counts"]:
        print(f"watched topic counts: {rep['watch']['counts']}")
    mon = rep.get("monitor") or {}
    if mon.get("target_msgs"):
        print(f"tracker: msgs={mon['target_msgs']} tracking={mon['target_tracking']} "
              f"ratio={mon['tracking_ratio']} after_lock={mon['tracking_ratio_after_lock']} "
              f"lost_events={mon['lost_events']} gaps={mon.get('track_gaps_s')} "
              f"ids={mon['target_ids']} "
              f"rate={mon['target_rate_hz']:.1f}Hz age={mon.get('target_age_ms')}")
    if mon.get("armors_msgs"):
        print(f"detector: msgs={mon['armors_msgs']} empty={mon['armors_empty']} "
              f"rate={mon['armors_rate_hz']:.1f}Hz age={mon.get('armors_age_ms')}")
    if mon.get("center_err_cm"):
        print(f"track err: center={mon['center_err_cm']} yaw_deg={mon.get('yaw_err_deg')} "
              f"vyaw={mon.get('vyaw_err_rad_s')}")
        print(f"track plate err cm: mean={mon.get('plate_err_cm')} max={mon.get('plate_err_max_cm')}")
        print(f"predicted aim miss cm: {mon.get('aim_miss_cm')} "
              f"lat={mon.get('aim_lat_cm')} rad={mon.get('aim_rad_cm')} vert={mon.get('aim_vert_cm')}")
    print(f"-> {os.path.join(args.out, 'report.json')}")
    node.trace_f.close()
    node.hits_f.close()
    if node.tracker_f:
        node.tracker_f.close()
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
