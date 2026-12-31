#!/usr/bin/env python3
"""Record /image_raw + all metadata needed for ground-truth reconstruction.

Runs as an rclpy node against an already-running rm_auto_aim_sim (or the
bringup pipeline).  Everything is written into one output directory:

  frames/frame_0000.jpg|png      camera images (BGR, camera frame as published)
  meta.jsonl                     one row per frame: stamp, file, camera_info stamp
  tf.jsonl                       every /tf message (world->base->yaw->pitch)
  tf_static.json                 latest /tf_static message (pitch->camera->optical)
  camera_info.json               latest /camera_info (K, D, frame_id, stamp)
  statistics.jsonl               every /sim/statistics JSON string
  hits.jsonl                     every /sim/projectile_hit JSON string
  clock.jsonl                    every /clock message
  run_info.json                  argv + environment

Use with `run_capture.sh` (starts Xvfb + simulator + this recorder in one
process tree so DDS discovery works) or against any live simulator on the
same ROS_DOMAIN_ID.
"""
from __future__ import annotations

import argparse
import json
import os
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


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def tf_to_compact(msg: TFMessage) -> dict:
    rows = []
    for tf in msg.transforms:
        tr = tf.transform.translation
        q = tf.transform.rotation
        rows.append({
            "parent": tf.header.frame_id,
            "child": tf.child_frame_id,
            "stamp_ns": stamp_to_ns(tf.header.stamp),
            "t": [tr.x, tr.y, tr.z],
            "q": [q.w, q.x, q.y, q.z],
        })
    return {"stamp_ns": rows[0]["stamp_ns"] if rows else 0, "transforms": rows}


class Recorder(Node):
    def __init__(self, args):
        super().__init__("new_armor_sim_recorder")
        self.args = args
        self.out = args.out
        os.makedirs(os.path.join(self.out, "frames"), exist_ok=True)
        self.meta_f = open(os.path.join(self.out, "meta.jsonl"), "w")
        self.tf_f = open(os.path.join(self.out, "tf.jsonl"), "w")
        self.stats_f = open(os.path.join(self.out, "statistics.jsonl"), "w")
        self.hits_f = open(os.path.join(self.out, "hits.jsonl"), "w")
        self.clock_f = open(os.path.join(self.out, "clock.jsonl"), "w")
        self.tf_static = None
        self.camera_info = None
        self.clock_ns = 0
        self.frames = 0
        self.first_frame_wall = None
        self.last_frame_wall = None
        self.frame_ns = []

        self.create_subscription(Image, "/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/tf", self.on_tf, QoSProfile(
            depth=500, reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST))
        self.create_subscription(TFMessage, "/tf_static", self.on_tf_static, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST))
        self.create_subscription(Clock, "/clock", self.on_clock, QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST))
        self.create_subscription(String, "/sim/statistics", self.on_stats, 10)
        self.create_subscription(String, "/sim/projectile_hit", self.on_hit, 50)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.create_subscription(Float64, "/sim/camera_fps", self.on_camfps, 10)
        self.joint_state = None
        self.cam_fps = None
        self.switches = {}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        for topic, key in [("/sim/new_armor_enabled", "new_armor_enabled"),
                           ("/sim/armor_enabled", "armor_enabled"),
                           ("/sim/outpost_enabled", "outpost_enabled"),
                           ("/sim/rune_enabled", "rune_enabled")]:
            self.create_subscription(Bool, topic,
                                     lambda msg, k=key: self.on_switch(k, msg), latched)

    def on_switch(self, key, msg: Bool):
        self.switches[key] = bool(msg.data)
        with open(os.path.join(self.out, "sim_switches.json"), "w") as f:
            json.dump(self.switches, f, indent=1)

    # -- callbacks ---------------------------------------------------------
    def on_info(self, msg: CameraInfo):
        self.camera_info = {
            "stamp_ns": stamp_to_ns(msg.header.stamp),
            "frame_id": msg.header.frame_id,
            "width": msg.width,
            "height": msg.height,
            "distortion_model": msg.distortion_model,
            "d": list(msg.d),
            "k": list(msg.k),
            "r": list(msg.r),
            "p": list(msg.p),
        }
        with open(os.path.join(self.out, "camera_info.json"), "w") as f:
            json.dump(self.camera_info, f, indent=1)

    def on_tf(self, msg: TFMessage):
        self.tf_f.write(json.dumps(tf_to_compact(msg)) + "\n")

    def on_tf_static(self, msg: TFMessage):
        # Merge rather than overwrite: other nodes on the same DDS domain can publish
        # /tf_static too (e.g. a bringup static_transform_publisher base_link->odom).
        merged = dict((t["child"], t) for t in (self.tf_static or {}).get("transforms", []))
        for t in tf_to_compact(msg)["transforms"]:
            merged[t["child"]] = t
        self.tf_static = {"stamp_ns": 0, "transforms": list(merged.values())}
        with open(os.path.join(self.out, "tf_static.json"), "w") as f:
            json.dump(self.tf_static, f, indent=1)

    def on_clock(self, msg: Clock):
        self.clock_ns = stamp_to_ns(msg.clock)
        self.clock_f.write(json.dumps({"stamp_ns": self.clock_ns}) + "\n")

    def on_stats(self, msg: String):
        self.stats_f.write(json.dumps({"wall": time.time(), "data": msg.data}) + "\n")

    def on_hit(self, msg: String):
        self.hits_f.write(json.dumps({"wall": time.time(), "data": msg.data}) + "\n")

    def on_joints(self, msg: JointState):
        self.joint_state = {
            "stamp_ns": stamp_to_ns(msg.header.stamp),
            "name": list(msg.name), "position": list(msg.position),
            "velocity": list(msg.velocity),
        }

    def on_camfps(self, msg: Float64):
        self.cam_fps = float(msg.data)

    def on_image(self, msg: Image):
        if self.first_frame_wall is None:
            self.first_frame_wall = time.time()
        self.last_frame_wall = time.time()
        h, w = int(msg.height), int(msg.width)
        if msg.encoding == "rgb8":
            rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
            bgr = rgb[:, :, ::-1]
        elif msg.encoding == "bgr8":
            bgr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
        else:
            raise RuntimeError(f"unsupported encoding {msg.encoding}")
        idx = self.frames
        ext = self.args.format
        name = f"frame_{idx:04d}.{ext}"
        path = os.path.join(self.out, "frames", name)
        if ext == "raw":
            # Fastest path: dump BGR bytes, convert offline (build_dataset.py).
            with open(path, "wb") as f:
                f.write(bgr.tobytes())
        elif ext == "png":
            cv2.imwrite(path, bgr, [cv2.IMWRITE_PNG_COMPRESSION, 3])
        else:
            cv2.imwrite(path, bgr, [cv2.IMWRITE_JPEG_QUALITY, self.args.jpeg_quality])
        st = stamp_to_ns(msg.header.stamp)
        self.frame_ns.append(st)
        row = {
            "index": idx, "file": name, "stamp_ns": st,
            "sim_time": st * 1e-9, "width": w, "height": h,
            "encoding": msg.encoding, "frame_id": msg.header.frame_id,
            "wall": time.time(), "clock_ns": self.clock_ns,
            "camera_info_stamp_ns": self.camera_info["stamp_ns"] if self.camera_info else 0,
            "joints": self.joint_state,
        }
        self.meta_f.write(json.dumps(row) + "\n")
        self.frames += 1
        self.last_frame_wall = time.time()
        if self.frames % 10 == 0 or self.frames == 1:
            self.meta_f.flush()
            print(f"[recorder] frame {self.frames} t_sim={st*1e-9:.4f}", flush=True)

    # -- control -----------------------------------------------------------
    def done(self) -> bool:
        if self.frames == 0:
            return False
        if self.args.frames and self.frames >= self.args.frames:
            return True
        if self.args.seconds and (time.time() - self.first_frame_wall) >= self.args.seconds:
            return True
        if self.args.idle_timeout and (time.time() - self.last_frame_wall) >= self.args.idle_timeout:
            return True
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--frames", type=int, default=0, help="stop after N frames (0=no limit)")
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="stop N wall seconds after first frame (0=no limit)")
    ap.add_argument("--max-wall", type=float, default=120.0, help="hard wall timeout")
    ap.add_argument("--format", choices=["raw", "jpg", "png"], default="raw")
    ap.add_argument("--idle-timeout", type=float, default=1.5,
                    help="stop after this many wall seconds without a new image (sim exited)")
    ap.add_argument("--jpeg-quality", type=int, default=97)
    args, ros_args = ap.parse_known_args()
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "run_info.json"), "w") as f:
        json.dump({"argv": sys.argv, "env": {k: v for k, v in os.environ.items()
                  if k.startswith(("ROS_", "RMW_", "FASTRTPS", "CYCLONE", "DISPLAY",
                                   "LIBGL", "LP_", "MESA_", "MUJOCO"))},
                   "start_wall": time.time()}, f, indent=1)
    rclpy.init(args=ros_args)
    node = Recorder(args)
    t0 = time.time()
    ok = False
    while rclpy.ok():
        try:
            rclpy.spin_once(node, timeout_sec=0.05)
        except Exception as exc:  # ExternalShutdownException on SIGINT/SIGTERM
            print(f"[recorder] spin stopped: {type(exc).__name__}", flush=True)
            break
        if node.done():
            ok = node.frames >= (args.frames or 1) if args.frames else True
            break
        if time.time() - t0 > args.max_wall:
            print(f"[recorder] timeout after {args.max_wall}s, frames={node.frames}", flush=True)
            break
    node.meta_f.flush()
    node.tf_f.flush()
    with open(os.path.join(args.out, "run_info.json")) as f:
        info = json.load(f)
    info.update({"frames": node.frames, "end_wall": time.time(),
                 "frames_ns": node.frame_ns,
                 "joints": node.joint_state, "camera_info": node.camera_info,
                 "tf_static": node.tf_static, "camera_fps": node.cam_fps,
                 "switches": node.switches, "completed": ok})
    with open(os.path.join(args.out, "run_info.json"), "w") as f:
        json.dump(info, f, indent=1)
    for f in (node.meta_f, node.tf_f, node.stats_f, node.hits_f, node.clock_f):
        f.close()
    node.destroy_node()
    rclpy.shutdown()
    print(f"[recorder] done frames={node.frames} ok={ok}", flush=True)
    return 0 if node.frames > 0 else 2


if __name__ == "__main__":
    sys.exit(main())
