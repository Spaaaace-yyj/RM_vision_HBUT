#!/usr/bin/env python3
"""2027 新装甲自瞄命中率基准测试（MuJoCo 仿真器 + 真实 C++ 管线）。

和旧版 ~/RM_Simulation/benchmark.py 用法一致，但统计的是 NEW ARMOR (4 PLATES)：
  - 固定采样时长，输出命中率 + Wilson 95% 置信区间；
  - 记录四板分布、未命中弹丸落点分析（打高 / 打低 / 横向偏）；
  - 结果追加到 CSV，便于多轮对比。

前置条件（两个终端先跑起来）：
  终端 1: ~/RM_vision_HBUT/run_sim_gpu.sh
  终端 2: ~/RM_vision_HBUT/run_vision.sh
  终端 3:
    python3 ~/RM_vision_HBUT/tools/new_armor/sim/autoaim/benchmark.py --seconds 60 --tag "我的测试"

场景（决定靶标中心位置/半径/高度）默认 n3_blue_2.8m，可用 --scenario 指定；
也可用 --target-x / --robot-x / --bullet-speed 手动覆盖。
"""

import argparse
import csv
import json
import math
import os
import re
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

# 必须和 run_sim_gpu.sh / run_vision.sh 一致；否则会收不到 /sim/statistics
os.environ['ROS_LOCALHOST_ONLY'] = '0'
os.environ.setdefault('ROS_DOMAIN_ID', '10')

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

REPO_ROOT = Path(__file__).resolve().parents[4]
DEFAULT_CSV = REPO_ROOT / 'tools/new_armor/sim/autoaim_results/benchmark_results.csv'
CONFIG_DIR = REPO_ROOT / 'tools/new_armor/sim/configs'

# 仿真 lab.xml 中云台底座默认位置（gimbal.xml: base_link pos="-5 0 0.65"）。
DEFAULT_ROBOT_X = -5.0
MUZZLE_FORWARD = 0.48      # pitch_link 上 muzzle site 前伸 [m]
PITCH_AXIS_Z = 0.91        # 世界系云台俯仰轴高度 [m]
GRAVITY = 9.81


def load_scenario(name: str):
    """从 tools/new_armor/sim/configs/<name>.yaml 读取新装甲靶标参数。"""
    path = Path(name)
    if not path.is_file():
        path = CONFIG_DIR / (name if name.endswith('.yaml') else name + '.yaml')
    if not path.is_file():
        raise SystemExit(f'找不到场景配置: {name}（目录 {CONFIG_DIR}）')
    text = path.read_text()

    def grab(key, default):
        m = re.search(rf'(?m)^\s*{re.escape(key)}:\s*([-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?)', text)
        return float(m.group(1)) if m else default

    return {
        'name': path.stem,
        'path': str(path),
        'target_x': grab('new_armor_x', -2.0),
        'target_y': grab('new_armor_y', 0.0),
        'target_z': grab('new_armor_z', 0.0),
        'radius': grab('new_armor_r1', 0.2),
        'height': grab('new_armor_h1', 0.8),
        'angular_speed': grab('new_armor_angular_speed', 1.65),
        'speed': grab('projectile_speed', 25.0),
    }


class Bench(Node):
    def __init__(self):
        super().__init__('new_armor_benchmark')
        self.stats = None
        self.hits = []
        self.create_subscription(String, '/sim/statistics', self.on_stats, 20)
        qos_hit = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=500)
        self.create_subscription(String, '/sim/projectile_hit', self.on_hit, qos_hit)

    def on_stats(self, msg):
        try:
            self.stats = json.loads(msg.data)
        except Exception:
            pass

    def on_hit(self, msg):
        try:
            self.hits.append(json.loads(msg.data))
        except Exception:
            pass


def wilson_ci(hits, shots, z=1.96):
    """Wilson 置信区间（比正态近似更稳）。"""
    if shots <= 0:
        return 0.0, 0.0
    p = hits / shots
    d = 1 + z * z / shots
    c = p + z * z / (2 * shots)
    m = z * math.sqrt(p * (1 - p) / shots + z * z / (4 * shots * shots))
    return (c - m) / d, (c + m) / d


def plate_list(stats):
    """优先新装甲四板计数，兼容旧字段。"""
    pl = stats.get('new_armor_plate_hits')
    if not pl or not any(pl):
        pl = stats.get('plate_hits', [0, 0, 0, 0])
    return [int(x) for x in pl] if pl else [0, 0, 0, 0]


def analyze_misses(events, target_plane_x, robot_x, bullet_speed, center_z, half_h=0.0625, half_w=0.0675):
    """用落点反推弹丸经过靶板平面时的高度/横向偏差（无阻力抛体近似）。"""
    muzzle_x = robot_x + MUZZLE_FORWARD
    high = low = side = 0
    zs = []
    for h in events:
        if h.get('armor_hit'):
            continue
        px, py, pz = h.get('position', [0, 0, 0])
        t = (px - muzzle_x) / max(bullet_speed, 1.0)
        if t <= 0.01:
            continue
        # 由落点反推射出时竖直速度，再算到达靶板平面时的高度
        vz0 = (pz - PITCH_AXIS_Z + 0.5 * GRAVITY * t * t) / t
        tt = (target_plane_x - muzzle_x) / max(bullet_speed, 1.0)
        zt = PITCH_AXIS_Z + vz0 * tt - 0.5 * GRAVITY * tt * tt
        zs.append(zt)
        if abs(py) > half_w + 0.15:
            side += 1
        elif zt > center_z + half_h:
            high += 1
        elif zt < center_z - half_h:
            low += 1
    z_mean = statistics.mean(zs) if zs else 0.0
    return high, low, side, z_mean


def main():
    ap = argparse.ArgumentParser(description='2027 新装甲自瞄命中率基准测试')
    ap.add_argument('--seconds', type=float, default=300.0, help='采样时长 [s]（默认 300）')
    ap.add_argument('--warmup', type=float, default=10.0, help='预热秒数（不计入，默认 10）')
    ap.add_argument('--tag', default='', help='本轮标签（写入 CSV）')
    ap.add_argument('--scenario', default='n3_blue_2.8m', help='场景配置名或 yaml 路径（默认 n3_blue_2.8m）')
    ap.add_argument('--csv', default=str(DEFAULT_CSV), help='结果 CSV 路径')
    ap.add_argument('--target-x', type=float, default=None, help='覆盖靶标旋转中心世界 X [m]')
    ap.add_argument('--robot-x', type=float, default=DEFAULT_ROBOT_X, help='云台底座世界 X [m]（默认 -5）')
    ap.add_argument('--bullet-speed', type=float, default=None, help='弹速 [m/s]（默认读配置/25）')
    args = ap.parse_args()

    sc = load_scenario(args.scenario)
    target_x = sc['target_x'] if args.target_x is None else args.target_x
    bullet_speed = sc['speed'] if args.bullet_speed is None else args.bullet_speed
    radius = sc['radius']
    center_z = sc['target_z'] + sc['height']
    # 面朝云台的那块板中心平面（靶心在旋转中心前方 radius 处）
    target_plane_x = target_x - radius

    rclpy.init()
    node = Bench()

    print(f'场景 {sc["name"]}: 靶标中心 x={target_x:.2f} m, 板平面 x={target_plane_x:.2f} m, '
          f'板中心 z={center_z:.2f} m, 半径 {radius:.2f} m, 弹速 {bullet_speed:.1f} m/s')
    print('等待仿真器与自瞄管线（需要 /sim/statistics + /sim/projectile_hit）...')
    t0 = time.time()
    while node.stats is None and time.time() - t0 < 30:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.stats is None:
        print('错误：收不到 /sim/statistics。请确认：')
        print('  1) 终端1 仿真器已启动（run_sim_gpu.sh）且 Control mode 为 AUTO (ROS2)')
        print('  2) 终端2 自瞄管线已启动（run_vision.sh）')
        print('  3) 两个终端 ROS_DOMAIN_ID 一致（默认 ~/.bashrc 为 10）')
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    print(f'预热 {args.warmup:.0f} s...')
    t0 = time.time()
    while time.time() - t0 < args.warmup:
        rclpy.spin_once(node, timeout_sec=0.2)

    s0 = dict(node.stats)
    node.hits.clear()
    print(f'开始采样 {args.seconds:.0f} s（起点 shots={s0.get("shots", 0)}, hits={s0.get("hits", 0)}）')
    t0 = time.time()
    last_report = t0
    while time.time() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.time()
        if now - last_report >= 10.0:
            last_report = now
            s = node.stats or {}
            print(f'  [{now - t0:4.0f}/{args.seconds:.0f}s] shots={s.get("shots", 0) - s0.get("shots", 0)} '
                  f'hits={s.get("hits", 0) - s0.get("hits", 0)}', flush=True)

    s1 = dict(node.stats or s0)
    ds = int(s1.get('shots', 0)) - int(s0.get('shots', 0))
    dh = int(s1.get('hits', 0)) - int(s0.get('hits', 0))
    lo, hi = wilson_ci(dh, ds)
    p = 100.0 * dh / max(1, ds)

    pl0, pl1 = plate_list(s0), plate_list(s1)
    plates = [b - a for a, b in zip(pl0, pl1)] if len(pl0) == len(pl1) else [0, 0, 0, 0]

    high, low, side, z_mean = analyze_misses(
        node.hits, target_plane_x, args.robot_x, bullet_speed, center_z)
    miss = high + low + side

    print()
    print('=' * 64)
    print(f'命中率 {p:.1f}%  95%CI [{100 * lo:.1f}%, {100 * hi:.1f}%]   ({ds} 发 / {dh} 中)')
    print(f'开火率 {ds / max(1.0, args.seconds):.1f} 发/s    采样 {args.seconds:.0f} s')
    print(f'新装甲四板分布 {plates}')
    if miss:
        print(f'未命中分析：打高 {high} / 打低 {low} / 横向偏 {side}  (共 {miss})')
        if z_mean:
            print(f'          弹丸经过靶板平面高度均值 {z_mean:.3f} m  (板中心 {center_z:.2f} m ±0.0625)')
    if ds == 0:
        print('提示：采样期间没有开火。检查自瞄是否已锁定（终端2 日志应出现 NEW_ARMOR），或预热时间是否不足。')
    print('=' * 64)

    tag = args.tag or datetime.now().strftime('%m%d_%H%M%S')
    row = {
        'time': datetime.now().isoformat(timespec='seconds'),
        'tag': tag,
        'scenario': sc['name'],
        'seconds': args.seconds,
        'shots': ds,
        'hits': dh,
        'hit_rate': round(p, 2),
        'ci_low': round(100 * lo, 2),
        'ci_high': round(100 * hi, 2),
        'fire_rate': round(ds / max(1.0, args.seconds), 2),
        'plate0': plates[0] if len(plates) > 0 else 0,
        'plate1': plates[1] if len(plates) > 1 else 0,
        'plate2': plates[2] if len(plates) > 2 else 0,
        'plate3': plates[3] if len(plates) > 3 else 0,
        'miss_high': high,
        'miss_low': low,
        'miss_side': side,
        'z_at_target_mean': round(z_mean, 4),
        'target_angular_speed': sc['angular_speed'],
        'target_x': target_x,
        'target_plane_x': target_plane_x,
    }
    csv_path = Path(os.path.expanduser(args.csv))
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    exists = csv_path.exists()
    with open(csv_path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        if not exists:
            w.writeheader()
        w.writerow(row)
    print(f'结果已追加到 {csv_path}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
