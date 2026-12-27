#!/usr/bin/python3
# 重装前哨站吊射模拟器自动化评测脚本。
#
# 功能：
#   - 自动启动 MuJoCo 模拟器（独立 sim_heavy 配置，不改模拟器文件，cwd 在 /tmp）和自瞄管线；
#   - 预热后开启正式统计窗口，用 shot_id 逐发对账（/sim/shot_count 与 /sim/projectile_hit），
#     边界处飞行中的子弹也算得一清二楚，同时与官方 /sim/statistics 交叉校验；
#   - 采集 /debug/heavy_outpost 统计：窗口数量、窗口时长分布、窗口内云台运动幅度、热量峰值、
#     跟踪圆心/高度误差等，直接回答“窗口是不是极短、命中率多少”；
#   - 结束（或异常）时杀掉自己拉起的整组进程，确保零残留节点污染后续测试。
#
# 用法（必须用系统 python，含 rclpy/yaml）：
#   /usr/bin/python3 tools/heavy_outpost/run_eval.py --tag fixed_4m_servo1.0 \
#       --stance fixed --servo-speed 1.0 --measure 45 --warmup 14
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import glob

for _pat in ('/opt/ros/*/lib/python3*/site-packages', '/opt/ros/*/local/lib/python3*/dist-packages'):
    for _p in glob.glob(_pat):
        if _p not in sys.path:
            sys.path.append(_p)

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, UInt64

WS = os.path.expanduser('~/RM_vision_HBUT')
# 注意：必须用带 ROS2 桥的 rm_auto_aim_sim（不是 build/standalone 下的无 ROS 独立版）
SIM_BIN = os.path.expanduser('~/RM_auto_aim_sim/build/rm_auto_aim_sim/rm_auto_aim_sim')
WORK_DIR = '/tmp/heavy_outpost_sim'
RESULT_DIR = os.path.expanduser('~/heavy_outpost_eval_results')


def pct(vals, p):
    if not vals:
        return 0.0
    s = sorted(vals)
    idx = min(len(s) - 1, max(0, int(round((p / 100.0) * (len(s) - 1)))))
    return s[idx]


class Monitor(Node):
    def __init__(self):
        super().__init__('heavy_outpost_eval_monitor')
        self.shot_count = 0
        self.hit_by_id = {}     # shot_id -> dict
        self.stats = None
        self.dbg = []
        self.create_subscription(UInt64, '/sim/shot_count', self._on_shot, 50)
        self.create_subscription(String, '/sim/projectile_hit', self._on_hit, 200)
        self.create_subscription(String, '/sim/statistics', self._on_stats, 50)
        self.create_subscription(String, '/debug/heavy_outpost', self._on_dbg, 200)

    def _on_shot(self, msg):
        self.shot_count = max(self.shot_count, int(msg.data))

    def _on_hit(self, msg):
        try:
            d = json.loads(msg.data)
            self.hit_by_id[int(d['shot_id'])] = d
        except Exception:
            pass

    def _on_stats(self, msg):
        try:
            self.stats = json.loads(msg.data)
        except Exception:
            pass

    def _on_dbg(self, msg):
        try:
            self.dbg.append(json.loads(msg.data))
        except Exception:
            pass


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def kill_group(proc):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=4.0)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=3.0)
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', default='run')
    ap.add_argument('--stance', default='fixed', help='fixed 或 pitch_step')
    ap.add_argument('--servo-speed', type=float, default=1.0)
    ap.add_argument('--shoot-speed', type=float, default=16.5)
    ap.add_argument('--spin-omega', type=float, default=2.513274122871834)
    ap.add_argument('--distance', type=float, default=4.0)
    ap.add_argument('--spin-sign', type=float, default=0.0, help='跟踪器 outpost_spin_sign，0=自动')
    ap.add_argument('--w-gate', type=float, default=None)
    ap.add_argument('--z-gate', type=float, default=None)
    ap.add_argument('--pitch-trim-deg', type=float, default=None)
    ap.add_argument('--extra-lead-s', type=float, default=None)
    ap.add_argument('--shoot-delay', type=float, default=None)
    ap.add_argument('--fire-pacing', type=int, default=None, help='1 开点射节流，0 连续开火测上限')
    ap.add_argument('--max-shots-per-window', type=int, default=None)
    ap.add_argument('--heat-guard', type=int, default=None)
    ap.add_argument('--warmup', type=float, default=14.0)
    ap.add_argument('--measure', type=float, default=45.0)
    ap.add_argument('--domain-id', default='42')
    ap.add_argument('--no-shader', action='store_true', help='关闭灯条 HDR 补光（不推荐）')
    ap.add_argument('--pipeline', default='heavy', choices=['heavy', 'baseline_light'])
    ap.add_argument('--connect-only', action='store_true',
                    help='不启动模拟器，只连接已在运行的模拟器并启动视觉节点+统计（结束时绝不动模拟器）')
    ap.add_argument('--extra-gimbal-param', action='append', default=[],
                    help='额外 ros2 param 键值（逗号分隔或 key:=val 形式传 --ros-args 不便，改用 dict 形式 key=val）')
    args = ap.parse_args()

    # Monitor 进程自身必须在 rclpy.init 之前切到与模拟器相同的 ROS_DOMAIN_ID，否则收不到任何统计
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)

    os.makedirs(WORK_DIR, exist_ok=True)
    os.makedirs(RESULT_DIR, exist_ok=True)
    sim_cfg = os.path.join(WORK_DIR, f'sim_heavy_{args.tag}.yaml')

    # 1. 生成独立 sim 配置
    mk_cmd = [
        '/usr/bin/python3', os.path.join(WS, 'tools/heavy_outpost/make_sim_config.py'),
        '--out', sim_cfg,
        '--servo-speed', str(args.servo_speed),
        '--projectile-speed', str(args.shoot_speed),
        '--spin-omega', str(args.spin_omega),
        '--distance', str(args.distance),
        '--fire-rate-hz', '10.0',
    ]
    if args.no_shader:
        mk_cmd.append('--no-shader')
    subprocess.run(mk_cmd, check=True)

    total_sim_dur = args.warmup + args.measure + 10.0
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(args.domain_id)
    env['DISPLAY'] = env.get('DISPLAY', ':1')
    if '/opt/ros/humble/lib' not in env.get('LD_LIBRARY_PATH', ''):
        env['LD_LIBRARY_PATH'] = '/opt/ros/humble/lib:' + env.get('LD_LIBRARY_PATH', '')
    for _py in ('/opt/ros/humble/local/lib/python3.10/dist-packages',
                '/opt/ros/humble/lib/python3.10/site-packages'):
        if _py not in env.get('PYTHONPATH', ''):
            env['PYTHONPATH'] = _py + ':' + env.get('PYTHONPATH', '')
    # 软件渲染环境（当前无 N 卡驱动）；若显式 USE_NVIDIA_GL=1 则走独显
    if env.get('USE_NVIDIA_GL', '0') == '1':
        env['MUJOCO_GL'] = 'egl'
        env['__NV_PRIME_RENDER_OFFLOAD'] = '1'
        env['__GLX_VENDOR_LIBRARY_NAME'] = 'nvidia'
        env['__EGL_VENDOR_LIBRARY_FILENAMES'] = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
    else:
        env['MUJOCO_GL'] = 'glfw'
        env['LIBGL_ALWAYS_SOFTWARE'] = '1'
        env['__GLX_VENDOR_LIBRARY_NAME'] = 'mesa'
        for k in ('__NV_PRIME_RENDER_OFFLOAD', '__EGL_VENDOR_LIBRARY_FILENAMES'):
            env.pop(k, None)

    sim_log = open(os.path.join(RESULT_DIR, f'{args.tag}_sim.log'), 'w')
    aim_log = open(os.path.join(RESULT_DIR, f'{args.tag}_aim.log'), 'w')

    sim_proc = None
    aim_proc = None
    rclpy.init()
    node = Monitor()
    summary = {}
    try:
        # 2. 启动模拟器（--connect-only 时跳过，直接接入用户已启动好的模拟器）
        if args.connect_only:
            from rosgraph_msgs.msg import Clock
            clock_cnt = [0]
            clock_sub = node.create_subscription(
                Clock, '/clock', lambda m: clock_cnt.__setitem__(0, clock_cnt[0] + 1), 50)
            wait_end = time.monotonic() + 8.0
            while time.monotonic() < wait_end and clock_cnt[0] < 5:
                spin_for(node, 0.1)
            node.destroy_subscription(clock_sub)
            if clock_cnt[0] < 5:
                raise RuntimeError(
                    f'在 ROS_DOMAIN_ID={args.domain_id} 上没收到模拟器 /clock！'
                    '请先在普通终端启动模拟器（例如 tools/heavy_outpost/run_sim_heavy.sh）')
            print(f'[{args.tag}] 已接入正在运行的模拟器（--connect-only，不启动也不结束模拟器）')
        else:
            sim_proc = subprocess.Popen(
                ['stdbuf', '-oL', '-eL', SIM_BIN, '--config', sim_cfg, '--duration', str(total_sim_dur)],
                cwd=WORK_DIR, env=env, stdout=sim_log, stderr=subprocess.STDOUT,
                start_new_session=True)
            time.sleep(3.0)
            if sim_proc.poll() is not None:
                raise RuntimeError('模拟器提前退出，见 sim.log')

        # 3. 启动自瞄管线（在干净的 bash 环境里 source ROS 与本仓库 install）
        if args.pipeline == 'heavy':
            launch_cmd = (
                f'ros2 launch bringup armor_heavy_outpost_launch.py '
                f'use_mujoco:=True use_sim_time:=True '
                f'heavy_stance_mode:={args.stance} '
                f'heavy_shoot_speed:={args.shoot_speed} '
                f'heavy_spin_sign:={args.spin_sign} '
                f'tracker_overlay_debug:=False'
            )
        else:
            launch_cmd = (
                f'ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True '
                f'tracker_overlay_debug:=False'
            )
        bash_script = (
            'source /opt/ros/humble/setup.bash && '
            f'source {WS}/install/setup.bash && '
            f'exec {launch_cmd}'
        )
        aim_proc = subprocess.Popen(
            ['/bin/bash', '-c', bash_script],
            cwd=WORK_DIR, env=env, stdout=aim_log, stderr=subprocess.STDOUT,
            start_new_session=True)

        print(f'[{args.tag}] 预热 {args.warmup:.0f}s ...')
        spin_for(node, args.warmup)

        # 4. 记录测量起点（含管线运行期计数），可选应用额外 gimbal 参数
        if args.pipeline == 'heavy' and args.extra_gimbal_param:
            # 通过 ros2 param set 在线修改参数（支持独立调参验证）
            for kv in args.extra_gimbal_param:
                k, v = kv.split('=', 1)
                subprocess.run(
                    ['ros2', 'param', 'set', '/gimbal_controller', k, v],
                    env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5)
            spin_for(node, 1.0)

        shot_start = node.shot_count
        stats_start = dict(node.stats) if node.stats else {}
        dbg_mark_start = len(node.dbg)
        t_meas_start = time.monotonic()
        print(f'[{args.tag}] 正式测量 {args.measure:.0f}s（起始 shot_id={shot_start}）...')

        spin_for(node, args.measure)
        t_meas_end = time.monotonic()
        shot_end_before_tail = node.shot_count

        # 给所有在飞子弹留足落地时间（飞行时间约 0.2s，尾部 1.2s 足够）
        spin_for(node, 1.2)
        shot_end = node.shot_count

        # 逐发精确对账：对 [shot_start+1, shot_end_before_tail] 每一发查它的首次接触结果
        fired_ids = list(range(shot_start + 1, shot_end_before_tail + 1))
        hits_outpost = 0
        hits_any = 0
        outcomes = {'outpost': 0, 'environment': 0, 'armor': 0, 'rune': 0, 'no_contact': 0}
        for sid in fired_ids:
            ev = node.hit_by_id.get(sid)
            if ev is None:
                outcomes['no_contact'] += 1
                continue
            tt = ev.get('target_type', 'environment')
            outcomes[tt] = outcomes.get(tt, 0) + 1
            if ev.get('armor_hit'):
                hits_any += 1
            if tt == 'outpost':
                hits_outpost += 1

        # 官方统计 delta 交叉校验
        d_off_shots = (node.stats.get('shots', 0) - stats_start.get('shots', 0)) if node.stats else 0
        d_off_hits = (node.stats.get('hits', 0) - stats_start.get('hits', 0)) if node.stats else 0
        op_hits_start = sum(stats_start.get('outpost_plate_hits', [0, 0, 0]))
        op_hits_end = sum(node.stats.get('outpost_plate_hits', [0, 0, 0])) if node.stats else 0
        plate_hits = [
            (node.stats['outpost_plate_hits'][i] - stats_start['outpost_plate_hits'][i])
            for i in range(3)
        ] if node.stats and 'outpost_plate_hits' in stats_start else [0, 0, 0]

        dbg = node.dbg[dbg_mark_start:]
        n_dbg = len(dbg)
        win_samples = [d for d in dbg if d.get('win', 0) == 1]
        tracking_samples = [d for d in dbg if d.get('tracking', 0) == 1]
        settled_samples = [d for d in dbg if d.get('settled', 0) == 1]
        win_durs = [d['win_last_ms'] for d in dbg if d.get('win_last_ms', 0) > 0]
        max_heat = max((d.get('heat', 0) for d in dbg), default=0.0)
        planner_shots_in_window = (
            dbg[-1]['shots'] - (dbg[0]['shots'] if dbg else 0)) if dbg else 0
        planner_win_count = (
            (dbg[-1]['windows'] - dbg[0]['windows']) if n_dbg >= 2 else 0)

        # 窗口开启期间云台实际运动幅度（相邻样本角度差累加）
        gun_move_win_deg = 0.0
        for a, b in zip(dbg, dbg[1:]):
            if a.get('win') and b.get('win'):
                dy = (b['yaw_act'] - a['yaw_act'] + math.pi) % (2 * math.pi) - math.pi
                dp = b['pitch_act'] - a['pitch_act']
                gun_move_win_deg += (abs(dy) + abs(dp)) * 180.0 / math.pi

        mean_cx = sum(d['cx'] for d in dbg) / n_dbg if n_dbg else 0.0
        mean_cy = sum(d['cy'] for d in dbg) / n_dbg if n_dbg else 0.0
        mean_za = sum(d['za'] for d in dbg) / n_dbg if n_dbg else 0.0
        mean_dz1 = sum(d['dz1'] for d in dbg) / n_dbg if n_dbg else 0.0
        mean_dz2 = sum(d['dz2'] for d in dbg) / n_dbg if n_dbg else 0.0
        mean_pitch_st = sum(d['pitch_st'] for d in dbg if d.get('stance_valid')) / max(
            1, sum(1 for d in dbg if d.get('stance_valid')))
        mean_vyaw = (
            sum(d['v_yaw'] for d in tracking_samples) / len(tracking_samples)
            if tracking_samples else 0.0)

        hit_rate = (100.0 * hits_outpost / len(fired_ids)) if fired_ids else 0.0
        dur = t_meas_end - t_meas_start
        summary = {
            'tag': args.tag,
            'pipeline': args.pipeline,
            'stance': args.stance,
            'servo_max_speed': args.servo_speed,
            'projectile_speed': args.shoot_speed,
            'spin_omega_true': args.spin_omega,
            'distance_m': args.distance,
            'measure_seconds': round(dur, 2),
            'shots_exact': len(fired_ids),
            'hits_outpost_exact': hits_outpost,
            'hit_rate_pct': round(hit_rate, 2),
            'outcomes': outcomes,
            'crosscheck_official_shots_delta': d_off_shots,
            'crosscheck_official_hits_delta_incl_tail': d_off_hits,
            'outpost_hits_official_delta': op_hits_end - op_hits_start,
            'outpost_plate_hits': plate_hits,
            'planner_shots_in_measure_window': planner_shots_in_window,
            'windows_completed_in_measure': planner_win_count,
            'window_open_duty_pct': round(100.0 * len(win_samples) / max(1, n_dbg), 2),
            'window_duration_p50_ms': round(pct(win_durs, 50), 1),
            'window_duration_mean_ms': round(sum(win_durs) / max(1, len(win_durs)), 1),
            'last_reported_avg_window_ms': round(dbg[-1]['win_avg_ms'], 1) if dbg else 0.0,
            'gun_move_during_windows_deg': round(gun_move_win_deg, 3),
            'tracking_ratio_pct': round(100.0 * len(tracking_samples) / max(1, n_dbg), 1),
            'settled_ratio_pct': round(100.0 * len(settled_samples) / max(1, n_dbg), 1),
            'mean_cx': round(mean_cx, 4),
            'mean_cy': round(mean_cy, 4),
            'mean_za': round(mean_za, 4),
            'mean_dz1': round(mean_dz1, 4),
            'mean_dz2': round(mean_dz2, 4),
            'mean_stance_pitch_deg': round(mean_pitch_st * 180.0 / math.pi, 3),
            'mean_v_yaw_when_tracking': round(mean_vyaw, 4),
            'max_heat': round(max_heat, 1),
        }

        print('\n================ 评测结果 ================')
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        res_path = os.path.join(RESULT_DIR, f'{args.tag}_summary.json')
        with open(res_path, 'w') as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        print(f'结果已保存: {res_path}')

    finally:
        kill_group(aim_proc)
        kill_group(sim_proc)
        node.destroy_node()
        rclpy.shutdown()
        sim_log.close()
        aim_log.close()
        # 确认没有自己残留的进程还活着
        subprocess.run(
            "ps -eo pid,args | grep -E 'armor_detector_node|armor_tracker_node|gimbal_controller|rm_auto_aim_sim' "
            "| grep -v grep || true", shell=True)


if __name__ == '__main__':
    main()
