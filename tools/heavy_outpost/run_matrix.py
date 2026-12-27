#!/usr/bin/python3
# 重装前哨站吊射矩阵批量评测驱动（严格串行运行，避免多开模拟器抢占 CPU 导致时序失真）。
# 结果输出到 ~/heavy_outpost_eval_results/matrix_results.json 与 matrix_summary.csv（不污染 git 仓库）。
import argparse
import csv
import json
import os
import subprocess
import sys
import time

WS = os.path.expanduser('~/RM_vision_HBUT')
RESULT_DIR = os.path.expanduser('~/heavy_outpost_eval_results')

# 每项: (tag, dict_of_args)
MATRIX = [
    ('m3_fixed_s1.0_pos',   dict(stance='fixed',      servo_speed=1.0,  spin_omega=2.513274, distance=4.0)),
    ('m3_fixed_s0.4_pos',   dict(stance='fixed',      servo_speed=0.4,  spin_omega=2.513274, distance=4.0)),
    ('m3_fixed_s1.0_neg',   dict(stance='fixed',      servo_speed=1.0,  spin_omega=-2.513274, distance=4.0)),
    ('m3_step_s1.0_pos',    dict(stance='pitch_step', servo_speed=1.0,  spin_omega=2.513274, distance=4.0)),
    ('m3_step_s0.4_pos',    dict(stance='pitch_step', servo_speed=0.4,  spin_omega=2.513274, distance=4.0)),
    ('m3_step_s0.4_neg',    dict(stance='pitch_step', servo_speed=0.4,  spin_omega=-2.513274, distance=4.0)),
    ('m3_step_s0.25_pos',   dict(stance='pitch_step', servo_speed=0.25, spin_omega=2.513274, distance=4.0)),
    ('m3_fixed_s1.0_d5.5',  dict(stance='fixed',      servo_speed=1.0,  spin_omega=2.513274, distance=5.5)),
    ('m3_step_s1.0_d5.5',   dict(stance='pitch_step', servo_speed=1.0,  spin_omega=2.513274, distance=5.5)),
    ('m3_fixed_w065_wide',  dict(stance='fixed',      servo_speed=1.0,  spin_omega=2.513274, distance=4.0, w_gate=0.065)),
    ('m3_fixed_w030_tight', dict(stance='fixed',      servo_speed=1.0,  spin_omega=2.513274, distance=4.0, w_gate=0.030)),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--warmup', type=float, default=14.0)
    ap.add_argument('--measure', type=float, default=45.0)
    ap.add_argument('--only', default='', help='只跑 tag 中包含该子串的项（逗号分隔多个子串）')
    args = ap.parse_args()

    os.makedirs(RESULT_DIR, exist_ok=True)
    results = []
    filters = [s for s in args.only.split(',') if s]

    for tag, cfg in MATRIX:
        if filters and not any(f in tag for f in filters):
            continue
        cmd = [
            sys.executable, os.path.join(WS, 'tools/heavy_outpost/run_eval.py'),
            '--tag', tag,
            '--stance', cfg['stance'],
            '--servo-speed', str(cfg['servo_speed']),
            '--spin-omega', str(cfg['spin_omega']),
            '--distance', str(cfg['distance']),
            '--warmup', str(args.warmup),
            '--measure', str(args.measure),
        ]
        # 门限通过 ros2 param set 在线设置（无需重启节点即可做参数敏感性对比）
        if 'w_gate' in cfg:
            cmd += ['--extra-gimbal-param', f"outpost_heavy.w_gate={cfg['w_gate']}"]
        print(f'\n==================== 开始 {tag} ====================', flush=True)
        subprocess.run(cmd, check=False)
        summary_path = os.path.join(RESULT_DIR, f'{tag}_summary.json')
        if os.path.isfile(summary_path):
            with open(summary_path) as f:
                results.append(json.load(f))
        # 小睡 3 秒确保 DDS 端口完全释放
        time.sleep(3.0)

    out_json = os.path.join(RESULT_DIR, 'matrix_results.json')
    with open(out_json, 'w') as f:
        json.dump(results, f, ensure_ascii=False, indent=2)

    keys = [
        'tag', 'stance', 'servo_max_speed', 'spin_omega_true', 'distance_m',
        'shots_exact', 'hits_outpost_exact', 'hit_rate_pct', 'tracking_ratio_pct',
        'window_open_duty_pct', 'window_duration_p50_ms', 'last_reported_avg_window_ms',
        'gun_move_during_windows_deg', 'outpost_plate_hits', 'max_heat',
    ]
    out_csv = os.path.join(RESULT_DIR, 'matrix_summary.csv')
    with open(out_csv, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
        w.writeheader()
        for r in results:
            row = dict(r)
            row['outpost_plate_hits'] = str(row.get('outpost_plate_hits'))
            w.writerow(row)
    print(f'\n矩阵汇总已保存: {out_json}\n{out_csv}', flush=True)
    for r in results:
        print(f"{r['tag']:24s} | {r['shots_exact']:3d}发 {r['hits_outpost_exact']:3d}中 "
              f"{r['hit_rate_pct']:5.1f}% | 窗口均长 {r['last_reported_avg_window_ms']:5.1f}ms "
              f"占空 {r['window_open_duty_pct']:4.1f}% | 窗内云台转 {r['gun_move_during_windows_deg']:.2f}° "
              f"| tracking {r['tracking_ratio_pct']:.0f}%", flush=True)


if __name__ == '__main__':
    main()
