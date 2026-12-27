#!/usr/bin/python3
# 原自瞄回归测试：使用完全未修改的 src/bringup/config/params.yaml 与原节点可执行文件，
# 在模拟器里验证原四板（ARMOR）和原轻云台（OUTPOST 17mm）自瞄功能未受重装新代码影响。
# 为绕过本环境 PTY 限制，直接启动节点二进制（不经带 emulate_tty=True 的原 launch），参数与节点名保持一致。
import argparse
import json
import os
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import yaml

for _pat in ('/opt/ros/humble/lib/python3*/site-packages', '/opt/ros/humble/local/lib/python3*/dist-packages'):
    import glob
    for _p in glob.glob(_pat):
        if _p not in sys.path:
            sys.path.append(_p)

import rclpy
from run_eval import Monitor, spin_for, kill_group, WORK_DIR, RESULT_DIR

WS = os.path.expanduser('~/RM_vision_HBUT')
SIM_BIN = os.path.expanduser('~/RM_auto_aim_sim/build/rm_auto_aim_sim/rm_auto_aim_sim')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['armor4', 'outpost_light'], default='armor4')
    ap.add_argument('--warmup', type=float, default=14.0)
    ap.add_argument('--measure', type=float, default=35.0)
    ap.add_argument('--domain-id', default='45')
    args = ap.parse_args()

    os.makedirs(WORK_DIR, exist_ok=True)
    os.makedirs(RESULT_DIR, exist_ok=True)

    # 1. 从原 sim.yaml 生成对应场景（不修改原 sim.yaml）
    orig_sim_yaml = os.path.realpath(
        os.path.expanduser('~/RM_auto_aim_sim/src/rm_auto_aim_sim/config/sim.yaml'))
    with open(orig_sim_yaml) as f:
        sdata = yaml.safe_load(f)
    r = sdata['rm_auto_aim_sim']['ros__parameters']
    r['scene_path'] = os.path.normpath(os.path.join(os.path.dirname(orig_sim_yaml), r['scene_path']))
    r['rune_enabled'] = False
    r['initial_mode'] = 'auto'
    r['camera_shader'] = True
    r['show_charts'] = False
    if args.mode == 'armor4':
        r['armor_enabled'] = True
        r['outpost_enabled'] = False
        r['armor_color'] = 'blue'
        r['armor_angular_speed'] = 1.65
        r['projectile_speed'] = 25.0
        r['projectile_diameter'] = 0.017
        r['projectile_mass'] = 0.0032
        r['servo_max_speed'] = 8.0
    else:
        r['armor_enabled'] = False
        r['outpost_enabled'] = True
        r['outpost_angular_speed'] = 2.513274122871834
        r['projectile_speed'] = 25.0
        r['projectile_diameter'] = 0.017
        r['projectile_mass'] = 0.0032
        r['servo_max_speed'] = 8.0
    sim_cfg = os.path.join(WORK_DIR, f'regression_{args.mode}_sim.yaml')
    with open(sim_cfg, 'w') as f:
        yaml.safe_dump(sdata, f)

    # 2. 原 params.yaml（磁盘原文件，不做任何写回），只加 use_sim_time 与必要的 outpost_mode 开关
    with open(os.path.join(WS, 'src/bringup/config/params.yaml')) as f:
        pdata = yaml.safe_load(f)
    for sec in ('/armor_detector', '/armor_tracker', '/gimbal_controller'):
        p = pdata[sec]['ros__parameters']
        p['use_sim_time'] = True
        p['outpost_mode'] = (args.mode == 'outpost_light')
        p['use_sim_interface'] = True
    params_file = os.path.join(WORK_DIR, f'regression_{args.mode}_params.yaml')
    with open(params_file, 'w') as f:
        yaml.safe_dump(pdata, f)

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(args.domain_id)
    env['DISPLAY'] = env.get('DISPLAY', ':1')
    env['MUJOCO_GL'] = 'glfw'
    env['LIBGL_ALWAYS_SOFTWARE'] = '1'
    env['__GLX_VENDOR_LIBRARY_NAME'] = 'mesa'
    for k in ('__NV_PRIME_RENDER_OFFLOAD', '__EGL_VENDOR_LIBRARY_FILENAMES'):
        env.pop(k, None)
    env['LD_LIBRARY_PATH'] = '/opt/ros/humble/lib:' + env.get('LD_LIBRARY_PATH', '')
    env['PYTHONPATH'] = (
        '/opt/ros/humble/local/lib/python3.10/dist-packages:'
        '/opt/ros/humble/lib/python3.10/site-packages:'
        + env.get('PYTHONPATH', ''))
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)

    sim_log = open(os.path.join(RESULT_DIR, f'regression_{args.mode}_sim.log'), 'w')
    nodes_log = open(os.path.join(RESULT_DIR, f'regression_{args.mode}_nodes.log'), 'w')
    procs = []

    rclpy.init()
    node = Monitor()
    try:
        sim = subprocess.Popen(
            ['stdbuf', '-oL', '-eL', SIM_BIN, '--config', sim_cfg, '--duration',
             str(args.warmup + args.measure + 12)],
            cwd=WORK_DIR, env=env, stdout=sim_log, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(sim)
        time.sleep(3.0)

        tf_proc = subprocess.Popen([
            '/opt/ros/humble/lib/tf2_ros/static_transform_publisher',
            '--x', '0', '--y', '0', '--z', '0.26',
            '--frame-id', 'base_link', '--child-frame-id', 'odom'],
            env=env, stdout=nodes_log, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(tf_proc)

        cmds = [
            ('armor_detector',
             f'{WS}/install/armor_detector/lib/armor_detector/armor_detector_node'),
            ('gimbal_controller',
             f'{WS}/install/gimbal_controller/lib/gimbal_controller/gimbal_controller'),
            ('armor_tracker',
             f'{WS}/install/armor_tracker/lib/armor_tracker/armor_tracker_node'),
        ]
        for name, exe in cmds:
            p = subprocess.Popen(
                [exe, '--ros-args', '-r', f'__node:={name}', '--params-file', params_file],
                cwd=WORK_DIR, env=env, stdout=nodes_log, stderr=subprocess.STDOUT,
                start_new_session=True)
            procs.append(p)
            time.sleep(1.2)

        print(f'[{args.mode}] 原自瞄预热 {args.warmup}s ...')
        spin_for(node, args.warmup)
        shot_start = node.shot_count
        t0 = time.monotonic()
        print(f'[{args.mode}] 原自瞄正式测量 {args.measure}s ...')
        spin_for(node, args.measure)
        spin_for(node, 1.2)
        shot_end = node.shot_count

        fired = list(range(shot_start + 1, shot_end + 1))
        hits = sum(1 for sid in fired if node.hit_by_id.get(sid, {}).get('armor_hit'))
        rate = 100.0 * hits / len(fired) if fired else 0.0
        out = {
            'mode': args.mode,
            'heavy_param_default_check': node.get_name(),
            'shots': len(fired),
            'hits': hits,
            'hit_rate_pct': round(rate, 2),
            'measure_s': round(time.monotonic() - t0, 1),
        }
        print(json.dumps(out, ensure_ascii=False, indent=2))
    finally:
        for p in reversed(procs):
            kill_group(p)
        node.destroy_node()
        rclpy.shutdown()
        sim_log.close()
        nodes_log.close()


if __name__ == '__main__':
    main()
