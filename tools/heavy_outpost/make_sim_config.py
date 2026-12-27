#!/usr/bin/python3
# 生成重装前哨站吊射专用的 MuJoCo 仿真配置（只读原 sim.yaml，输出到独立目录，绝不修改模拟器文件）。
#
# 用法：
#   /usr/bin/python3 make_sim_config.py --out /tmp/heavy_outpost_sim/sim_heavy.yaml \
#       --servo-speed 1.0 --projectile-speed 16.5 --spin-omega 2.51327412287
import argparse
import os

import yaml


def find_base_sim_yaml():
    candidates = [
        os.path.expanduser('~/RM_auto_aim_sim/src/rm_auto_aim_sim/config/sim.yaml'),
    ]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(
            get_package_share_directory('rm_auto_aim_sim'), 'config', 'sim.yaml'))
    except Exception:
        pass
    for p in candidates:
        if os.path.isfile(p):
            return os.path.realpath(p)
    raise FileNotFoundError('找不到模拟器原始 sim.yaml')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--servo-speed', type=float, default=1.0,
                    help='云台伺服最大角速度 rad/s（重装慢云台建议 0.6~2.0，原默认 8.0）')
    ap.add_argument('--projectile-speed', type=float, default=16.5,
                    help='弹丸初速 m/s（规则 42mm 上限 16.5）')
    ap.add_argument('--projectile-diameter', type=float, default=0.0425,
                    help='弹丸直径 m（42mm 弹丸 42.5mm）')
    ap.add_argument('--projectile-mass', type=float, default=0.0445,
                    help='弹丸质量 kg（42mm 弹丸 44.5g）')
    ap.add_argument('--fire-rate-hz', type=float, default=10.0,
                    help='连射频率 Hz（脉冲时长 0.03s < 1/10s，保证单脉冲只出一发）')
    ap.add_argument('--spin-omega', type=float, default=2.513274122871834,
                    help='前哨站角速度 rad/s（+ 逆时针，- 顺时针）')
    ap.add_argument('--distance', type=float, default=4.0,
                    help='前哨站圆心相对云台底座的前后距离 m（云台在 x=-5）')
    ap.add_argument('--no-shader', action='store_true',
                    help='关闭 HDR shader（注意：关闭后灯条无补光，默认 binary_thres=140 会大量漏检，不推荐）')
    args = ap.parse_args()

    base_path = find_base_sim_yaml()
    base_dir = os.path.dirname(base_path)
    with open(base_path, 'r') as f:
        data = yaml.safe_load(f)

    r = data['rm_auto_aim_sim']['ros__parameters']
    # 场景文件路径解析成绝对路径（原 sim.yaml 用 ../scenes/lab.xml 相对自身目录）
    scene_rel = r.get('scene_path', '../scenes/lab.xml')
    scene_abs = scene_rel if os.path.isabs(scene_rel) else os.path.normpath(
        os.path.join(base_dir, scene_rel))
    r['scene_path'] = scene_abs

    # 靶标开关：只开前哨站（模拟器会发 /sim/outpost_enabled=true 让自瞄自动保持前哨站模式）
    r['armor_enabled'] = False
    r['outpost_enabled'] = True
    r['rune_enabled'] = False
    r['initial_mode'] = 'auto'
    r['initial_view'] = 'orbit'

    # 前哨站几何与转速
    r['outpost_x'] = -5.0 + args.distance
    r['outpost_y'] = 0.0
    r['outpost_angular_speed'] = args.spin_omega
    r['outpost_color'] = 'red'

    # 大弹丸（42mm 规则参数）与重云台伺服
    r['projectile_speed'] = args.projectile_speed
    r['projectile_diameter'] = args.projectile_diameter
    r['projectile_mass'] = args.projectile_mass
    r['fire_rate_hz'] = args.fire_rate_hz
    r['servo_max_speed'] = args.servo_speed

    # 相机与界面（照顾当前无 N 卡驱动时的 Mesa 软件渲染）
    r['camera_shader'] = not bool(args.no_shader)
    r['viewer_max_fps'] = 10.0
    r['show_charts'] = False
    r['show_perf_plots'] = False

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    print(f'已生成重装仿真配置: {args.out}（未改动原 sim.yaml）')
    print(f'  距离={args.distance}m 转速={args.spin_omega:.4f}rad/s 伺服限速={args.servo_speed}rad/s '
          f'弹速={args.projectile_speed}m/s 弹径={args.projectile_diameter}m')


if __name__ == '__main__':
    main()
