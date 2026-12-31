#!/usr/bin/env python3
"""Evaluate the C++ new-armor detector (new_armor_offline) against simulator GT.

Runs the C++ offline tool on a dataset built by tools/new_armor/sim/build_dataset.py
(frames/ + gt.json) and reports recall, color/number accuracy, corner error vs
ring_outer GT, false positives, and rejected-candidate diagnostics for misses.

Usage:
  python3 tools/new_armor/ros/eval_sim_cpp.py \
      --data-root tools/new_armor/sim/data/minimal \
      --out tools/new_armor/ros/eval_sim_minimal.json
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
DEFAULT_BIN = os.path.join(REPO, 'install', 'armor_detector', 'lib', 'armor_detector',
                           'new_armor_offline')


def run_tool(bin_path, frames_dir, json_path, extra=None):
    cmd = [bin_path, '--input', frames_dir, '--json', json_path, '--include-rejected', '--quiet']
    if extra:
        cmd += extra
    env = os.environ.copy()
    if not env.get('LD_LIBRARY_PATH'):
        env['LD_LIBRARY_PATH'] = os.path.join(REPO, 'install', 'armor_detector', 'lib')
    r = subprocess.run(cmd, capture_output=True, text=True, env=env)
    if r.returncode != 0:
        raise RuntimeError(f'offline tool failed: {r.stderr[-2000:]}')
    return json.load(open(json_path))


def match_plate(dets, plate, match_px):
    gx = sum(c[0] for c in plate['ring_outer']) / 4.0
    gy = sum(c[1] for c in plate['ring_outer']) / 4.0
    best = None
    for d in dets:
        c = d['corners']
        cx = sum(v[0] for v in c) / 4.0
        cy = sum(v[1] for v in c) / 4.0
        dist = math.hypot(cx - gx, cy - gy)
        if best is None or dist < best[0]:
            best = (dist, d)
    if best is not None and best[0] <= match_px:
        return best[1]
    return None


def evaluate(data_root, scenarios, bin_path, out_json, extra=None, include_extreme=False):
    report = {'scenarios': {}, 'totals': {}}
    tot = dict(gt=0, hit=0, gt_primary=0, hit_primary=0, gt_extreme=0, hit_extreme=0,
               color_ok=0, num_ok=0, fp=0, corner_errs=[], ms=[])
    for scen in scenarios:
        gt_path = os.path.join(data_root, scen, 'gt.json')
        if not os.path.exists(gt_path):
            print(f'[skip] {scen}: no gt.json')
            continue
        gt = json.load(open(gt_path))
        frames_dir = os.path.join(data_root, scen, 'frames')
        json_path = f'/tmp/new_armor_eval_{scen}.json'
        det = run_tool(bin_path, frames_dir, json_path, extra)
        by_file = {f['file']: f for f in det['frames']}
        s = dict(gt=0, hit=0, gt_primary=0, hit_primary=0, gt_extreme=0, hit_extreme=0,
                 color_ok=0, num_ok=0, fp=0, corner_errs=[], miss_reasons=[], ms=[])
        for fr in gt['frames']:
            df = by_file.get(fr['file'], {'detections': [], 'time_ms': 0.0})
            s['ms'].append(df.get('time_ms', 0.0))
            acc = [d for d in df['detections'] if d.get('accepted')]
            rej = [d for d in df['detections'] if not d.get('accepted')]
            matched = set()
            plates = list(fr.get('plates', []))
            if include_extreme:
                for p in fr.get('extreme', []):
                    q = dict(p)
                    q.setdefault('ring_outer', p.get('ring_outer'))
                    if q.get('ring_outer'):
                        q['extreme'] = True
                        plates.append(q)
            for p in plates:
                if not p.get('ring_outer'):
                    continue
                s['gt'] += 1
                tot['gt'] += 1
                is_ext = bool(p.get('extreme')) or p.get('view_deg', 0) >= 60 or p['area_px2'] < 1200
                if is_ext:
                    s['gt_extreme'] += 1
                    tot['gt_extreme'] += 1
                else:
                    s['gt_primary'] += 1
                    tot['gt_primary'] += 1
                match_px = max(12.0, 0.6 * math.sqrt(p['area_px2']))
                d = match_plate(acc, p, match_px)
                if d is None:
                    # explain with nearest rejected candidate
                    gx = sum(c[0] for c in p['ring_outer']) / 4.0
                    gy = sum(c[1] for c in p['ring_outer']) / 4.0
                    near = None
                    for r in rej:
                        cx = sum(v[0] for v in r['corners']) / 4.0
                        cy = sum(v[1] for v in r['corners']) / 4.0
                        if math.hypot(cx - gx, cy - gy) < 60 and (near is None or True):
                            near = r
                    why = ''
                    if near is not None:
                        why = (f"rej map={near['used_white_map']} rp={near['ring_peak']:.0f} "
                               f"cov={near['ring_coverage']:.2f} rm={near['ring_mean']:.0f} "
                               f"gap={near['ring_gap']:.0f} bright={near['interior_bright']:.2f} "
                               f"med={near['interior_median']:.0f} sc={near['digit_score']:.2f} "
                               f"mg={near['digit_margin']:.2f} sx={near['ring_scale']:.2f}/"
                               f"{near['ring_scale_y']:.2f} {near['color']}{near['number']}")
                    s['miss_reasons'].append(
                        f"{fr['file']} p{p['plate']} v{p['view_deg']:.0f} {p['color']}{p['number']} "
                        f"area{p['area_px2']:.0f} {why}")
                    continue
                s['hit'] += 1
                tot['hit'] += 1
                if is_ext:
                    s['hit_extreme'] += 1
                    tot['hit_extreme'] += 1
                else:
                    s['hit_primary'] += 1
                    tot['hit_primary'] += 1
                matched.add(id(d))
                if d['color'] == p['color']:
                    s['color_ok'] += 1
                    tot['color_ok'] += 1
                if d['number'] == p['number']:
                    s['num_ok'] += 1
                    tot['num_ok'] += 1
                errs = [math.hypot(d['corners'][i][0] - p['ring_outer'][i][0],
                                   d['corners'][i][1] - p['ring_outer'][i][1]) for i in range(4)]
                s['corner_errs'].append(sum(errs) / 4.0)
                tot['corner_errs'].append(sum(errs) / 4.0)
            # FPs: accepted detections not matched to any GT
            matched_dets = set()
            for p in plates:
                if not p.get('ring_outer'):
                    continue
                d = match_plate(acc, p, max(12.0, 0.6 * math.sqrt(p['area_px2'])))
                if d is not None:
                    matched_dets.add(id(d))
            for d in acc:
                if id(d) not in matched_dets:
                    s['fp'] += 1
                    tot['fp'] += 1
        report['scenarios'][scen] = s
        print(f"[{scen}] GT={s['gt']} hit={s['hit']} primary={s['hit_primary']}/{s['gt_primary']} "
              f"color={s['color_ok']}/{s['hit']} num={s['num_ok']}/{s['hit']} fp={s['fp']} "
              f"corner_mean={sum(s['corner_errs'])/max(1,len(s['corner_errs'])):.2f}px "
              f"ms={sum(s['ms'])/max(1,len(s['ms'])):.1f}")
        if s['miss_reasons']:
            print('  misses:')
            for m in s['miss_reasons'][:6]:
                print('   ', m)

    def pct(v, q):
        if not v:
            return 0.0
        vv = sorted(v)
        return vv[min(len(vv) - 1, int(q * (len(vv) - 1)))]

    tot['corner_mean'] = sum(tot['corner_errs']) / max(1, len(tot['corner_errs']))
    tot['corner_median'] = pct(tot['corner_errs'], 0.5)
    tot['corner_p95'] = pct(tot['corner_errs'], 0.95)
    tot['avg_ms'] = sum(tot['ms']) / max(1, len(tot['ms']))
    report['totals'] = tot
    print(f"\nTOTAL GT={tot['gt']} hit={tot['hit']} (primary {tot['hit_primary']}/{tot['gt_primary']}, "
          f"extreme {tot['hit_extreme']}/{tot['gt_extreme']}) "
          f"color_acc={tot['color_ok']/max(1,tot['hit']):.3f} num_acc={tot['num_ok']/max(1,tot['hit']):.3f} "
          f"FP={tot['fp']} corner_mean={tot['corner_mean']:.2f}px median={tot['corner_median']:.2f} "
          f"p95={tot['corner_p95']:.2f} avg_ms={tot['avg_ms']:.1f}")
    report['totals'] = {k: (v if not isinstance(v, list) else None) for k, v in report['totals'].items()}
    if out_json:
        json.dump(report, open(out_json, 'w'), indent=1, ensure_ascii=False)
        print('wrote', out_json)
    return report


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data-root', default=os.path.join(REPO, 'tools/new_armor/sim/data/minimal'))
    ap.add_argument('--scenarios', default='all')
    ap.add_argument('--bin', default=DEFAULT_BIN)
    ap.add_argument('--out', default=os.path.join(HERE, 'eval_sim_cpp.json'))
    ap.add_argument('--include-extreme', action='store_true')
    ap.add_argument('--extra', default='', help='extra args passed to new_armor_offline')
    args = ap.parse_args()
    if args.scenarios == 'all':
        scenarios = sorted(d for d in os.listdir(args.data_root)
                           if os.path.isdir(os.path.join(args.data_root, d)))
    else:
        scenarios = args.scenarios.split(',')
    extra = args.extra.split() if args.extra else None
    evaluate(args.data_root, scenarios, args.bin, args.out, extra, args.include_extreme)


if __name__ == '__main__':
    main()
