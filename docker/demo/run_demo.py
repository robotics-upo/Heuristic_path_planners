"""Headless check of Heuristic_path_planners. Default: short demo. --full: all tables (raw paths go to --out)."""
import argparse
import json
import os
import subprocess
import sys
import tempfile
import time

import numpy as np
from scipy import ndimage

import btmap

MAPS = '/ws/src/heuristic_planners/resources/3dmaps/'
NAMES = {'astar': 'astar', 'costastar': 'astar_m1', 'astarsafetycost': 'astar_m2', 'thetastar': 'thetastar',
         'costhetastar': 'thetastar_m1', 'thetastarsafetycost': 'thetastar_m2', 'lazythetastar': 'lazy',
         'costlazythetastar': 'lazy_m1', 'costlazythetastarmodified': 'lazy_m1mod', 'lazythetastarsafetycost': 'lazy_m2'}
SCEN = {'S4': ('maze', ('50', '50', '7.3')), 'S5': ('mbzirc_challenge3', ('60', '48', '20')),
        'S6': ('mbzirc_challenge3', ('60', '48', '20'))}
FULL_WORLD = ('60', '60', '20')
# CALT*+M1 / A*, Table 1 of arXiv 2505.24024: time, length, explored nodes, mean distance, mean angle
TABLE1 = {'S4': (3.566, 0.988, 1.004, 0.991, 0.588), 'S5': (2.577, 0.969, 0.997, 0.989, 0.430),
          'S6': (2.807, 0.972, 0.999, 0.987, 0.670)}
COLS = ('ms', 'length', 'explored', 'clear_mean', 'head_authors', 'head_true', 'head_sum')
CHECKS = []


def check(ok, text):
    CHECKS.append(bool(ok))
    print('[demo] %s %s' % ('PASS' if ok else 'FAIL', text), flush=True)


def driver(cfg, scen, pairs, out, reps, planners):
    name, world = SCEN[scen]
    if cfg == 'A' and name != 'maze':
        world = FULL_WORLD
    mode, cw, los, exe = {'A': ('shipped', '4.0', '2.0', '/ws/driver'), 'B': ('inv', '500', '1.0', '/ws/driver'),
                          'C': ('edf', '500', '1.0', '/ws/driver_edf')}[cfg]
    cmd = [exe, MAPS + name + '.bt', MAPS + name + '.gridm', mode, *world, cw, los, pairs, out, str(reps), *planners]
    log = subprocess.run(cmd, check=True, stdout=subprocess.PIPE, universal_newlines=True, timeout=3500).stdout
    return [ln for ln in log.split('\n') if ln.startswith('DONE')]


def make_pairs(scen, out, n=20):
    path = os.path.join(out, 'occ_%s.bin' % scen)
    driver('B', scen, '-', path, 1, ['astar'])
    head = np.fromfile(path, np.int32, 3)
    occ = np.fromfile(path, np.uint8, offset=12).reshape(head[::-1]).transpose(2, 1, 0).astype(bool)
    os.remove(path)
    lab, _ = ndimage.label(~occ, np.ones((3, 3, 3)))
    rng = np.random.RandomState(2022 + int(scen[1]))
    if scen == 'S4':
        main = np.bincount(lab[:, :, 13:34][lab[:, :, 13:34] > 0]).argmax()
    else:
        main = lab[5, 150, 50]
    lo, hi = np.array([159, 108]), np.array([211, 162])  # tall building, cells

    def facade(side):
        gap = rng.randint(5, 16)
        ax = side // 2
        p = [0, 0, rng.randint(30, 71)]
        p[ax] = (lo[ax] - gap) if side % 2 == 0 else (hi[ax] + gap)
        p[1 - ax] = rng.randint(lo[1 - ax], hi[1 - ax] + 1)
        return p

    def draw():
        if scen == 'S4':
            a, b = ([rng.randint(0, 250), rng.randint(0, 250), rng.randint(13, 34)] for _ in range(2))
            return (a, b) if np.linalg.norm(np.subtract(a, b)) >= 50 else None
        if scen == 'S5':
            side = rng.randint(4)
            return facade(side), facade((2 if side < 2 else 0) + rng.randint(2))
        a = [rng.randint(lo[0] - 50, hi[0] + 51), rng.randint(lo[1] - 50, hi[1] + 51), rng.randint(5, 71)]
        gap = max(lo[0] - a[0], a[0] - hi[0], lo[1] - a[1], a[1] - hi[1])
        b = [rng.randint(165, 205), rng.randint(114, 157), rng.randint(31, 50)]
        return (a, b) if gap >= 5 else None
    pairs = []
    while len(pairs) < n:
        d = draw()
        if d and all(0 <= c < s for p in d for c, s in zip(p, occ.shape)) and all(lab[tuple(p)] == main for p in d):
            pairs.append(list(d[0]) + list(d[1]))
    np.savetxt(os.path.join(out, 'pairs_%s.txt' % scen), pairs, fmt='%d')
    return os.path.join(out, 'pairs_%s.txt' % scen)


def score(path, pairs, raw):
    pairs = np.loadtxt(pairs, int, ndmin=2)
    res = {}
    with open(path) as f:
        for ln in f:
            row = json.loads(ln)
            res.setdefault(row['planner'], []).append(btmap.evaluate(row, pairs[row['pair']], raw))
    return res


def ratios(res, num, den):
    out = {}
    for c in COLS:
        r = np.array([a[c] / b[c] for a, b in zip(res[num], res[den]) if a.get('valid') and b.get('valid') and b[c] > 0])
        out[c] = (float(r.mean()), float(r.std(ddof=1) / np.sqrt(len(r))) if len(r) > 1 else 0.0, len(r))
    return out


def show(title, res, base):
    print('\n%s\n%-14s %5s %10s %8s %10s %7s %7s %8s %8s %8s' % (title, 'planner', 'valid', 'ms', 'length', 'explored', 'clear',
                                                              'min', 'headA', 'head3D', 'sum3D'))
    for p, rows in res.items():
        ok = [r for r in rows if r['valid']]
        m = {c: np.mean([r[c] for r in ok]) if ok else float('nan') for c in COLS}
        print('%-14s %2d/%2d %10.1f %8.2f %10.0f %7.3f %7.3f %8.1f %8.1f %8.0f' % (
            p, len(ok), len(rows), m['ms'], m['length'], m['explored'], m['clear_mean'],
            min([r['clear_min'] for r in ok] or [0]), m['head_authors'], m['head_true'], m['head_sum']))
    for p in res:
        if p != base and p.startswith('lazy_m1') and base in res:
            r = ratios(res, p, base)
            print('  %s / %s: ' % (p, base) + '  '.join('%s %.3f+-%.3f' % (c, r[c][0], r[c][1]) for c in COLS))
    sys.stdout.flush()


def judge_table(scen, res):
    r = ratios(res, 'lazy_m1', 'astar_m1')
    t = TABLE1[scen]
    return [t[0] / 1.5 <= r['ms'][0] <= t[0] * 1.5, abs(r['length'][0] - t[1]) <= .05, abs(r['explored'][0] - t[2]) <= .05,
            abs(r['clear_mean'][0] - t[3]) <= .05, abs(r['head_authors'][0] - t[4]) <= .15]


def node_example(out, algos):
    subprocess.run(['bash', '-c', 'source /ws/devel/setup.bash && exec python3 /ws/demo/node_run.py --out "$0" --algorithms "$@"',
                    out, *algos], check=True, timeout=1500)
    with open(os.path.join(out, 'node_mbzirc_challenge3.json')) as f:
        node = json.load(f)
    pairs = os.path.join(out, 'pairs_readme.txt')
    with open(pairs, 'w') as f:
        f.write('100 100 5 200 200 20\n')
    mine = os.path.join(out, 'readme.jsonl')
    driver('A', 'S5', pairs, mine, 1, [NAMES[a] for a in algos])
    with open(mine) as f:
        rows = {r['planner']: r for r in map(json.loads, f)}
    same = 0
    for n in node:
        a = np.round(np.array(n['path']) / 0.2).astype(int).tolist()
        r = rows[NAMES[n['algorithm']]]
        same += a == r['path'] and n['explored'] == r['explored']
    check(all(len(n['path']) > 1 for n in node), 'README 3D example without RViz: %d planners answer' % len(node))
    check(same == len(node), 'driver and node give the same path and explored nodes: %d of %d' % (same, len(node)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--full', action='store_true')
    ap.add_argument('--out')
    ap.add_argument('--reps', type=int, default=1)
    ap.add_argument('--pairs', type=int, default=20)
    ap.add_argument('--steps', default='node,A,B,C')
    ap.add_argument('--scens', default='')
    args = ap.parse_args()
    out = args.out or tempfile.mkdtemp()
    t0 = time.time()
    if 'node' in args.steps:
        node_example(out, list(NAMES) if args.full else ['costastar', 'lazythetastar', 'costlazythetastar'])
    if not os.path.exists(MAPS + 'maze.gridm'):
        subprocess.run(['bash', '-c', 'source /ws/devel/setup.bash && exec python3 /ws/demo/node_run.py --map maze --out "$0"', out],
                       check=True, timeout=1500)
    # S6 takes 12 s per pair, so the short demo leaves it out.
    scens = args.scens.split(',') if args.scens else (['S4', 'S5', 'S6'] if args.full else ['S4', 'S5'])
    raws = {m: btmap.RawMap(MAPS + m + '.bt') for m in ('maze', 'mbzirc_challenge3')}
    sel = {'A': list(NAMES.values()) + ['lazy_m1_count', 'lazy_m1_fix', 'lazy_m1_fixkey'],
           'B': ['astar_m1', 'lazy_m1', 'lazy_m1_count', 'lazy_m1_fix', 'lazy_m1_fixkey'], 'C': ['astar_m1', 'lazy_m1']}
    if not args.full:
        sel = {'A': ['astar', 'astar_m1', 'lazy', 'lazy_m1'], 'C': ['astar_m1', 'lazy_m1']}
    judged, valid, fast, safe = [], [], [], []
    for scen in scens:
        pairs = make_pairs(scen, out, args.pairs)
        for cfg in [c for c in sel if c in args.steps]:
            path = os.path.join(out, 'paths_%s_%s.jsonl' % (cfg, scen))
            for ln in driver(cfg, scen, pairs, path, args.reps, sel[cfg]):
                print(cfg, scen, ln)
            res = score(path, pairs, raws[SCEN[scen][0]])
            show('%s %s (%d pairs, %d repetitions, %.0f s so far)' % (cfg, scen, args.pairs, args.reps, time.time() - t0), res, 'astar_m1')
            if cfg == 'A':
                valid += [r['valid'] for rows in res.values() for r in rows]
                m = {p: {c: np.mean([r[c] for r in rows]) for c in COLS} for p, rows in res.items()}
                fast.append(all(m['lazy_m1']['ms'] < m[p]['ms'] for p in m if p.endswith(('_m1', '_m2')) and p != 'lazy_m1'))
                safe.append(m['lazy_m1']['clear_mean'] > max(m['astar']['clear_mean'], m['lazy']['clear_mean'])
                            and m['lazy_m1']['head_authors'] < m['astar_m1']['head_authors'])
            if cfg == 'C':
                judged.append(judge_table(scen, res))
    print()
    if judged:
        for k, text in enumerate(('time ratio within a factor 1.5 of Table 1', 'length ratio within 0.05', 'explored nodes ratio within 0.05',
                                  'distance to obstacles ratio within 0.05', 'heading change ratio within 0.15')):
            check(all(j[k] for j in judged), 'K%d %s: %s = %s' % (k + 1, text, ' '.join(scens), ' '.join('yes' if j[k] else 'no' for j in judged)))
    if fast:
        check(all(fast), 'K6 Lazy Theta* M1 faster than the other cost-aware planners tested: %s' % fast)
        check(all(safe), 'K7 more clearance than plain A* and Lazy Theta*, smoother than A* M1: %s' % safe)
        check(all(valid), 'K8 paths solved, connected, free of collision: %d of %d' % (sum(valid), len(valid)))
    print('[demo] RESULT: %s (%d/%d checks, %.0f s)' % ('PASS' if all(CHECKS) else 'FAIL', sum(CHECKS), len(CHECKS), time.time() - t0))
    return 0 if all(CHECKS) else 1


if __name__ == '__main__':
    sys.exit(main())
