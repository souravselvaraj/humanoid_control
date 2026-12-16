#!/usr/bin/env python3
"""Paired comparison of two controller arms under sensor outages (D-068): the same seeds (sensor noise and biases) and the
same fault onsets in both arms. The seed is the independent unit: the onsets of one seed share everything before the fault.

Usage: scripts/outage_paired.py OUT_DIR --arm NAME=EXECUTABLE --arm NAME=EXECUTABLE [--seeds 701-720] [--onsets 4.2:6.3:0.1]
                                [--fault "outage 0.05"] [--gait walk|stand] [--duration 10] [--jobs 8] [--report-only]
The first arm is the reference. EXECUTABLE is called with g1_mpc_sim's arguments (a wrapper fixes binary and configuration).
Reports regressions and improvements separately, and an interval for the difference in the share of falls. It never reports
"equivalent": an interval that contains zero says how large a difference the data cannot exclude.
"""
import argparse, collections, concurrent.futures as cf, csv, os, random, re, subprocess

import sweep_jobs
from robustness_seeds import NOISE1

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SENSORS = {**{k: 2 * v for k, v in NOISE1.items()}, 'bias_q': 0.002, 'bias_gyro': 0.005, 'bias_accel': 0.05, 'bias_orientation': 0.005}
FIELDS = ['arm', 'seed', 'onset', 'fell', 't_fall', 'mode', 'latched', 't_escalated', 'max_tilt']


def run(exe, a, seed, onset):
    kind, dur = a.fault.split()
    cmd = [exe, '--estimator', 'ekf', '--duration', str(a.duration), '--packet-fault', kind, f'{onset:.3f}', dur]
    cmd += ['--gait', 'walk', '--vx', '0.1'] if a.gait == 'walk' else ['--gait', 'stand']
    cmd += ['--set', f'simulation.seed={seed}'] + sum((['--set', f'simulation.{k}={v}'] for k, v in SENSORS.items()), [])
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    m = re.search(r'safety: mode (\w+) \(latched faults (0x[0-9a-f]+), escalated at ([-0-9.]+) s\)', p.stdout)
    if not m: raise RuntimeError(f'{cmd}: no result\n{p.stderr[-500:]}')
    fell = re.search(r'FALL detected at t = ([0-9.]+)', p.stdout)
    tilt = re.search(r'pelvis tilt \(ground truth, before any fall\): max ([0-9.]+)', p.stdout)
    return dict(seed=seed, onset=f'{onset:.2f}', fell=int(bool(fell)), t_fall=fell.group(1) if fell else '', mode=m.group(1), latched=m.group(2),
                t_escalated=m.group(3), max_tilt=tilt.group(1) if tilt else '')


def report(rows, arms):
    ref, new = arms
    by = {(r['arm'], int(r['seed']), r['onset']): r for r in rows}
    seeds = sorted({k[1] for k in by}); onsets = sorted({k[2] for k in by}, key=float)
    fell = lambda arm, s, o: int(by[arm, s, o]['fell'])
    worse = [(s, o) for s in seeds for o in onsets if fell(new, s, o) > fell(ref, s, o)]
    better = [(s, o) for s in seeds for o in onsets if fell(new, s, o) < fell(ref, s, o)]
    n = len(seeds) * len(onsets)
    for arm in arms:
        f = [by[arm, s, o] for s in seeds for o in onsets if fell(arm, s, o)]
        modes = collections.Counter(r['mode'] for r in f)
        print(f"{arm}: {len(f)} of {n} runs fell (final mode of these: {dict(modes)}); escalated {sum(float(by[arm, s, o]['t_escalated']) >= 0 for s in seeds for o in onsets)}")
    both = sum(fell(ref, s, o) and fell(new, s, o) for s in seeds for o in onsets)
    print(f'both fell {both} | REGRESSIONS ({ref} stands, {new} falls) {len(worse)} on {len({s for s, _ in worse})} seeds | '
          f'IMPROVEMENTS ({ref} falls, {new} stands) {len(better)} on {len({s for s, _ in better})} seeds')
    d = [sum(fell(new, s, o) - fell(ref, s, o) for o in onsets) / len(onsets) for s in seeds]
    rng = random.Random(1)
    boot = sorted(sum(rng.choices(d, k=len(d))) / len(d) for _ in range(20000))
    mean = sum(d) / len(d)
    flips = sum(abs(sum(x * rng.choice((-1, 1)) for x in d)) >= abs(sum(d)) - 1e-12 for _ in range(20000)) / 20000
    print(f'share of falls, {new} minus {ref}: {100 * mean:+.1f} points, 95 % interval [{100 * boot[499]:+.1f}, {100 * boot[19499]:+.1f}] '
          f'(bootstrap over {len(seeds)} seeds); sign-flip test over seeds p = {flips:.3f}')
    print('by onset (falls ' + ' / '.join(arms) + f', regressions, improvements; {len(seeds)} seeds):')
    for o in onsets:
        print(f"  {o} s: {sum(fell(ref, s, o) for s in seeds):3d} / {sum(fell(new, s, o) for s in seeds):3d}   {sum(x == o for _, x in worse):3d} {sum(x == o for _, x in better):3d}")
    for name, cases, arm in (('regressions', worse, new), ('improvements', better, ref)):
        late = [float(by[arm, s, o]['t_fall']) - float(o) for s, o in cases]
        if late: print(f'{name}: time from the onset to the fall, median {sorted(late)[len(late) // 2]:.2f} s, range {min(late):.2f} to {max(late):.2f}; cases (seed@onset): '
                       + ' '.join(f'{s}@{o}' for s, o in cases[:60]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--arm', action='append', required=True); ap.add_argument('--seeds', default='701-720')
    ap.add_argument('--onsets', default='4.2:6.3:0.1'); ap.add_argument('--fault', default='outage 0.05'); ap.add_argument('--gait', default='walk')
    ap.add_argument('--duration', type=float, default=10.0); ap.add_argument('--jobs', type=int, default=8); ap.add_argument('--report-only', action='store_true')
    a = ap.parse_args()
    arms = [x.split('=', 1) for x in a.arm]
    if len(arms) != 2: ap.error('two arms expected')
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, 'runs.csv')
    rows = list(csv.DictReader(open(path))) if os.path.exists(path) else []
    if not a.report_only:
        sweep_jobs.yield_to_desktop()
        lo, hi = map(int, a.seeds.split('-')); o0, o1, do = map(float, a.onsets.split(':'))
        onsets = [o0 + k * do for k in range(int(round((o1 - o0) / do)) + 1)]
        done = {(r['arm'], int(r['seed']), r['onset']) for r in rows}
        todo = [(n, e, s, o) for s in range(lo, hi + 1) for o in onsets for n, e in arms if (n, s, f'{o:.2f}') not in done]  # resumable
        with open(path, 'a', newline='') as f, cf.ThreadPoolExecutor(sweep_jobs.limit(a.jobs)) as ex:
            w = csv.DictWriter(f, fieldnames=FIELDS)
            if not rows: w.writeheader()
            for (n, *_), r in zip(todo, ex.map(lambda j: run(j[1], a, j[2], j[3]), todo)):
                w.writerow({'arm': n, **r}); f.flush()
        rows = list(csv.DictReader(open(path)))
    report(rows, [n for n, _ in arms])


if __name__ == '__main__':
    main()
