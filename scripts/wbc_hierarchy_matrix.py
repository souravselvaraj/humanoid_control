#!/usr/bin/env python3
"""Alternative WBC priority structures (D-061) on the standalone demonstrations: the same task definitions, gains and
references; only levels and weights change. The weighted (wbc_weighted.conf) and strict (wbc.conf) WBCs are the baselines.

Closed loop (default): each structure drives the plant. --shadow: the baselines drive the plant and every structure solves the
same states without acting (g1_sim --shadow), which separates a structure's own torque changes from the closed loop's.
Reported: fall, WBC failures, max CoM error, max |tau|/limit, per-tick torque rate of the largest joint, latency.
Usage: scripts/wbc_hierarchy_matrix.py [--bin PATH] [--demos step,single_leg,shift_y,squat] [--only NAME,...] [--shadow] [--jobs 6]
"""
import argparse, concurrent.futures as cf, os, re, subprocess

import sweep_jobs

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CFG = f'{ROOT}/humanoid_examples/humanoid_g1/config'
DURATION = dict(stand=5, squat=10, shift_x=10, shift_y=10, arms=10, single_leg=14, step=30)
# wbc.conf as (level, weight)
BASE = dict(com=(2, 10), base_orientation=(2, 1), swing_foot=(2, 10), arms=(2, 1), unload=(2, 1e-4), angular_momentum=(3, 0.1), posture=(4, 1),
            torque=(4, 1e-4))


def levels(**tasks):
    return [f'task.{t}.{k}={x}' for t, (l, w) in tasks.items() for k, x in (('level', l), ('weight', w))]


def soft(ratio):  # one QP; consecutive levels of wbc.conf separated by a finite weight ratio
    return ['wbc.mode=weighted'] + [f'task.{t}.weight={w * ratio ** (4 - l):.6g}' for t, (l, w) in BASE.items()]


def variants():
    v = {'weighted': ('wbc_weighted.conf', []), 'strict': ('wbc.conf', [])}
    for w in (0.01, 0.1, 1, 10):
        v[f'momentum_top_{w:g}'] = ('wbc.conf', levels(angular_momentum=(2, w)))
    for w in (0.01, 0.1):
        v[f'momentum_posture{w:g}_top'] = ('wbc.conf', levels(angular_momentum=(2, 0.1), posture=(2, w)))
    for w in (0.01, 0.1, 1):
        v[f'posture{w:g}_with_momentum'] = ('wbc.conf', levels(posture=(3, w)))
    for r in (10, 100, 1000, 10000):
        v[f'soft_ratio_{r}'] = ('wbc.conf', soft(r))
    return v


def run(binary, demo, cfg, sets, extra=()):
    args = [binary, '--controller', 'wbc', '--demo', demo, '--wbc-config', f'{CFG}/{cfg}', '--duration', str(DURATION[demo])]
    for s in sets:
        args += ['--set', s]
    return subprocess.run(args + list(extra), cwd=ROOT, capture_output=True, text=True).stdout


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--bin', default=f'{ROOT}/build/release/apps/g1_sim'); p.add_argument('--demos', default='step,single_leg,shift_y,squat')
    p.add_argument('--only', default=''); p.add_argument('--shadow', action='store_true'); p.add_argument('--jobs', type=int, default=6)
    a = p.parse_args()
    sweep_jobs.yield_to_desktop()
    a.jobs = sweep_jobs.limit(a.jobs)
    v = {k: x for k, x in variants().items() if not a.only or k in a.only.split(',')}
    if a.shadow:
        specs = sum((['--shadow', f'{n}={CFG}/{c}' + ''.join(f',{s}' for s in sets)] for n, (c, sets) in v.items()), [])
        jobs = [(d, drive) for d in a.demos.split(',') for drive in ('wbc_weighted.conf', 'wbc.conf')]
        with cf.ThreadPoolExecutor(a.jobs) as ex:
            for (d, drive), out in zip(jobs, ex.map(lambda j: run(a.bin, j[0], j[1], [], specs + ['--shadow-gains', '5']), jobs)):
                print(f'== {d}, plant driven by {drive}\n' + '\n'.join(l for l in out.splitlines() if l.startswith('shadow')))
        return
    jobs = [(d, n) for d in a.demos.split(',') for n in v]
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        outs = list(ex.map(lambda j: run(a.bin, j[0], *v[j[1]]), jobs))
    print(f"{'demo':10s} {'structure':24s} {'fall [s]':>8s} {'fail':>5s} {'CoM mm':>7s} {'tau':>5s} | rate P50    P95    P99   RMS [N m/s] | latency P50 us | non-foot")
    for (d, n), t in zip(jobs, outs):
        g = lambda pat: (re.search(pat, t).group(1) if re.search(pat, t) else '-')
        com = g(r'max CoM tracking error ([0-9.]+)')
        print(f"{d:10s} {n:24s} {g(r'FALL detected at t = ([0-9.]+)'):>8s} {g(r'failures ([0-9]+)'):>5s} {1e3 * float(com) if com != '-' else float('nan'):7.1f} "
              f"{g(r'max applied .tau./effort ([0-9.]+)'):>5s} | {g(r'P50 ([0-9]+), P95'):>8s} {g(r'P95 ([0-9]+), P99 [0-9]+ N m/s'):>6s} "
              f"{g(r'P95 [0-9]+, P99 ([0-9]+) N m/s'):>6s} {g(r'RMS ([0-9]+) N m/s'):>5s}             | {g(r'latency median ([0-9]+) us'):>6s}         | {'yes' if 'non-foot' in t else 'no'}")


if __name__ == '__main__':
    main()
