#!/usr/bin/env python3
"""WBC torque continuity (D-054, owner item 10): weighted, strict hierarchical (one-shot) and refined hierarchical WBC,
each with and without the torque-continuity task, on the standalone WBC demonstrations (MuJoCo plant, ground truth).

Per run: fall, WBC failures / fallback / degraded ticks, max CoM tracking error, max pelvis orientation error, max
applied |tau|/effort, feed-forward torque rate (RMS, max, per-tick P50/P95/P99 of the largest joint), WBC latency
(median, P99), non-foot contact ticks.
Usage: scripts/wbc_continuity_matrix.py OUT [--jobs 6] [--demos single_leg,step,squat,shift_y] [--rate-weight 1e-4]
"""
import argparse, concurrent.futures as cf, os, re, subprocess

import sweep_jobs

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, 'build/release/apps/g1_sim')
CFG = os.path.join(ROOT, 'humanoid_examples/humanoid_g1/config')
DUR = dict(stand=5, squat=10, shift_x=10, shift_y=10, arms=10, single_leg=14, step=30)


def variants(rate_w_h, rate_w_w):
    # (name, wbc config, overrides). Options (D-054, all off by default): task.torque_rate (tau = previous certified tau),
    # task.wrench_rate (each contact wrench = its previous certified wrench), wbc.continuity (each level's regularization
    # of its free directions centred at the previous certified solution).
    return [
        ('weighted', 'wbc_weighted.conf', []),
        ('weighted+trate', 'wbc_weighted.conf', ['task.torque_rate.level=1', f'task.torque_rate.weight={rate_w_w}']),
        ('weighted+cont', 'wbc_weighted.conf', ['wbc.continuity=true']),
        ('hier', 'wbc.conf', []),
        ('hier+trate4', 'wbc.conf', ['task.torque_rate.level=4', 'task.torque_rate.weight=1e-2']),
        ('hier+cont', 'wbc.conf', ['wbc.continuity=true']),
        ('hier+wrate3', 'wbc.conf', ['task.wrench_rate.level=3', 'task.wrench_rate.weight=1e-2']),
        ('refined2', 'wbc.conf', ['wbc.refine_max_iter=2']),
        ('refined50', 'wbc.conf', ['wbc.refine_max_iter=50']),
        ('refined50+cont', 'wbc.conf', ['wbc.refine_max_iter=50', 'wbc.continuity=true']),
    ]


def run(name, cfg, sets, demo, binary):
    args = [binary, '--controller', 'wbc', '--demo', demo, '--wbc-config', os.path.join(CFG, cfg), '--duration', str(DUR[demo])]
    for s in sets:
        args += ['--set', s]
    out = subprocess.run(args, cwd=ROOT, capture_output=True, text=True).stdout
    g = lambda pat, i=1: (re.search(pat, out).group(i) if re.search(pat, out) else '')
    return dict(variant=name, demo=demo, fall=g(r'FALL detected at t = ([0-9.]+)') or '-',
                failures=g(r'failures (\d+)'), fallback=g(r'fallback ticks (\d+)'), degraded=g(r'degraded (\d+) ticks'),
                com=g(r'max CoM tracking error ([0-9.]+)'), tau=g(r'max applied \|tau\|/effort ([0-9.]+)'),
                lat50=g(r'latency median ([0-9]+) us'), lat99=g(r'latency median [0-9]+ us, P95 [0-9]+, P99 ([0-9]+)'),
                rms=g(r'max [0-9]+ N m/s, RMS ([0-9]+) N m/s'), rmax=g(r'torque rate \(feed-forward, t > 0.5 s\): max ([0-9]+)'),
                p50=g(r'P50 ([0-9]+), P95'), p95=g(r'P95 ([0-9]+), P99 ([0-9]+) N m/s'), p99=g(r'P95 [0-9]+, P99 ([0-9]+) N m/s'),
                nonfoot=g(r'non-foot contacts \(contact-ticks per body pair\):(.*)') or '0')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--demos', default='single_leg,step,squat,shift_y')
    ap.add_argument('--rate-weight', type=float, default=1.0, help='continuity weight at its own (lowest) level')
    ap.add_argument('--rate-weight-weighted', type=float, default=1e-2, help='continuity weight inside the weighted WBC')
    ap.add_argument('--bin', default=BIN)
    ap.add_argument('--only', default='', help='comma-separated variant names to run (default: all)')
    a = ap.parse_args()
    sweep_jobs.yield_to_desktop()
    a.jobs = sweep_jobs.limit(a.jobs)
    os.makedirs(a.out, exist_ok=True)
    only = set(a.only.split(',')) if a.only else None
    jobs = [(v, d) for d in a.demos.split(',') for v in variants(a.rate_weight, a.rate_weight_weighted) if only is None or v[0] in only]
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(lambda j: run(j[0][0], j[0][1], j[0][2], j[1], a.bin), jobs))
    hdr = f"{'demo':10s} {'variant':15s} {'fall':>6s} {'fail':>4s} {'deg':>5s} {'CoM mm':>7s} {'tau':>5s} | rate RMS  max   P50   P95   P99 N m/s | lat P50 P99 us | non-foot"
    lines = [hdr]
    for r in rows:
        com = f"{1e3 * float(r['com']):7.1f}" if r['com'] else '      ?'
        lines.append(f"{r['demo']:10s} {r['variant']:15s} {r['fall']:>6s} {r['failures']:>4s} {r['degraded']:>5s} {com} {r['tau']:>5s} | "
                     f"{r['rms']:>8s} {r['rmax']:>5s} {r['p50']:>5s} {r['p95']:>5s} {r['p99']:>5s} | {r['lat50']:>7s} {r['lat99']:>4s} | {r['nonfoot'].strip() or 0}")
    open(os.path.join(a.out, 'summary.txt'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
