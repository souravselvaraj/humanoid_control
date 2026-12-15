#!/usr/bin/env python3
"""Multi-seed robustness experiments (PLAN M10; review finding 9, D-046).

Each axis perturbs the plant (or the sensors, the timing, the contacts, the solvers) with a parameter drawn per
seed; every seed also sets simulation.seed (the noise realization, the bias and per-link mass draws, the fault
times). Task: walk forward at 0.1 m/s for 12 s (--duration) with the MPC + weighted WBC (lockstep), supervisor on; ground truth
except where an axis says KF. Outcome per run:
  walk  - no fall, the gait still stepping at the end, x >= 0.5 x the nominal distance;
  stop  - no fall, but stopped (bounded recovery / supervisor hold);
  fall  - base height below 0.4 m.
Usage: scripts/robustness_seeds.py OUT_DIR [--seeds 50] [--seed-offset 0] [--jobs 12] [--axes a,b,...] [--duration S]
                                    [--estimator kf|ekf] [--bin PATH] [--extra "ARGS"]
--estimator replaces the estimator of the axes that use one (noise, sensor, combined; D-048); --seed-offset runs seeds
offset+1 .. offset+N (held-out seeds; the per-seed draws depend on the seed only); --bin runs a pinned binary.
"""
import argparse, concurrent.futures as cf, csv, math, os, random, re, subprocess, sys, zlib

import sweep_jobs

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, 'build/release/apps/g1_mpc_sim')
NOISE1 = dict(noise_q=0.001, noise_dq=0.02, noise_gyro=0.005, noise_accel=0.05, noise_orientation=0.002)

def axis_params(axis, rng):
    """-> (dict of simulation.* overrides, extra args, description of the draw)"""
    s, extra = {}, []
    if axis == 'mass':
        s['mass_scale'] = rng.uniform(0.9, 1.1); s['link_mass_noise'] = 0.1
    elif axis == 'com':
        s['torso_com_dx'] = rng.uniform(-0.02, 0.02); s['torso_com_dy'] = rng.uniform(-0.02, 0.02)
    elif axis == 'friction':
        s['friction'] = rng.uniform(0.4, 1.0)
    elif axis == 'torque':
        s['torque_scale'] = rng.uniform(0.8, 1.0)
    elif axis == 'noise':  # KF; twice the nominal noise, no biases (PLAN M10's sensor criterion)
        s.update({k: 2 * v for k, v in NOISE1.items()})
        extra += ['--estimator', 'kf']
    elif axis == 'sensor':  # KF; biases (drawn from the seed) and twice the nominal noise
        s.update({k: 2 * v for k, v in NOISE1.items()})
        s.update(bias_q=0.002, bias_gyro=0.005, bias_accel=0.05, bias_orientation=0.005)
        extra += ['--estimator', 'kf']
    elif axis == 'delay':
        s['command_delay'] = rng.uniform(0.002, 0.010); s['observation_delay'] = rng.uniform(0.0, 0.004)
    elif axis == 'contact':
        s['friction'] = rng.uniform(0.5, 1.0)
        extra += ['--random-touchdown-delay', '0.06']
    elif axis == 'solver':
        extra += ['--random-faults', '0.01', '0.01']
    elif axis == 'combined':  # KF; everything at moderate levels
        s.update(mass_scale=rng.uniform(0.95, 1.05), link_mass_noise=0.05, torso_com_dx=rng.uniform(-0.01, 0.01),
                 torso_com_dy=rng.uniform(-0.01, 0.01), friction=rng.uniform(0.5, 1.0), torque_scale=rng.uniform(0.9, 1.0),
                 command_delay=rng.uniform(0.002, 0.006), bias_q=0.001, bias_gyro=0.002, bias_accel=0.02, bias_orientation=0.002)
        s.update(NOISE1)
        extra += ['--estimator', 'kf', '--random-faults', '0.005', '0.005', '--random-touchdown-delay', '0.03']
    else:
        raise ValueError(axis)
    return s, extra

import queue
CPU_POOL = None  # queue of CPUs: each concurrent job runs pinned to one of them (--pin-cpus)


VX = '0.1'  # --vx (walking speed command)


def run(axis, seed, nominal_x, duration, estimator=None, binary=BIN, more=()):
    rng = random.Random(zlib.crc32(f'{axis}-{seed}'.encode()))  # deterministic (str hash() is salted per process)
    s, extra = axis_params(axis, rng)
    if estimator and '--estimator' in extra:
        extra[extra.index('--estimator') + 1] = estimator
    args = [binary, '--gait', 'walk', '--vx', VX, '--duration', str(duration), '--set', f'simulation.seed={seed}'] + extra + list(more)
    for k, v in s.items(): args += ['--set', f'simulation.{k}={v:.6g}']
    cpu = CPU_POOL.get() if CPU_POOL is not None else None
    try:
        out = subprocess.run((['taskset', '-c', str(cpu)] if cpu is not None else []) + args, cwd=ROOT, capture_output=True, text=True).stdout
    finally:
        if cpu is not None:
            CPU_POOL.put(cpu)
    fell = re.search(r'FALL detected at t = ([0-9.]+)', out)
    x = float(re.search(r'\| base \(([-0-9.]+),', out).group(1)) if re.search(r'\| base \(', out) else float('nan')
    stepping = 'planner mode stepping' in out
    safety = re.search(r'safety: mode (\w+) \(latched faults (0x[0-9a-f]+)', out)
    wbc = re.search(r'wbc: failures (\d+)', out)
    rej = re.search(r'rejected (\d+)', out)
    rec = re.search(r'recoveries (\d+)', out)
    tilt = re.search(r'pelvis tilt \(ground truth, before any fall\): max ([0-9.]+) rad, final ([0-9.]+) rad', out)
    lat = re.search(r'per tick median ([0-9.]+) ms, P99 ([0-9.]+), max ([0-9.]+)', out)
    ada = re.search(r'extra iterations (\d+) \(ticks triggered by the gate (\d+), by a contact transition (\d+)\), refused by the budget (\d+) \| rejection bursts \(>= 3 consecutive\) (\d+), longest (\d+) solves', out)
    outcome = 'fall' if fell else ('walk' if stepping and x >= 0.5 * nominal_x else 'stop')
    # D-053 metrics: torque saturation, non-foot contacts, tracking, contact events, policy arrivals and age (realtime).
    g = lambda pat, i=1: (re.search(pat, out).group(i) if re.search(pat, out) else '')
    extra_metrics = dict(
        tau_ratio=g(r'max \|tau\|/effort ([0-9.]+)'), non_foot=g(r'non-foot contact ticks (\d+)'), com_err=g(r'max CoM error ([0-9.]+)'),
        ori_err=g(r'max pelvis orientation error ([0-9.]+)'), steps=g(r'\| steps (\d+)'), contact_losses=g(r'contact losses (\d+)'),
        stale_ticks=g(r'policy: stale ticks (\d+)'), wbc_p99_us=g(r'wbc: failures \d+, fallback ticks \d+ \| latency median [0-9]+ us, P99 ([0-9]+)'),
        late=g(r'late \(activated on receipt, <= [0-9]+ ms late\) (\d+)'), expired=g(r'expired \(discarded\) (\d+)'),
        restored=g(r'certified candidates restored (\d+)'), deadline_misses=g(r'deadline misses (\d+)'),
        age_p99_ms=g(r'MPC policy arrival age median [0-9.]+ ms, P99 ([0-9.]+)'))
    return dict(axis=axis, seed=seed, outcome=outcome, t_fall=fell.group(1) if fell else '', x=f'{x:.3f}',
                safety=safety.group(1) if safety else '?', faults=safety.group(2) if safety else '',
                wbc_failures=wbc.group(1) if wbc else '', mpc_rejected=rej.group(1) if rej else '',
                recoveries=rec.group(1) if rec else '', max_tilt=tilt.group(1) if tilt else '', final_tilt=tilt.group(2) if tilt else '',
                mpc_median_ms=lat.group(1) if lat else '', mpc_p99_ms=lat.group(2) if lat else '', mpc_max_ms=lat.group(3) if lat else '',
                extra_iterations=ada.group(1) if ada else '', budget_refused=ada.group(4) if ada else '', reject_bursts=ada.group(5) if ada else '',
                longest_burst=ada.group(6) if ada else '', **extra_metrics,
                params=';'.join(f'{k}={v:.4g}' for k, v in s.items()) + (' ' + ' '.join(extra) if extra else ''))

def wilson(k, n, z=1.96):
    if n == 0: return (float('nan'),) * 2
    p = k / n; d = 1 + z * z / n; c = p + z * z / (2 * n); h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (c - h) / d, (c + h) / d

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--seeds', type=int, default=50); ap.add_argument('--jobs', type=int, default=12)
    ap.add_argument('--duration', type=float, default=12.0)
    ap.add_argument('--seed-offset', type=int, default=0)
    ap.add_argument('--estimator', default=None, choices=['kf', 'ekf'])
    ap.add_argument('--bin', default=BIN)
    ap.add_argument('--extra', default='')
    ap.add_argument('--axes', default='mass,com,friction,torque,noise,sensor,delay,contact,solver,combined')
    ap.add_argument('--pin-cpus', default='', help='CPUs for the concurrent jobs, one job per CPU at a time (e.g. 0,1,2,3,4,5)')
    ap.add_argument('--vx', default='0.1', help='walking speed command [m/s] (the nominal run uses the same command and --extra)')
    a = ap.parse_args()
    sweep_jobs.yield_to_desktop()
    a.jobs = sweep_jobs.limit(a.jobs)
    global VX
    VX = a.vx
    global CPU_POOL
    if a.pin_cpus:
        CPU_POOL = queue.Queue()
        for c in a.pin_cpus.split(','):
            CPU_POOL.put(int(c))
        a.jobs = min(a.jobs, CPU_POOL.qsize())
    os.makedirs(a.out, exist_ok=True)
    nominal = subprocess.run([a.bin, '--gait', 'walk', '--vx', a.vx, '--duration', str(a.duration)] + a.extra.split(), cwd=ROOT, capture_output=True,
                             text=True).stdout
    nominal_x = float(re.search(r'\| base \(([-0-9.]+),', nominal).group(1))
    axes = a.axes.split(',')
    jobs = [(ax, sd) for ax in axes for sd in range(a.seed_offset + 1, a.seed_offset + a.seeds + 1)]
    more = a.extra.split()
    rows = []
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        for r in ex.map(lambda j: run(j[0], j[1], nominal_x, a.duration, a.estimator, a.bin, more), jobs):
            rows.append(r)
            print(f"{r['axis']:9s} seed {r['seed']:3d}: {r['outcome']:4s} x {r['x']:>7s} {r['safety']:8s} tilt {r['max_tilt']:>5s} {r['params']}", flush=True)
    with open(os.path.join(a.out, 'runs.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print(f'\nnominal distance {nominal_x:.3f} m ({a.duration:g} s at {a.vx} m/s); outcome per axis ({a.seeds} seeds; Wilson 95 % interval of the walk rate):')
    for ax in axes:
        r = [x for x in rows if x['axis'] == ax]
        k = {o: sum(x['outcome'] == o for x in r) for o in ('walk', 'stop', 'fall')}
        lo, hi = wilson(k['walk'], len(r))
        nf_lo, nf_hi = wilson(k['walk'] + k['stop'], len(r))
        print(f"  {ax:9s} walk {k['walk']:3d}/{len(r)} ({100*k['walk']/len(r):5.1f} %, CI {100*lo:5.1f}-{100*hi:5.1f}) | stop {k['stop']:3d} | "
              f"fall {k['fall']:3d} | no fall {100*(k['walk']+k['stop'])/len(r):5.1f} % (CI {100*nf_lo:5.1f}-{100*nf_hi:5.1f})")
        p99 = sorted(float(x['mpc_p99_ms']) for x in r if x.get('mpc_p99_ms'))
        if p99:
            mx = max(float(x['mpc_max_ms']) for x in r if x.get('mpc_max_ms'))
            bursts = sum(int(x['reject_bursts']) for x in r if x.get('reject_bursts'))
            lb = max((int(x['longest_burst']) for x in r if x.get('longest_burst')), default=0)
            ex = sum(int(x['extra_iterations']) for x in r if x.get('extra_iterations'))
            rf = sum(int(x['budget_refused']) for x in r if x.get('budget_refused'))
            print(f"            MPC time per tick: P99 over runs median {p99[len(p99)//2]:.1f} ms, worst P99 {p99[-1]:.1f} ms, max {mx:.1f} ms | rejection "
                  f"bursts (>= 3) {bursts}, longest {lb} solves | adaptive extra iterations {ex}, refused by the budget {rf}")
        num = lambda k, f=float: [f(x[k]) for x in r if x.get(k) not in ('', None)]
        rj, nf, tr, ce, lt, ex, wf = num('mpc_rejected', int), num('non_foot', int), num('tau_ratio'), num('com_err'), num('late', int), num('expired', int), num('wbc_failures', int)
        print(f"            rejected plans {sum(rj)} (max per run {max(rj, default=0)}) | WBC failures {sum(wf)} | max |tau|/effort {max(tr, default=float('nan')):.2f} | "
              f"non-foot contact ticks {sum(nf)} | max CoM error {max(ce, default=float('nan')):.3f} m | late policies {sum(lt)}, expired {sum(ex)}")
        tl = sorted(float(x['max_tilt']) for x in r if x['max_tilt'] and x['outcome'] != 'fall')
        if tl:
            print(f"            max pelvis tilt (ground truth) of the runs without a fall: median {tl[len(tl)//2]:.3f}, max {tl[-1]:.3f} rad")

if __name__ == '__main__':
    main()
