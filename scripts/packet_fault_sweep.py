#!/usr/bin/env python3
"""Sensor-stream faults over a whole gait cycle and while standing (D-050). Each fault variant is started at every
0.1 s of one walking cycle (2.2 s from 4.2 s: left swing, double support, right swing, double support) and at five
times while standing; MPC + weighted WBC on the EKF, supervisor with bridging on (mpc.conf [safety]). Per run: fall,
supervisor mode, latched faults, escalation latency after the onset, bridged ticks, longest bridged gap, max tilt.
Usage: scripts/packet_fault_sweep.py OUT_DIR [--bin PATH] [--jobs 12]
"""
import argparse, concurrent.futures as cf, csv, os, re, subprocess

import sweep_jobs

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VARIANTS = [  # name, kind, duration [s], extra args, expectation
    ('corrupt_1', 'corrupt', 0.002, [], 'bridge'),
    ('corrupt_4', 'corrupt', 0.008, [], 'bridge'),
    ('corrupt_6', 'corrupt', 0.012, [], 'escalate'),
    ('drop_4', 'drop', 0.008, [], 'bridge'),
    ('outage_50ms', 'outage', 0.05, [], 'escalate'),
    ('delay_6ms', 'delay', 0.5, ['--packet-delay', '0.006'], 'bridge'),
    ('delay_12ms', 'delay', 0.5, ['--packet-delay', '0.012'], 'escalate'),
    ('reorder_20ms', 'reorder', 0.02, [], 'bridge'),
    ('intermittent_10', 'intermittent', 1.0, ['--packet-period', '10'], 'bridge'),
    ('intermittent_3', 'intermittent', 1.0, ['--packet-period', '3'], 'escalate'),
]

def run(binary, gait, onset, v):
    name, kind, dur, extra, expect = v
    args = [binary, '--estimator', 'ekf', '--duration', '8', '--packet-fault', kind, f'{onset:.3f}', str(dur)] + extra
    args += ['--gait', 'walk', '--vx', '0.1'] if gait == 'walk' else ['--gait', 'stand']
    out = subprocess.run(args, cwd=ROOT, capture_output=True, text=True).stdout
    fell = re.search(r'FALL detected at t = ([0-9.]+)', out)
    m = re.search(r'safety: mode (\w+) \(latched faults (0x[0-9a-f]+), escalated at ([-0-9.]+) s\)', out)
    b = re.search(r'bridged ticks (\d+), longest bridged gap ([0-9.]+) ms', out)
    tilt = re.search(r'pelvis tilt \(ground truth, before any fall\): max ([0-9.]+)', out)
    esc = float(m.group(3)) if m else -1.0
    mode = m.group(1) if m else '?'
    # escalated: the supervisor left the recoverable modes (a fall after Damping is counted with it); fall: a fall WITHOUT
    # an escalation (the bridged controller failed); bridged: neither.
    outcome = 'escalated' if mode in ('fallback', 'damping') else ('fall' if fell else 'bridged')
    return dict(variant=name, gait=gait, onset=f'{onset:.2f}', expect=expect, outcome=outcome, fell=int(bool(fell)), mode=mode, latched=m.group(2) if m else '',
                latency_ms=f'{1e3 * (esc - onset):.1f}' if esc >= 0 else '', bridged=b.group(1) if b else '', max_gap_ms=b.group(2) if b else '',
                max_tilt=tilt.group(1) if tilt else '', t_fall=fell.group(1) if fell else '')

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--bin', default=os.path.join(ROOT, 'build/release/apps/g1_mpc_sim')); ap.add_argument('--jobs', type=int, default=12)
    a = ap.parse_args()
    sweep_jobs.yield_to_desktop()
    a.jobs = sweep_jobs.limit(a.jobs)
    os.makedirs(a.out, exist_ok=True)
    jobs = [(g, o, v) for v in VARIANTS for (g, o) in [('walk', 4.2 + 0.1 * k) for k in range(22)] + [('stand', 2.0 + 0.25 * k) for k in range(5)]]
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(lambda j: run(a.bin, *j), jobs))
    with open(os.path.join(a.out, 'runs.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print('variant          gait  expect    | bridged | escalated (fallback/damping; falls after) | unescalated falls | escalation latency [ms] | max bridged gap [ms] | max tilt (bridged)')
    for v in VARIANTS:
        for g in ('walk', 'stand'):
            r = [x for x in rows if x['variant'] == v[0] and x['gait'] == g]
            n = {o: sum(x['outcome'] == o for x in r) for o in ('bridged', 'escalated', 'fall')}
            fb = sum(x['mode'] == 'fallback' for x in r); dp = sum(x['mode'] == 'damping' for x in r)
            fe = sum(x['outcome'] == 'escalated' and x['fell'] == 1 for x in r)
            lat = [float(x['latency_ms']) for x in r if x['latency_ms']]
            gap = [float(x['max_gap_ms']) for x in r if x['max_gap_ms']]
            tl = [float(x['max_tilt']) for x in r if x['max_tilt'] and x['outcome'] == 'bridged']
            print(f"{v[0]:16s} {g:5s} {v[4]:9s} | {n['bridged']:2d}/{len(r):2d} | {n['escalated']:2d} ({fb}/{dp}; {fe}) | {n['fall']:2d} | "
                  f"{(f'{min(lat):.0f}-{max(lat):.0f}' if lat else '-'):>9s} | {(f'{max(gap):.1f}' if gap else '-'):>5s} | {(f'{max(tl):.3f}' if tl else '-')}")

if __name__ == '__main__':
    main()
