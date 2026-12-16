#!/usr/bin/env python3
"""What nominal operation asks of each joint over DDS, as the command certifier sees it, and the torque limits proposed from it.

Usage: scripts/hw_envelope.py OUT_DIR [--seeds 8] [--factor 1.5] [--report-only]
Tasks: standing, standing with 10 N s pushes, walking at 0.1 m/s, sideways at 0.05 m/s, turning at 0.2 rad/s; sensor noise
(twice nominal) and biases drawn per seed; shipped configuration. Limit of a joint = FACTOR x the largest predicted torque
of it or its mirror image in any run that ended as it should, rounded up to 1 N m, at least 0.2 x and at most the model's
effort limit. The factors are choices, not measurements.
"""
import argparse, csv, glob, math, os, re, subprocess

from outage_paired import SENSORS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
B = os.path.join(ROOT, 'build/release-sdk2/apps')
TASKS = {'stand': ([], []), 'push_forward': (['--push', '5', '0.1', '100', '0', '0'], []), 'push_left': (['--push', '5', '0.1', '0', '100', '0'], []),
         'walk': ([], ['--vx', '0.1']), 'sideways': ([], ['--vy', '0.05']), 'turn': ([], ['--wz', '0.2'])}

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('out'); ap.add_argument('--seeds', type=int, default=8); ap.add_argument('--factor', type=float, default=1.5); ap.add_argument('--report-only', action='store_true')
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
bad = 0
for name, (plant, control) in TASKS.items():
    for seed in range(1, a.seeds + 1):
        base = os.path.join(a.out, f'{name}_{seed}')
        if not a.report_only:
            noise = sum((['--set', f'simulation.{k}={v}'] for k, v in SENSORS.items()), ['--set', f'simulation.seed={800 + seed}'])
            with open(base + '.plant.txt', 'w') as fp, open(base + '.control.txt', 'w') as fc:
                p = subprocess.Popen([f'{B}/g1_dds_plant', '--duration', '15'] + plant + noise, stdout=fp, stderr=fp, cwd=ROOT)
                subprocess.run([f'{B}/g1_dds_control', '--duration', '20', '--envelope', base + '.csv'] + control, stdout=fc, stderr=fc, cwd=ROOT)
                p.wait()
        t = open(base + '.plant.txt').read()
        if 'upright' not in t or 'no damping received' not in t:
            bad += 1
            print(f'{name} seed {seed}: not a nominal run, left out: ' + re.search(r'plant result: ([^|]*)', t).group(1) if 'plant result' in t else f'{name} {seed}: no result')
            if os.path.exists(base + '.csv'): os.rename(base + '.csv', base + '.csv.excluded')
rows = {}
files = sorted(glob.glob(os.path.join(a.out, '*.csv')))
for f in files:
    for r in csv.DictReader(open(f)):
        for k, v in r.items():
            if k != 'joint': rows.setdefault(r['joint'], {})[k] = max(rows.get(r['joint'], {}).get(k, -1e9), float(v))
mirror = lambda j: j.replace('left', 'X').replace('right', 'left').replace('X', 'right')
print(f'{len(files)} nominal runs, {bad} left out\n{"joint":28s} {"limit":>6s} {"torque":>7s} {"step":>7s} {"tau_ff":>7s} {"dq*":>6s} {"kp":>5s} {"kd":>4s} {"beyond":>7s}  proposed')
for j, r in rows.items():
    limit = min(r['effort'], max(0.2 * r['effort'], math.ceil(a.factor * max(r['torque'], rows[mirror(j)]['torque']))))
    print(f"{j:28s} {r['effort']:6.0f} {r['torque']:7.1f} {r['torque_step']:7.1f} {r['feedforward']:7.1f} {r['target_velocity']:6.2f} {r['kp']:5.0f} {r['kd']:4.1f} {r['target_beyond_range']:7.3f}  {j} = {limit:g}")
