#!/usr/bin/env python3
"""How often would a deployment's command certifier stop normal operation? (M12, D-070)

Usage: scripts/certifier_margin.py OUT_DIR --deployment DIR [--walk 40] [--other 10] [--duration 60] [--jobs 6] [--report-only]
The certifier watches (g1_mpc_sim --certify) lockstep runs of the deployment's own configuration and tasks, with the sensor
axis (twice the nominal noise, biases), seeds from 1101. It changes nothing in them. Reports refusals and, per joint, the
largest torque and the largest change between two commands as a share of the joint's limit.
"""
import argparse, concurrent.futures as cf, json, os, re, subprocess, sys

sys.dont_write_bytecode = True
import sweep_jobs
from outage_paired import SENSORS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TASKS = {'walk': ['--gait', 'walk', '--vx', '0.1'], 'sideways': ['--gait', 'walk', '--vy', '0.05'], 'turn': ['--gait', 'walk', '--wz', '0.2'], 'step': ['--gait', 'step'], 'stand': ['--gait', 'stand']}


def run(job, a):
    task, seed = job
    cmd = [a.bin, '--config', os.path.join(ROOT, 'humanoid_examples/humanoid_g1/config/simulation.conf'), '--wbc-config', f'{a.deployment}/wbc.conf', '--mpc-config', f'{a.deployment}/mpc.conf', '--estimator', 'ekf',
           '--duration', str(a.duration), '--certify', a.deployment, '--set', f'simulation.seed={seed}'] + TASKS[task] + sum((['--set', f'simulation.{k}={v}'] for k, v in SENSORS.items()), [])
    t = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True).stdout
    m = re.search(r'certifier \(observer\): (\d+) commands, refused(.*)', t)
    peaks = {n: (float(x), float(y)) for n, x, y in re.findall(r' (\w+_joint)=([0-9.]+),([0-9.]+)', t)}
    return dict(task=task, seed=seed, commands=int(m.group(1)), refused=m.group(2).strip(), peaks=peaks, fall='FALL detected' in t, mode=re.search(r'safety: mode (\w+)', t).group(1),
                walked=re.search(r'steps (\d+)', t).group(1))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--walk', type=int, default=40); ap.add_argument('--other', type=int, default=10)
    ap.add_argument('--first-seed', type=int, default=1101); ap.add_argument('--duration', type=float, default=60.0); ap.add_argument('--jobs', type=int, default=6); ap.add_argument('--bin', default=os.path.join(ROOT, 'build/release/apps/g1_mpc_sim')); ap.add_argument('--report-only', action='store_true')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True); path = os.path.join(a.out, 'runs.json')
    if not a.report_only:
        sweep_jobs.yield_to_desktop()
        jobs = [(t, a.first_seed + s) for t in TASKS for s in range(a.walk if t == 'walk' else a.other)]
        with cf.ThreadPoolExecutor(sweep_jobs.limit(a.jobs)) as ex: rows = list(ex.map(lambda j: run(j, a), jobs))
        json.dump(rows, open(path, 'w'))
    rows = json.load(open(path))
    for t in TASKS:
        r = [x for x in rows if x['task'] == t]
        n = [x for x in r if not x['refused'].startswith('none')]
        print(f"{t:9s} {len(r)} runs, {sum(x['commands'] for x in r) * 0.002 / 60:.0f} min | stopped by the certifier in {len(n)} | falls {sum(x['fall'] for x in r)} | " + ' '.join(sorted({re.sub(r': \d+', '', y) for x in n for y in re.findall(r'\[[^]]*\]', x['refused'])})))
    print(f"{'joint':28s} largest torque/limit, change/limit; runs whose largest change exceeds 1.0, 1.5 times the limit")
    for j in rows[0]['peaks']:
        p = [x['peaks'][j] for x in rows]
        print(f'{j:28s} {max(q[0] for q in p):6.2f} {max(q[1] for q in p):6.2f}   {sum(q[1] > 1.0 for q in p):3d} {sum(q[1] > 1.5 for q in p):3d} of {len(p)}')


if __name__ == '__main__':
    main()
