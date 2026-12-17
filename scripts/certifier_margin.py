#!/usr/bin/env python3
"""How often would a deployment's command certifier stop normal operation? (M12, D-070)

Usage: scripts/certifier_margin.py OUT_DIR --deployment DIR [--walk 40] [--other 10] [--duration 60] [--jobs 6] [--report-only]
                                   [--sensors acceptance|rest|hardware|hardware_b] [--first-seed 1101] [--extra "ARGS"]
The certifier watches (g1_mpc_sim --certify) lockstep runs of the deployment's own configuration and tasks, with the sensor
errors of scripts/sensor_profiles.py (default: acceptance, twice the nominal noise and biases), seeds from 1101. It changes
nothing in them. Reports refusals and, per joint, the largest torque and the largest change between two commands as a share of
the joint's limit. Since D-071 also: falls, unfinished tasks (less than half of the way after the first 4 s, as N6 of
docs/DEPLOYMENT_ACCEPTANCE.md; stepping: fewer than 4 steps), the supervisor's mode, and the estimator's errors.
"""
import argparse, concurrent.futures as cf, json, os, re, shlex, subprocess, sys

sys.dont_write_bytecode = True
import sweep_jobs
import sensor_profiles

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TASKS = {'walk': ['--gait', 'walk', '--vx', '0.1'], 'sideways': ['--gait', 'walk', '--vy', '0.05'], 'turn': ['--gait', 'walk', '--wz', '0.2'], 'step': ['--gait', 'step'], 'stand': ['--gait', 'stand']}


def run(job, a):
    task, seed = job
    cmd = [a.bin, '--config', os.path.join(ROOT, 'humanoid_examples/humanoid_g1/config/simulation.conf'), '--wbc-config', f'{a.deployment}/wbc.conf', '--mpc-config', f'{a.deployment}/mpc.conf', '--estimator', 'ekf',
           '--duration', str(a.duration), '--certify', a.deployment, '--set', f'simulation.seed={seed}'] + TASKS[task] + sensor_profiles.args(a.sensors) + (['--set', f'robot.urdf={a.urdf}'] if a.urdf else []) + shlex.split(a.extra)
    t = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True).stdout
    m = re.search(r'certifier \(observer\): (\d+) commands, refused(.*)', t)
    peaks = {n: (float(x), float(y)) for n, x, y in re.findall(r' (\w+_joint)=([0-9.]+),([0-9.]+)', re.search(r'certifier peaks .*', t)[0])}
    num = lambda pat: (lambda x: float(x.group(1)) if x else None)(re.search(pat, t))
    end = re.search(r'\| base \(([-0-9.]+), ([-0-9.]+), ([-0-9.]+)\), yaw ([-0-9.]+)', t)
    est = dict(orientation_max=num(r'orientation max ([0-9.]+) rad'), velocity_rms=num(r'RMS ([0-9.]+) m/s'), drift_xy=num(r'drift max xy ([0-9.]+)'), drift_z=num(r'drift max xy [0-9.]+ m, z ([0-9.]+)'),
               gated=sum(map(int, re.search(r'gated feet (\d+) \+ (\d+)', t).groups())), max_nis=num(r'max NIS ([0-9.]+)'), accel_bias=[float(x) for x in re.search(r'accel estimate \(([^)]*)\)', t).group(1).split(',')])
    motors = {n: [float(x) for x in v.split(',')] for n, v in re.findall(r' (\w+)=([0-9.]+(?:,[0-9.]+){4})', (re.search(r'actuator use .*', t) or [''])[0])}  # peak torque, peak speed, share of the published limit, ticks above, longest run
    return dict(motors=motors, estimator=est, end=[float(x) for x in end.groups()] if end else None, tilt=num(r'before any fall\): max ([0-9.]+)'), escalated=num(r'escalated at ([-0-9.]+) s'), task=task, seed=seed, commands=int(m.group(1)), refused=m.group(2).strip(), peaks=peaks, fall='FALL detected' in t, mode=re.search(r'safety: mode (\w+)', t).group(1),
                walked=re.search(r'steps (\d+)', t).group(1))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--walk', type=int, default=40); ap.add_argument('--other', type=int, default=10)
    ap.add_argument('--first-seed', type=int, default=1101); ap.add_argument('--duration', type=float, default=60.0); ap.add_argument('--jobs', type=int, default=6); ap.add_argument('--bin', default=os.path.join(ROOT, 'build/release/apps/g1_mpc_sim')); ap.add_argument('--report-only', action='store_true')
    ap.add_argument('--sensors', default='acceptance', choices=sorted(sensor_profiles.PROFILES)); ap.add_argument('--extra', default=''); ap.add_argument('--tasks', default=','.join(TASKS)); ap.add_argument('--urdf', default='', help="the simulated robot's model, relative to the description directory (its torque limits clamp the simulated motors)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True); path = os.path.join(a.out, 'runs.json')
    if not a.report_only:
        sweep_jobs.yield_to_desktop()
        jobs = [(t, a.first_seed + s) for t in a.tasks.split(',') for s in range(a.walk if t == 'walk' else a.other)]
        with cf.ThreadPoolExecutor(sweep_jobs.limit(a.jobs)) as ex: rows = list(ex.map(lambda j: run(j, a), jobs))
        json.dump(rows, open(path, 'w'))
    rows = json.load(open(path))
    for t in TASKS:
        r = [x for x in rows if x['task'] == t]
        if not r: continue
        n = [x for x in r if not x['refused'].startswith('none')]
        print(f"{t:9s} {len(r)} runs, {sum(x['commands'] for x in r) * 0.002 / 60:.0f} min | stopped by the certifier in {len(n)} | falls {sum(x['fall'] for x in r)} | " + ' '.join(sorted({re.sub(r': \d+', '', y) for x in n for y in re.findall(r'\[[^]]*\]', x['refused'])})))
    if 'estimator' in rows[0]:
        goal = {'walk': (0, 0.1), 'sideways': (1, 0.05)}
        # a turn's final heading is known modulo 2 pi only: judged by its steps
        def unfinished(x):
            if x['fall']: return False
            if x['task'] in ('walk', 'sideways'): i, v = goal[x['task']]; return x['end'][i] < 0.5 * v * (a.duration - 4.0)
            return x['task'] in ('step', 'turn') and int(x['walked']) < 4
        for t in TASKS:
            r = [x for x in rows if x['task'] == t]
            if not r: continue
            q = lambda k, f=lambda v: v: sorted(f(x['estimator'][k]) for x in r)
            p = lambda v: f'{v[len(v) // 2]:.4f} / {v[-1]:.4f}'
            print(f"{t:9s} falls {sum(x['fall'] for x in r)}, unfinished {sum(unfinished(x) for x in r)}, supervisor not nominal at the end {sum(x['mode'] != 'nominal' for x in r)} of {len(r)} | estimator, median / largest over the runs: "
                  f"orientation max [rad] {p(q('orientation_max'))}, velocity RMS [m/s] {p(q('velocity_rms'))}, drift xy [m] {p(q('drift_xy'))}, z {p(q('drift_z'))}, feet gated {sum(q('gated'))}, NIS {p(q('max_nis'))}, |accel bias| [m/s^2] {p(q('accel_bias', lambda v: max(map(abs, v))))}")
    if rows[0].get('motors'):
        print('motors, largest over the runs: torque [N m], speed [rad/s], share of the published limit at that speed (ankle pairs: |pitch|/35 + |roll|/35), runs above it, ticks above it in all')
        for j in rows[0]['motors']:
            if j.startswith('right'): continue
            m = [x['motors'][k] for x in rows for k in {j, j.replace('left', 'right')}]
            print(f'  {j.replace("left_", ""):28s} {max(v[0] for v in m):7.2f} {max(v[1] for v in m):6.2f} {max(v[2] for v in m):6.3f}   {sum(v[3] > 0 for v in m):3d} of {len(m)}, {int(sum(v[3] for v in m))} ticks, longest {int(max(v[4] for v in m))}')
    print(f"{'joint':28s} largest torque/limit, change/limit; runs whose largest change exceeds 1.0, 1.5 times the limit")
    for j in rows[0]['peaks']:
        p = [x['peaks'][j] for x in rows]
        print(f'{j:28s} {max(q[0] for q in p):6.2f} {max(q[1] for q in p):6.2f}   {sum(q[1] > 1.0 for q in p):3d} {sum(q[1] > 1.5 for q in p):3d} of {len(p)}')


if __name__ == '__main__':
    main()
