#!/usr/bin/env python3
"""The commissioning sequence in lockstep simulation (g1_commissioning_sim, D-075): part C of docs/POSTURE_HANDOVER_ACCEPTANCE.md,
and the experiment where the controller can take over (how far the hoist is lowered at the handover).

Usage: scripts/commissioning_sim.py OUT --deployment DIR [--part sequence|share] [--seeds 20] [--jobs 4] [--bin build/release/apps/g1_commissioning_sim]
The plant: the elastic hoist (3 kN/m), passive joint damping 0.5 N m s/rad, the sensor profile `hardware` (D-071), the newer URDF
for laptop_v3 as in the acceptance. Lowering (m): 0.30 puts the feet on the floor; 3 cm more the legs carry about 28 % of the weight;
0.48 is slack.
"""
import argparse, json, os, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

sys.dont_write_bytecode = True
import sensor_profiles

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TESTS = 'left_knee_joint,left_ankle_pitch_joint,left_elbow_joint'


def plant_args(a, lowering):
    u = ['--set', 'robot.urdf=unitree_ros_42af079/g1_23dof_rev_1_0.urdf'] if a.deployment.rstrip('/').endswith('laptop_v3') else []
    return ['--set', 'simulation.rope=true', '--set', 'simulation.rope_k=3000', '--set', 'simulation.rope_above_com=0.4', '--set', 'simulation.joint_damping=0.5', '--set', 'simulation.joint_friction=0.3',
            '--set', 'simulation.rope_lowering=' + lowering] + u + sensor_profiles.args('hardware')


def one(a, name, seed, extra):
    base = os.path.join(a.out, f'{name}_{seed}')
    if not (a.report_only and os.path.exists(base + '.txt')):
        cmd = [a.bin, '--deployment', a.deployment, '--posture-config', a.config, '--seed', str(seed), '--log', base] + extra
        r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
        open(base + '.txt', 'w').write(' '.join(cmd) + '\n' + r.stdout + r.stderr)
    out = open(base + '.txt').read()
    m = re.search(r'^result: (\S+( \S+)?) \|(.*)$', out, re.M)
    return dict(name=name, seed=seed, result=m.group(1) if m else 'ERROR', line=(m.group(3) if m else out.strip().splitlines()[-1])[:400])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--part', default='sequence', choices=('sequence', 'share'))
    ap.add_argument('--config', default=os.path.join(ROOT, 'humanoid_examples/humanoid_g1/config/posture.conf')); ap.add_argument('--seeds', type=int, default=20)
    ap.add_argument('--first-seed', type=int, default=5101); ap.add_argument('--lowering', default='0.375'); ap.add_argument('--jobs', type=int, default=4); ap.add_argument('--report-only', action='store_true')
    ap.add_argument('--bin', default=os.path.join(ROOT, 'build/release/apps/g1_commissioning_sim'))
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True); jobs = []
    if a.part == 'sequence':  # limp 2 s, damping 5 s, 3 joints x 2 tests (about 28 s), posture held by about 47 s; lowered 49 to 54 s; GROUND 55 s; slack 65 to 70 s
        extra = ['--joint-tests', TESTS, '--ground-at', '55', '--duration', '85'] + plant_args(a, f'0 0 49 0 54 {a.lowering} 65 {a.lowering} 70 0.48')
        jobs = [('sequence', a.first_seed + k, extra) for k in range(a.seeds)]
    else:  # no joint tests: posture held by about 19 s; lowered 21 to 26 s to L; GROUND 27 s; slack 37 to 42 s
        for L in ('0.27', '0.30', '0.33', '0.36', '0.39', '0.42', '0.48'):
            extra = ['--ground-at', '27', '--duration', '55'] + plant_args(a, f'0 0 21 0 26 {L} 37 {L} 42 0.48')
            jobs += [(f'share_{L}', a.first_seed + k, extra) for k in range(a.seeds)]
    with ThreadPoolExecutor(a.jobs) as ex: rows = list(ex.map(lambda j: one(a, *j), jobs))
    json.dump(rows, open(os.path.join(a.out, f'{a.part}.json'), 'w'), indent=1)
    for name in dict.fromkeys(r['name'] for r in rows):
        g = [r for r in rows if r['name'] == name]
        counts = {k: sum(r['result'] == k for r in g) for k in sorted({r['result'] for r in g})}
        print(f'{name:12s} {counts}')
        for r in g[:3] + [r for r in g[3:] if r['result'] != 'STANDING']:
            print(f"   seed {r['seed']}: {r['result']} | {r['line']}")


if __name__ == '__main__':
    main()
