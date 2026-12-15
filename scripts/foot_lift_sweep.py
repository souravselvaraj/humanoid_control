#!/usr/bin/env python3
"""Foot lifts against the joint-limit reaction of the safety supervisor (D-051). An upward force on the right ankle for
0.15 s drives its joints beyond their range; standing (onsets 2.0, 2.5, 3.0 s) and walking at 0.1 m/s (onsets 4.0-6.2 s
every 0.2 s: one gait cycle of the right foot). Ground truth state (the estimator is not the subject), lockstep.
Configurations: 'recovery' (D-051 on, the simulation configuration), 'previous' (the pre-D-051 supervisor: a joint
beyond the margin is a hold fault, Damping from single support), 'none' (--no-safety). Optionally a second binary for
'none_prev_wbc' (the WBC before its braking bound). Per run: fall, supervisor mode and faults, joint-limit statistics.
Usage: scripts/foot_lift_sweep.py OUT_DIR [--bin PATH] [--prev-bin PATH] [--forces 150,180,220,250] [--jobs 12]
"""
import argparse, concurrent.futures as cf, csv, os, re, subprocess

import sweep_jobs

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

CFGS = {  # configuration -> extra arguments (the WBC recovery task is off by default)
    'recovery': [],                                                        # D-051 supervisor recovery
    'recovery_task': ['--set', 'task.joint_recovery.weight=500'],          # ... plus the contact-aware WBC recovery task
    'recovery_task50': ['--set', 'task.joint_recovery.weight=50'],
    'previous': ['--set', 'safety.joint_limit_recovery=false'],            # pre-D-051 supervisor
    'none': ['--no-safety'],                                               # no supervisor
    'recovery_nolimits': ['--set', 'simulation.joint_limits=false'],       # plant without range limits
    'none_nolimits': ['--no-safety', '--set', 'simulation.joint_limits=false'],
}

def run(binary, cfg, force, gait, onset):
    args = [binary, '--duration', '9' if gait == 'walk' else '7', '--lift-foot', '1', f'{onset:.2f}', '0.15', str(force)]
    args += ['--gait', 'walk', '--vx', '0.1'] if gait == 'walk' else ['--gait', 'stand']
    args += CFGS[cfg]
    out = subprocess.run(args, cwd=ROOT, capture_output=True, text=True).stdout
    fell = re.search(r'FALL detected at t = ([0-9.]+)', out)
    m = re.search(r'safety: mode (\w+) \(latched faults (0x[0-9a-f]+), escalated at ([-0-9.]+) s\)', out)
    jl = re.search(r'deepest violation ([0-9.]+) rad \((\S+) at', out)
    jr = re.search(r'joint-limit recovery \(D-051, \w+\): episodes (\d+), ticks (\d+), longest ([0-9.]+) s', out)
    ep = re.search(r'joint-limit episodes \(D-051\): (\d+), longest ([0-9.]+) s .*?torque max ([0-9.]+) N m, impulse ([0-9.]+) N m s \| motor feed-forward torque inward on violated joints, impulse ([0-9.]+) N m s \| plant share of the inward impulse ([0-9]+) %', out)
    st = re.search(r'planner mode (\w+)', out)
    return dict(cfg=cfg, force=force, gait=gait, onset=f'{onset:.2f}', fell=int(bool(fell)), t_fall=fell.group(1) if fell else '',
                mode=m.group(1) if m else 'off', faults=m.group(2) if m else '', escalated=m.group(3) if m else '',
                depth=jl.group(1) if jl else '', joint=jl.group(2) if jl else '', recoveries=jr.group(1) if jr else '',
                longest=jr.group(3) if jr else '', planner=st.group(1) if st else '',
                episode_s=ep.group(2) if ep else '', limit_torque_max=ep.group(3) if ep else '', limit_impulse=ep.group(4) if ep else '',
                motor_impulse=ep.group(5) if ep else '', plant_share=ep.group(6) if ep else '')

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--bin', default=os.path.join(ROOT, 'build/release/apps/g1_mpc_sim'))
    ap.add_argument('--prev-bin', default=''); ap.add_argument('--forces', default='150,180,220,250'); ap.add_argument('--jobs', type=int, default=12)
    ap.add_argument('--cfgs', default='recovery,recovery_task,recovery_task50,previous,none,recovery_nolimits,none_nolimits')
    a = ap.parse_args()
    sweep_jobs.yield_to_desktop()
    a.jobs = sweep_jobs.limit(a.jobs)
    os.makedirs(a.out, exist_ok=True)
    forces = [int(f) for f in a.forces.split(',')]
    onsets = [('stand', t) for t in (2.0, 2.5, 3.0)] + [('walk', 4.0 + 0.2 * k) for k in range(12)]
    cfgs = [(c, a.bin) for c in a.cfgs.split(',')]
    jobs = [(b, c, f, g, t) for (c, b) in cfgs for f in forces for (g, t) in onsets]
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(lambda j: run(*j), jobs))
    with open(os.path.join(a.out, 'runs.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print('falls per configuration (standing: 3 onsets; walking: 12 onsets over one cycle of the right foot); per onset F = fall, s = stands/walks')
    for g in ('stand', 'walk'):
        for f in forces:
            line = f'{g:5s} {f:3d} N |'
            for c, _ in cfgs:
                r = [x for x in rows if x['cfg'] == c and x['force'] == f and x['gait'] == g]
                line += f" {c}: {sum(x['fell'] for x in r):2d}/{len(r):2d} {''.join('F' if x['fell'] else 's' for x in r)} |"
            print(line)
    print('plant range-limit reaction (median over runs with an episode): longest episode [s], limit torque max [N m], plant share of the inward impulse [%]')
    import statistics as stt
    for c, _ in cfgs:
        r = [x for x in rows if x['cfg'] == c and x['episode_s'] and float(x['episode_s']) > 0]
        if r:
            print(f"  {c:18s} episodes {len(r):3d} | longest median {stt.median(float(x['episode_s']) for x in r):.3f} | limit torque median "
                  f"{stt.median(float(x['limit_torque_max']) for x in r):.1f} | plant share median {stt.median(float(x['plant_share']) for x in r):.0f} %")

if __name__ == '__main__':
    main()
