#!/usr/bin/env python3
"""Fallback profiles (D-075, item 4 of the owner's request of 2026-12-18): what the supervisor's joint hold does when the controller
fails, standing and walking, with and without a hoist slack 3 cm below the robot. EVALUATION, not acceptance: nothing here
changes a deployment; laptop_v3 stays as it is.

Usage: scripts/fallback_eval.py OUT --deployment DIR [--seeds 10] [--jobs 4] [--bin build/release/apps/g1_mpc_sim] [--report-only]
Lockstep g1_mpc_sim, the EKF, the sensor profile `hardware` (D-071); the controller reported failed at FAULT_AT (stand) or
FAULT_AT_WALK (walk); 5 s after it the run ends. Reported per profile: falls, the base's sag, the largest tilt, and the jump of
the largest torque ratio at the transition.
"""
import argparse, json, os, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

sys.dont_write_bytecode = True
import numpy as np
import sensor_profiles
from hw_timing_report import load

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROFILES = {  # kp_hold, kd_hold, hold_feedforward
    'hold300': (300, 5, False), 'hold300_ff': (300, 5, True), 'hold150_ff': (150, 4, True), 'hold80_ff': (80, 3, True), 'hold150': (150, 4, False), 'damping': (0, 3, False)}
TASKS = {'stand': (['--gait', 'stand'], 5.0), 'walk': (['--gait', 'walk', '--vx', '0.1'], 8.0)}
SUPPORT = {'none': [], 'hoist': ['--set', 'simulation.rope=true', '--set', 'simulation.rope_lowering=0 0.05']}


def one(a, prof, task, sup, seed):
    kp, kd, ff = PROFILES[prof]; args, at = TASKS[task]
    base = os.path.join(a.out, f'{prof}_{task}_{sup}_{seed}')
    if a.report_only and os.path.exists(base + '.txt'): return base
    cmd = [a.bin, '--config', os.path.join(ROOT, 'humanoid_examples/humanoid_g1/config/simulation.conf'), '--wbc-config', f'{a.deployment}/wbc.conf', '--mpc-config', f'{a.deployment}/mpc.conf',
           '--estimator', 'ekf', '--duration', str(at + 5.0), '--set', f'simulation.seed={seed}', '--inject-controller-failure', str(at), '--csv', base + '.csv',
           '--set', f'safety.kp_hold={kp}', '--set', f'safety.kd_hold={kd}', '--set', f'safety.hold_feedforward={"true" if ff else "false"}'] + args + SUPPORT[sup] + sensor_profiles.args('hardware')
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    open(base + '.txt', 'w').write(' '.join(cmd) + '\n' + r.stdout + r.stderr)
    return base


def summarize(base, at):
    out = open(base + '.txt').read()
    fell = 'FELL' in out.splitlines()[-1] if out.strip() else True
    mode = re.search(r'safety: mode (\w+)', out); esc = re.search(r'escalated at ([0-9.]+) s', out)
    tilt = re.search(r'pelvis tilt \(ground truth, before any fall\): max ([0-9.]+)', out)
    c = load(base + '.csv'); before = c['t'] < at
    z0 = np.median(c['com_z'][before & (c['t'] > at - 1.0)]) if before.any() else np.nan
    zend = c['com_z'][-1]
    win = (c['t'] >= at - 0.02) & (c['t'] <= at + 0.1)
    jump = np.abs(np.diff(c['tau_ratio'][win])).max() if win.sum() > 2 else np.nan
    return dict(fell=fell, mode=mode.group(1) if mode else '?', escalated=float(esc.group(1)) if esc else None, max_tilt=float(tilt.group(1)) if tilt else np.nan,
                sag=float(z0 - zend), ratio_jump=float(jump))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--seeds', type=int, default=10); ap.add_argument('--first-seed', type=int, default=4101)
    ap.add_argument('--jobs', type=int, default=4); ap.add_argument('--bin', default=os.path.join(ROOT, 'build/release/apps/g1_mpc_sim')); ap.add_argument('--report-only', action='store_true')
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    jobs = [(p, t, s, a.first_seed + k) for p in PROFILES for t in TASKS for s in SUPPORT for k in range(a.seeds)]
    with ThreadPoolExecutor(a.jobs) as ex: list(ex.map(lambda j: one(a, *j), jobs))
    rows = []
    for p, t, s, seed in jobs:
        r = summarize(os.path.join(a.out, f'{p}_{t}_{s}_{seed}'), TASKS[t][1]); r.update(profile=p, task=t, support=s, seed=seed); rows.append(r)
    json.dump(rows, open(os.path.join(a.out, 'fallback.json'), 'w'), indent=1)
    print(f"{'profile':12s} {'task':6s} {'support':7s} | falls | sag median / max [m] | largest tilt [rad] | torque-ratio jump at the switch, median / max | modes")
    for p in PROFILES:
        for t in TASKS:
            for s in SUPPORT:
                g = [r for r in rows if (r['profile'], r['task'], r['support']) == (p, t, s)]
                sag = np.array([r['sag'] for r in g]); jump = np.array([r['ratio_jump'] for r in g]); modes = sorted({r['mode'] for r in g})
                print(f"{p:12s} {t:6s} {s:7s} | {sum(r['fell'] for r in g):2d}/{len(g)} | {np.nanmedian(sag):.3f} / {np.nanmax(sag):.3f} | {np.nanmax([r['max_tilt'] for r in g]):.3f} | "
                      f"{np.nanmedian(jump):.3f} / {np.nanmax(jump):.3f} | {','.join(modes)}")


if __name__ == '__main__':
    main()
