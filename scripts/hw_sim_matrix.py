#!/usr/bin/env python3
"""The controller over DDS against the simulated robot, on loopback (M12, D-067): scenarios with the outcome expected of each.

Usage: scripts/hw_sim_matrix.py OUT_DIR [--bin-dir build/release-sdk2/apps] [--only NAME,...] [--repeat 1]
Two processes per scenario (g1_dds_plant, g1_dds_control), in real time, one scenario after the other. Expected:
  nominal   the plant ends upright and never receives damping, the task is done, the supervisor stays nominal, and at most
            0.5 % of the control periods are skipped
  damped    the plant receives damping within the given time after the fault begins (falling afterwards is not a failure of
            the link: nobody claims that damping keeps a robot standing)
  refused   the controller never sends a command other than damping
"""
import argparse, csv, os, re, signal, subprocess, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
C = sum((['--set', s] for s in ('mpc.foothold_input_reference=true', 'mpc.track_com=true', 'ekf.sole_flat_noise=0.3', 'ekf.accel_noise=0.1')), [])
GAIT03 = sum((['--set', s] for s in ('gait.max_step=0.20', 'gait.t_swing=0.4', 'gait.t_double=0.25', 'mpc.iterations=2')), [])
SENSORS = sum((['--set', f'simulation.{s}'] for s in ('noise_q=0.001', 'noise_dq=0.02', 'noise_gyro=0.001', 'noise_accel=0.02', 'noise_orientation=0.002')), [])
# name, plant arguments, control arguments, expectation, [fault start s, longest time to damping s]
S = [('stand', [], [], 'nominal', None),
     ('stand_noise', SENSORS, [], 'nominal', None),
     ('walk_0.1', [], ['--vx', '0.1'], 'nominal', None),
     ('walk_0.1_noise', SENSORS, ['--vx', '0.1'], 'nominal', None),
     ('sideways_noise', SENSORS, ['--vy', '0.05'], 'nominal', None),
     ('turn_noise', SENSORS, ['--wz', '0.2'], 'nominal', None),
     ('walk_0.3_profile_C', SENSORS, ['--vx', '0.3'] + C + GAIT03, 'nominal', None),
     ('push_10Ns_standing', ['--push', '5', '0.1', '100', '0', '0'], [], 'nominal', None),
     ('silence_6ms', ['--silence', '6', '0.006'], ['--vx', '0.1'], 'nominal', None),
     ('silence_forever', ['--silence', '6', '99'], ['--vx', '0.1'], 'damped', (6.0, 0.016)),
     ('frozen_stream', ['--freeze', '6', '99'], ['--vx', '0.1'], 'damped', (6.0, 0.016)),
     ('corrupt_stream', ['--corrupt', '6', '99'], ['--vx', '0.1'], 'damped', (6.0, 0.016)),
     ('control_stops', [], ['--vx', '0.1', '--kill-at', '6'], 'damped', (6.0, 0.030)),
     ('control_stalls_30ms', [], ['--vx', '0.1', '--stall-at', '6', '30'], 'damped', (6.0, 0.045)),
     ('operator_interrupt', [], ['--vx', '0.1'], 'damped', (5.0, 3.0)),  # SIGINT about 8 s after the start
     ('torque_envelope_10pct', [], ['--torque-fraction', '0.1'], 'damped', (0.0, 0.1)),
     ('wrong_robot', ['--mode-machine', '1', '--wait', '8'], [], 'refused', None)]


def skipped_share(path, duration):
    """Share of the 2 ms control periods without a control tick while the simulated robot was running."""
    if not os.path.exists(path): return 1.0
    t = [float(r['t']) for r in csv.DictReader(open(path)) if 0.1 < float(r['t']) < duration - 0.5]
    return 1.0 - (len(t) - 1) / max(1, round((t[-1] - t[0]) / 0.002)) if len(t) > 1 else 1.0


def nominal_until_end(control_log, duration):
    m = re.search(r'supervisor left nominal operation at ([0-9.]+)', control_log)
    return m is None or float(m.group(1)) > duration - 0.1  # the plant ends first; what follows is the lost link


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--bin-dir', default=os.path.join(ROOT, 'build/release-sdk2/apps')); ap.add_argument('--only', default='')
    ap.add_argument('--repeat', type=int, default=1); ap.add_argument('--duration', type=float, default=15.0); ap.add_argument('--control', default='', help='extra arguments for g1_dds_control')
    ap.add_argument('--control-prefix', default='', help='e.g. "systemd-run --user --scope -q -p CPUWeight=10000"')
    ap.add_argument('--plant-prefix', default='', help='e.g. "taskset -c 1": the simulated robot has its own computer in reality')
    ap.add_argument('--deployment', default='', help='run a frozen configuration: the scenarios that override nothing')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    failed = 0
    for name, plant, control, expect, when in S:
        if a.only and name not in a.only.split(','): continue
        if a.deployment:
            if '--set' in control or '--torque-fraction' in control: continue
            control = control + ['--deployment', a.deployment]
        for k in range(a.repeat):
            base = os.path.join(a.out, f'{name}_{k}')
            with open(base + '.plant.txt', 'w') as fp, open(base + '.control.txt', 'w') as fc:
                p = subprocess.Popen(a.plant_prefix.split() + [f'{a.bin_dir}/g1_dds_plant', '--duration', str(a.duration)] + plant, stdout=fp, stderr=fp, cwd=ROOT)
                c = subprocess.Popen(a.control_prefix.split() + [f'{a.bin_dir}/g1_dds_control', '--duration', str(a.duration + 5), '--csv', base + '.csv'] + control + a.control.split(), stdout=fc, stderr=fc, cwd=ROOT)
                if name == 'operator_interrupt':
                    time.sleep(8)
                    c.send_signal(signal.SIGINT)
                p.wait(timeout=a.duration + 60); c.wait(timeout=60)
            tp, tc = open(base + '.plant.txt').read(), open(base + '.control.txt').read()
            released = '# released' in tp
            fell = re.search(r'FELL at ([0-9.]+)', tp); damp = re.search(r'damping received first at ([0-9.]+)', tp)
            x = re.search(r'final position x ([-0-9.]+)', tp); cert = re.search(r'commands certified (\d+), damped (\d+)(?: \| certifier disarmed at ([0-9.]+) s)? \((.*)\)', tc)
            bad = re.search(r'bad checksum (\d+)', tp)
            walked = float(x.group(1)) if x else 0.0
            vx = float(control[control.index('--vx') + 1]) if '--vx' in control else 0.0
            # nominal includes doing the task: at least half of the commanded distance after the first 4 s, supervisor never past Degraded
            skipped = skipped_share(base + '.csv', a.duration)
            if expect == 'nominal': ok = released and not fell and not damp and walked >= 0.5 * vx * (a.duration - 4.0) and nominal_until_end(tc, a.duration) and skipped <= 0.005
            elif expect == 'damped': ok = bool(damp) and 0.0 <= float(damp.group(1)) - when[0] <= when[1]
            else: ok = not released
            if bad and int(bad.group(1)): ok = False
            failed += not ok
            if expect == 'nominal': name_ = f'{name} ({100 * skipped:.2f} % of ticks skipped)'
            else: name_ = name
            print(f"{'ok  ' if ok else 'FAIL'} {name_:48s} expected {expect:8s} | {'released' if released else 'never released':14s} | x {x.group(1) if x else '-':>7s} m | "
                  f"{'fell at ' + fell.group(1) if fell else 'upright' if released else '-':14s} | damping {damp.group(1) + ' s' if damp else 'none':9s} | certifier: {cert.group(4) if cert else tc.strip().splitlines()[-1][:110]}", flush=True)
            time.sleep(0.5)
    print(f'{failed} scenario(s) not as expected')
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
