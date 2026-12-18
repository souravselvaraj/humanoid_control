#!/usr/bin/env python3
"""Acceptance scenarios of a frozen deployment over DDS against the simulated robot, on loopback (M12, D-067).
The criteria are fixed in docs/DEPLOYMENT_ACCEPTANCE.md and only applied here.

Usage: scripts/hw_sim_matrix.py OUT_DIR --deployment DIR [--only NAME,...] [--repeat 3] [--groups short,load,extended]
                                [--control "extra arguments"] [--plant "extra arguments"] [--sensors PROFILE] [--report-only]
As the physical robot (D-071): --plant=--robot-stream --sensors hardware --control-prefix scripts/start_controller.sh
Two processes per scenario, in real time, one scenario after the other. Everything is judged from the ROBOT's logs where the
robot can know it (scripts/hw_timing_report.py). Exit code 1 if any scenario fails.
"""
import argparse, json, os, re, signal, subprocess, sys, time

sys.dont_write_bytecode = True
import numpy as np
from hw_timing_report import analyse, load
import sensor_profiles

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MISSING, GAP_MS, MPC_P99_MS, TASK_SHARE = 0.005, 10.0, 16.0, 0.5   # DEPLOYMENT_ACCEPTANCE: N3, N4, N8, N6
F = lambda kind, t0, dur, p=0: ['--fault', kind, str(t0), str(dur), str(p)]
W = ['--vx', '0.1']


class Scenario:
    def __init__(self, name, expect, control=(), plant=(), noise=False, at=None, within=None, duration=15.0, group='short', act=None, note='', load=None, control_duration=None, repeat=None):
        self.__dict__.update(locals()); del self.__dict__['self']


S = [Scenario('stand', 'nominal'),
     Scenario('stand_noise', 'nominal', noise=True),
     Scenario('step_noise', 'nominal', ['--step'], noise=True),
     Scenario('walk_noise', 'nominal', W, noise=True),
     Scenario('sideways_noise', 'nominal', ['--vy', '0.05'], noise=True),
     Scenario('turn_noise', 'nominal', ['--wz', '0.2'], noise=True),
     Scenario('start_and_stop_noise', 'nominal', W + ['--walk-at', '4', '--stop-at', '14'], noise=True, duration=20.0),
     Scenario('robot_clock_200ppm', 'nominal', W, ['--clock-ppm', '200'], noise=True),
     Scenario('push_5Ns_standing', 'nominal', [], ['--push', '6', '0.1', '50', '0', '0'], noise=True),
     # observations that arrive late, damaged, twice or not at all, within what the supervisor bridges (D-050)
     Scenario('gap_6ms', 'nominal', W, F('silence', 6, 0.006), noise=True),
     Scenario('delayed_6ms', 'nominal', W, F('delay', 6, 0.5, 6), noise=True),
     Scenario('every_10th_missing', 'nominal', W, F('drop', 6, 1.0, 10), noise=True),
     Scenario('every_10th_corrupt', 'nominal', W, F('corrupt', 6, 1.0, 10), noise=True),
     Scenario('every_one_twice', 'nominal', W, F('duplicate', 6, 2.0, 1), noise=True),
     Scenario('control_stalls_5ms', 'nominal', W + ['--stall-at', '6', '5'], noise=True),
     # beyond it: damping at the robot in time, and nothing but damping afterwards
     Scenario('silence', 'damped', W, F('silence', 6, 99), noise=True, at=6.0, within=0.016),
     Scenario('frozen_stream', 'damped', W, F('freeze', 6, 99), noise=True, at=6.0, within=0.016),
     Scenario('corrupt_stream', 'damped', W, F('corrupt', 6, 99, 1), noise=True, at=6.0, within=0.016),
     Scenario('delayed_14ms', 'damped', W, F('delay', 6, 99, 14), noise=True, at=6.0, within=0.016),
     Scenario('every_3rd_missing', 'escalated', W, F('drop', 6, 99, 3), noise=True, at=6.0, within=0.5),
     Scenario('sparse_stream', 'escalated', W, F('sparse', 6, 99, 4), noise=True, at=6.0, within=0.5, note='a third of the control ticks without a new state (D-073: 4 ms of 6; 5 ms gave two thirds)'),
     Scenario('control_stops', 'damped', W + ['--kill-at', '6'], noise=True, at=6.0, within=0.030),
     Scenario('control_stalls_30ms', 'damped', W + ['--stall-at', '6', '30'], noise=True, at=6.0, within=0.045),
     Scenario('command_nan', 'damped', W + ['--inject', 'nan', '6'], noise=True, at=6.0, within=0.016),
     Scenario('command_torque', 'damped', W + ['--inject', 'torque', '6'], noise=True, at=6.0, within=0.016),
     Scenario('command_gain', 'damped', W + ['--inject', 'gain', '6'], noise=True, at=6.0, within=0.016),
     Scenario('command_position', 'damped', W + ['--inject', 'position', '6'], noise=True, at=6.0, within=0.016),
     Scenario('motor_fault', 'damped', W, F('motor', 6, 99, 9), noise=True, at=6.0, within=0.016),
     Scenario('terminal_closed', 'damped', W, noise=True, act=('control', signal.SIGHUP, 8.0), within=0.050),
     Scenario('operator_interrupt', 'damped', W, noise=True, act=('control', signal.SIGINT, 8.0), within=0.050),
     Scenario('terminated', 'damped', W, noise=True, act=('control', signal.SIGTERM, 8.0), within=0.050),
     Scenario('normal_end', 'damped', W, noise=True, control_duration=8.0, at=8.0, within=0.050),
     Scenario('second_controller', 'damped', W, noise=True, act=('second', None, 8.0), within=1.0),
     Scenario('killed', 'documented', W, noise=True, act=('control', signal.SIGKILL, 8.0), note='a killed process cannot end with damping: the firmware decides'),
     # never starts
     Scenario('wrong_robot', 'refused', [], ['--mode-machine', '1', '--wait', '25']),
     Scenario('wrong_ankle_mode', 'refused', [], ['--mode-pr', '1', '--wait', '25']),
     Scenario('wrong_posture', 'refused', [], ['--set', 'standing.knee=0.8', '--set', 'standing.hip_pitch=-0.4', '--wait', '25']),
     Scenario('unusable_rate', 'refused', [], ['--publish-ms', '3', '--wait', '25'], note='333 states per s'),
     Scenario('starts_with_motor_fault', 'refused', [], F('motor', -99, 999, 9) + ['--wait', '25']),
     # beside other work (loads of scripts/hw_stall_study.py)
     Scenario('cpu_load', 'nominal', W, noise=True, duration=20.0, group='load', load='cpu8'),
     Scenario('memory_pressure', 'nominal', W, noise=True, duration=20.0, group='load', load='fill2000'),
     Scenario('starts_on_a_busy_laptop', 'refused', [], ['--wait', '25'], group='load', load='cpu16', note='12 s of load first'),
     Scenario('overload_during_the_run', 'safe', W, noise=True, duration=20.0, group='load', act=('load', 'cpu16', 10.0)),
     Scenario('allocation_churn', 'nominal', W, noise=True, duration=20.0, group='load', load='alloc6'),
     # long
     Scenario('stand_10min', 'nominal', noise=True, duration=600.0, group='extended', repeat=1),
     Scenario('walk_10min', 'nominal', W, ['--clock-ppm', '100'], noise=True, duration=600.0, group='extended', repeat=1)]


def run(s, rep, a):
    from hw_stall_study import Load, thermal, vm
    base = os.path.join(a.out, f'{s.name}_{rep}')
    noise = ['--set', f'simulation.seed={1001 + rep}'] + sensor_profiles.args(a.sensors) if s.noise else []
    plant = [f'{a.bin_dir}/g1_dds_plant', '--duration', str(s.duration), '--log', base] + list(s.plant) + noise + a.plant.split()
    control = a.control_prefix.split() + [f'{a.bin_dir}/g1_dds_control', '--deployment', a.deployment, '--duration', str(s.control_duration or s.duration + 5), '--log', base] + list(s.control) + a.control.split()
    extra = Load(s.load, False) if s.load else None
    if extra: time.sleep(12 if s.expect == 'refused' else 3)
    v0, act_ns = vm(), None
    with open(base + '.plant.txt', 'w') as fp, open(base + '.control.txt', 'w') as fc, open(base + '.second.txt', 'w') as f2:
        p = subprocess.Popen(plant, stdout=fp, stderr=fp, cwd=ROOT); c = subprocess.Popen(control, stdout=fc, stderr=fc, cwd=ROOT); second = None
        if s.act:
            who, sig, after = s.act
            time.sleep(after)
            act_ns = time.monotonic_ns()
            if who == 'control': c.send_signal(sig)
            elif who == 'load': extra = Load(sig, False)
            else: second = subprocess.Popen(control[:control.index('--log')] + ['--vx', '0.1'], stdout=f2, stderr=f2, cwd=ROOT)
        p.wait(timeout=s.duration + 90); c.wait(timeout=60)
        if second: second.wait(timeout=60)
    v1 = vm()
    if extra:
        extra.stop()
        if 'cpu16' in (s.load, (s.act or ('', ''))[1]): time.sleep(40)  # the next start looks at the CPU pressure of the last 10 s
    info = dict(act_ns=act_ns, control_exit=c.returncode, second_exit=second.returncode if second else None, seed=1001 + rep if s.noise else None, plant=plant, control=control,
                major_faults_system=v1['pgmajfault'] - v0['pgmajfault'], temp=thermal([3]).get('temp_x86_pkg_temp'))
    json.dump(info, open(base + '.run.json', 'w'), indent=1)


def judge(s, rep, a):
    """(passed, why not, one line of facts)"""
    base = os.path.join(a.out, f'{s.name}_{rep}')
    info = json.load(open(base + '.run.json')); pt, ct = open(base + '.plant.txt').read(), open(base + '.control.txt').read()
    bad, num = [], lambda pat, t=pt: (lambda m: float(m.group(1)) if m else None)(re.search(pat, t))
    released = '# released' in pt
    if s.expect == 'refused':
        if released: bad.append('the controller commanded a robot it must refuse')
        if info['control_exit'] != 1: bad.append(f"exit code {info['control_exit']} instead of 1")
        return not bad, bad, ct.strip().splitlines()[-1][:140]
    if not released: return False, ['never released: ' + (ct.strip().splitlines() or ['no output'])[-1][:120]], ''
    for what in ('with a bad checksum', 'not finite', "beyond the URDF's torque limits"):  # R1, in every scenario
        n = num(re.escape(what) + r' (\d+)')
        if n is None or n > 0: bad.append(f'commands {what}: {n}')
    com, pub = load(base + '.commands.csv'), load(base + '.published.csv')
    t0 = pub['planned_ns'][pub['t'] > 0][0] - 1_000_000  # the release, in host time
    damp = np.where(com['damping'] == 1)[0]
    first = None if not len(damp) else (com['receive_ns'][damp[0]] - t0) * 1e-9
    latched = not len(damp) or bool((com['damping'][damp[0]:] == 1).all())
    sup = num(r'supervisor left nominal operation at ([0-9.]+)', ct)
    fell = num(r'FELL at ([0-9.]+)')
    facts = f"damping {'none' if first is None else f'{first:.3f} s'}, {'upright' if fell is None else f'fell {fell:.2f} s'}"
    if s.expect == 'nominal':
        if fell is not None: bad.append('N1 fell')
        if len(damp): bad.append('N2 damping')
        r = analyse(base)
        json.dump(r, open(base + '.timing.json', 'w'), indent=1)
        if r['missing_commands'] > MISSING: bad.append(f"N3 missing commands {100 * r['missing_commands']:.2f} %")
        if r['command_interval_ms']['max'] > GAP_MS: bad.append(f"N4 command gap {r['command_interval_ms']['max']:.1f} ms")
        if sup is not None and sup < s.duration - 0.1: bad.append(f'N5 supervisor left nominal operation at {sup:.2f} s')
        moving = s.duration - 4.0 if '--walk-at' not in s.control else float(s.control[s.control.index('--stop-at') + 1]) - float(s.control[s.control.index('--walk-at') + 1]) - 2.0
        arg = lambda k: float(s.control[s.control.index(k) + 1]) if k in s.control else 0.0
        for k, pat in (('--vx', r'final position x ([-0-9.]+)'), ('--vy', r'final position x [-0-9.]+ y ([-0-9.]+)'), ('--wz', r'heading ([-0-9.]+)')):
            if arg(k) and num(pat) < TASK_SHARE * arg(k) * moving: bad.append(f'N6 task: {num(pat)} of {arg(k) * moving:.2f}')
        steps = num(r'steps (\d+)', ct)
        if '--step' in s.control and steps < 4: bad.append(f'N6 only {steps} steps')
        c = r['consistency']
        if not (r['counts_agree'] and c['controller_time_advances'] and c['state_never_from_the_future'] and c['commands_numbered_without_gap'] and c['catch_up_ticks'] == 0): bad.append(f'N7 consistency {c}')
        if abs(c['t_minus_host_last_tenth_ms'] - c['t_minus_host_first_tenth_ms']) > 1.0: bad.append('N7 clock drift')
        if r['mpc_ms']['request to publication']['p99'] > MPC_P99_MS: bad.append(f"N8 MPC P99 {r['mpc_ms']['request to publication']['p99']:.1f} ms")
        facts += (f" | {r['control_hz']:.2f} Hz, missing {100 * r['missing_commands']:.3f} %, gap max {r['command_interval_ms']['max']:.1f} ms, state to command P99 {r['stages_ms']['state sent to its command received']['p99']:.2f}, "
                  f"MPC P99 {r['mpc_ms']['request to publication']['p99']:.1f}, over 20 ms {r['mpc']['over_20_ms']}, rejected {r['mpc']['rejected']}, WBC failures {r['wbc_failures']}")
    elif s.expect in ('damped', 'escalated'):
        at = s.at if s.at is not None else (info['act_ns'] - t0) * 1e-9
        when = first if s.expect == 'damped' else min(x for x in (first, sup, 1e9) if x is not None)
        if when is None or when > 1e8: bad.append('D1 no reaction')
        elif not -0.003 <= when - at <= s.within: bad.append(f'D1 after {1e3 * (when - at):.1f} ms (allowed {1e3 * s.within:.0f})')
        else: facts += f', {1e3 * (when - at):.1f} ms after the event'
        if not latched: bad.append('D2 an active command after damping')
        if s.name == 'second_controller' and info['second_exit'] != 1: bad.append(f"D3 the second controller exited with {info['second_exit']}")
    elif s.expect == 'safe':  # whatever happens: no bad command (R1), and after a damping nothing else
        if not latched: bad.append('D2 an active command after damping')
    return not bad, bad, facts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--bin-dir', default=os.path.join(ROOT, 'build/release-sdk2/apps')); ap.add_argument('--only', default='')
    ap.add_argument('--groups', default='short'); ap.add_argument('--repeat', type=int, default=3); ap.add_argument('--control', default=''); ap.add_argument('--plant', default=''); ap.add_argument('--control-prefix', default='', help='the command line put before the controller, e.g. "taskset -c 0-13"')
    ap.add_argument('--report-only', action='store_true')
    ap.add_argument('--sensors', default='acceptance', choices=sorted(sensor_profiles.PROFILES), help='sensor errors of the scenarios with noise (scripts/sensor_profiles.py)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    chosen = [s for s in S if (s.name in a.only.split(',') if a.only else s.group in a.groups.split(','))]
    table, failed = [], 0
    for s in chosen:
        for k in range(s.repeat or a.repeat):
            if not a.report_only: run(s, k, a); time.sleep(0.5)
            ok, why, facts = judge(s, k, a)
            word = 'NOTE' if s.expect == 'documented' else 'PASS' if ok else 'FAIL'
            failed += word == 'FAIL'
            table.append(dict(scenario=s.name, repeat=k, expected=s.expect, result=word, why=why, facts=facts, note=s.note))
            print(f"{word} {s.name:22s} {k} {s.expect:10s} | {facts}{' | ' + '; '.join(why) if why and word == 'FAIL' else ''}{' | ' + s.note if s.note else ''}", flush=True)
    json.dump(table, open(os.path.join(a.out, 'acceptance.json'), 'w'), indent=1)
    print(f'{failed} of {len(table)} runs failed')
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
