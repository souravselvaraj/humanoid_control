#!/usr/bin/env python3
"""The controller's launch gate (g1_dds_control --rehearsal / --hardware, D-074) against the simulated robot on loopback. ROBOT BUILD.
Criteria fixed before the runs: docs/ROBOT_BUILD.md, "Acceptance of the gates".

Usage: scripts/robot_gate_test.py OUT_DIR --deployment DIR [--repeat 3] [--bin-dir build/robot] [--only NAME,...]
Every run goes through the checklist's start command (scripts/start_controller.sh) in a pseudo-terminal; the code and the
deployment's id are typed as an operator would. Judged from the simulated robot's witness log (every command it received),
never from what the program says about itself. --hardware itself is only ever given an interface that does not exist, or lo.
"""
import argparse, json, os, pty, re, select, signal, subprocess, sys, time

sys.dont_write_bytecode = True
import numpy as np
from hw_timing_report import load

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLANT_S, RUN_S = 34.0, 12.0


class S:
    def __init__(self, name, expect, plant=(), confirm='right', act=None, task=(), dry=False, ours_until_ms=None, note=''):
        self.__dict__.update(locals()); del self.__dict__['self']


SC = [S('stand', 0), S('walk', 0, task=('--vx', '0.1', '--walk-at', '2')), S('dry_run', 0, dry=True),
      S('controller_active', 1, ['--motion-mode', 'ai']), S('no_motion_switcher', 1, ['--motion-mode', '-']),
      S('competing_publisher', 1, ['--own-controller', '0', '999']), S('hanging_in_the_support', 1, ['--hang'], note='no standing posture: the controller cannot start'),
      S('wrong_id', 1, confirm='wrong_id', act=('ctrl_c', 3.0)), S('ctrl_c_at_ready', 1, confirm='none', act=('ctrl_c', 1.0)),
      S('publisher_appears', 3, ['--own-controller', '14', '999'], ours_until_ms=200, note='known: about 1 s of damping beside the other writer, then the end')]

# Refused before anything joins DDS; the build's own gate options (no plant needed, but one runs to witness that nothing arrives).
# (name, arguments, a terminal?, the reason it must give)
SUP = ['--supported-start', '--posture-config', os.path.join(ROOT, 'humanoid_examples/humanoid_g1/config/posture.conf')]
REFUSALS = [('no_such_interface', ['--hardware', '--interface', 'nonexistent0'] + SUP, True, 'no such interface'),
            ('loopback_is_not_the_robot', ['--hardware', '--interface', 'lo'] + SUP, True, "not the robot's network"),
            ('hardware_without_interface', ['--hardware'] + SUP, True, 'needs --interface'),
            ('robot_domain_given', ['--hardware', '--interface', 'nonexistent0', '--domain', '0'] + SUP, True, 'no --domain'),
            ('hardware_without_supported_start', ['--hardware', '--interface', 'nonexistent0'], True, 'needs --supported-start'),
            ('fault_injection', ['--rehearsal', '--inject', 'nan', '5'], True, 'fault injection'),
            ('mpc_cores', ['--rehearsal', '--mpc-cpus', '0-5'], True, '--mpc-cpus'),
            ('too_long', ['--rehearsal', '--duration', '121'], True, '--duration must be'),
            ('rehearsal_on_domain_0', ['--rehearsal', '--domain', '0'], True, "domain 0 is the robot's"),
            ('not_a_terminal', ['--rehearsal'], False, 'not one')]


def run(s, k, a):
    base = os.path.abspath(os.path.join(a.out, f'{s.name}_{k}'))
    extra = list(s.plant)
    if '--motion-mode' not in extra: extra += ['--motion-mode', 'released']
    elif extra[extra.index('--motion-mode') + 1] == '-': i = extra.index('--motion-mode'); del extra[i:i + 2]
    plant = [f'{a.bin_dir}/apps/g1_dds_plant', '--robot-stream', '--duration', str(PLANT_S), '--log', base, '--witness', base] + extra
    p = subprocess.Popen(plant, stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
    time.sleep(0.5)
    cmd = ['scripts/start_controller.sh', f'{a.bin_dir}/apps/g1_dds_control', '--rehearsal', '--deployment', a.deployment, '--duration', str(RUN_S), '--log', base] + list(s.task) + (['--dry-run'] if s.dry else [])
    info = dict(plant=plant, cmd=cmd)
    pid, fd = pty.fork()
    if pid == 0:
        os.chdir(ROOT); os.execvp(cmd[0], cmd)
    out, ready_at, acted, t_end = '', None, False, time.monotonic() + 90
    while time.monotonic() < t_end:
        r, _, _ = select.select([fd], [], [], 0.05)
        if r:
            try: chunk = os.read(fd, 4096).decode(errors='replace')
            except OSError: break
            if not chunk: break
            out += chunk
            m = re.search(r'Type (\d{4}) and Enter, then the deployment\'s id \(first 8 characters: (\w{8})\)', out)
            if m and ready_at is None:
                ready_at = time.monotonic()
                if s.confirm != 'none':
                    os.write(fd, (m.group(1) + '\r').encode()); time.sleep(0.2)
                    os.write(fd, ((m.group(2) if s.confirm == 'right' else '00000000') + '\r').encode())
                info['typed'] = time.monotonic_ns()  # after the last line: nothing of ours may arrive before it
        if s.act and ready_at is not None and not acted and time.monotonic() >= ready_at + s.act[1]:
            acted = True; info['act_ns'] = time.monotonic_ns(); os.write(fd, b'\x03')
        done, status = os.waitpid(pid, os.WNOHANG)
        if done:
            info['exit'] = os.waitstatus_to_exitcode(status); break
    else:
        os.kill(pid, signal.SIGKILL); os.waitpid(pid, 0); info['exit'] = 'timeout'
    if 'exit' not in info:
        _, status = os.waitpid(pid, 0); info['exit'] = os.waitstatus_to_exitcode(status)
    try:
        while True:
            chunk = os.read(fd, 4096)
            if not chunk: break
            out += chunk.decode(errors='replace')
    except OSError: pass
    os.close(fd); info['output'] = out
    p.wait(timeout=PLANT_S + 60)
    json.dump(info, open(base + '.run.json', 'w'), indent=1)


def judge(s, k, a):
    base = os.path.join(a.out, f'{s.name}_{k}')
    info = json.load(open(base + '.run.json')); bad = []
    # no witness file: the plant ended with "no command within 30 s" (checked below), so nothing arrived
    w = load(base + '.witness.csv') if os.path.exists(base + '.witness.csv') and open(base + '.witness.csv').read().count('\n') > 1 else None
    ours = w[w['foreign'] == 0] if w is not None else None
    n = 0 if ours is None else len(ours)
    if info['exit'] != s.expect: bad.append(f"exit {info['exit']} instead of {s.expect}")
    # G1 nothing of ours before the operator's last line; nothing at all where the gate must refuse or for a dry run
    if (s.expect == 1 or s.dry) and n: bad.append(f'G1 {n} commands although nothing may be sent')
    if n and ('typed' not in info or ours['receive_ns'][0] < info['typed']): bad.append('G1 a command before the confirmation')
    facts = f'{n} commands'
    plant = open(base + '.plant.txt').read()
    if not os.path.exists(base + '.witness.csv') and 'no command within' not in plant: bad.append('no witness log and no "no command" from the plant')
    if s.expect == 0 and not s.dry:
        # G2 the controller ran: commands at about 500 per s for the run, the robot upright, damping as the last word
        span = 1e-9 * (ours['receive_ns'][-1] - ours['receive_ns'][0]) if n else 0.0
        facts += f', {span:.2f} s'
        if not (span >= RUN_S - 1.0 and n >= 0.97 * 500 * span): bad.append(f'G2 {n} commands over {span:.2f} s')
        # upright while the controller runs: the plant goes on after its end, and damping on a free-standing robot falls (D-052)
        fell = re.search(r'FELL at ([0-9.]+)', plant)
        if fell and n:
            pub = load(base + '.published.csv'); off = np.median(pub['planned_ns'] - pub['t'] * 1e9)
            active = ours[ours['damping'] == 0]; t_last = (int(active['receive_ns'][-1]) - off) * 1e-9 if len(active) else 0.0
            facts += f', fell {float(fell.group(1)) - t_last:+.2f} s after the last active command'
            if float(fell.group(1)) <= t_last: bad.append('G2 fell while the controller ran')
        if n and ours['damping'][-1] != 1: bad.append('G2 the last word is not damping')
        if n and (ours['damping'][:-5] == 1).any(): bad.append(f"G2 {int((ours['damping'][:-5] == 1).sum())} damping commands during the run")
    if s.ours_until_ms is not None:
        fo = w[w['foreign'] == 1] if w is not None else []
        if not len(fo) or not n: bad.append('G3 no other writer or no command of ours')
        else:
            onset = int(fo['receive_ns'][0]); active = ours[(ours['damping'] == 0)]
            late = 1e-6 * (int(active['receive_ns'][-1]) - onset) if len(active) else -1e9
            beside = ours[ours['receive_ns'] > onset]
            facts += f', last active command {late:+.1f} ms after the other writer, then {len(beside)} damping commands over {1e-9 * (int(beside["receive_ns"][-1]) - onset) if len(beside) else 0:.2f} s'
            if late > s.ours_until_ms: bad.append(f'G3 an active command {late:.1f} ms after the other writer (allowed {s.ours_until_ms})')
            if len(beside) and ours['damping'][-1] != 1: bad.append('G3 the last word is not damping')
    if s.dry and 'DRY RUN, READY' not in info['output']: bad.append('G4 no READY in the dry run')
    tail = [l for l in info['output'].splitlines() if l.strip()]
    why = next((l for l in tail if l.startswith('not started') or 'refusing' in l or l.startswith('not armed')), tail[-1] if tail else '')
    facts += f" | program: {why.strip()[:110]}"
    return not bad, bad, facts


def refusals(a):
    base = os.path.abspath(os.path.join(a.out, 'refusals'))
    p = subprocess.Popen([f'{a.bin_dir}/apps/g1_dds_plant', '--robot-stream', '--motion-mode', 'released', '--duration', '30', '--log', base, '--witness', base],
                         stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
    time.sleep(0.5); failed, rows = 0, []
    builds = [(name, a.bin_dir, args, tty, why) for name, args, tty, why in REFUSALS if name not in a.skip.split(',')] + \
             [('default_build_has_no_robot_network', os.path.join(ROOT, 'build/release-sdk2'), ['--rehearsal'], True, "cannot reach the robot's network")]
    for name, bindir, args, tty, why in builds:
        cmd = [f'{bindir}/apps/g1_dds_control', '--deployment', a.deployment] + args
        t0 = time.monotonic()
        if tty:
            pid, fd = pty.fork()
            if pid == 0:
                os.chdir(ROOT); os.execv(cmd[0], cmd)
            text = ''
            while True:
                try: chunk = os.read(fd, 4096)
                except OSError: break
                if not chunk: break
                text += chunk.decode(errors='replace')
            _, status = os.waitpid(pid, 0); os.close(fd); code = os.waitstatus_to_exitcode(status)
        else:
            r = subprocess.run(cmd, cwd=ROOT, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60); text, code = r.stdout + r.stderr, r.returncode
        dt = time.monotonic() - t0; msg = text.strip().splitlines()[-1] if text.strip() else ''
        ok = code == 1 and dt < 10 and why in text
        failed += not ok; rows.append(dict(name=name, exit=code, seconds=dt, message=msg))
        print(f"{'PASS' if ok else 'FAIL'} refused: {name:36s} exit {code} after {dt:.1f} s | {msg[:120]}", flush=True)
    p.wait(timeout=90)
    plant_says = open(base + '.plant.txt').read()
    w = open(base + '.witness.csv').read().count('\n') - 1 if os.path.exists(base + '.witness.csv') else (0 if 'no command within' in plant_says else -1)
    ok = w == 0; failed += not ok
    print(f"{'PASS' if ok else 'FAIL'} refused: nothing reached the simulated robot meanwhile ({w} commands)", flush=True)
    json.dump(rows, open(base + '.json', 'w'), indent=1)
    return failed


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--repeat', type=int, default=3); ap.add_argument('--only', default='')
    ap.add_argument('--bin-dir', default=os.path.join(ROOT, 'build/robot')); ap.add_argument('--report-only', action='store_true')
    # --skip: refusal cases not to run (CLAUDE.md: --hardware only with an interface that does not exist; lo exists)
    ap.add_argument('--skip', default='')
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True); failed = 0
    if not a.only or 'refusals' in a.only.split(','):
        if not a.report_only: failed += refusals(a)
    for s in [x for x in SC if not a.only or x.name in a.only.split(',')]:
        for k in range(a.repeat):
            if not a.report_only: run(s, k, a)
            ok, why, facts = judge(s, k, a); failed += not ok
            print(f"{'PASS' if ok else 'FAIL'} {s.name:24s} {k} | {facts}{' | ' + '; '.join(why) if why else ''}{' | ' + s.note if s.note else ''}", flush=True)
    print(f'{failed} failed'); return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
