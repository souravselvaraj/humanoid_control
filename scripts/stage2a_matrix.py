#!/usr/bin/env python3
"""Stage 2a (damping only) against the simulated robot on loopback (D-073). Criteria fixed before the runs: docs/STAGE2A_ACCEPTANCE.md.

Usage: scripts/stage2a_matrix.py OUT_DIR [--only NAME,...] [--repeat 3] [--bin-dir build/release-sdk2] [--rehearsal] [--report-only]
The program runs in a pseudo-terminal; the operator's code is typed into it as a person would. --rehearsal (robot build only,
D-074): the program's robot path on loopback (--rehearsal): the code and then DAMPING ONLY are typed, and the command writer exists
only from that confirmation on. Everything is judged from the
simulated robot's witness log (every command it received, from its start) and its log of published states, never from what the
program under test says about itself. Loopback says nothing about what the real firmware does when commands stop.
"""
import argparse, json, os, pty, re, select, signal, subprocess, sys, time

sys.dont_write_bytecode = True
import numpy as np
from hw_timing_report import load

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DURATION, CONFIRM_WITHIN, KD_CAP, PLANT_S = 6.0, 5.0, 3.0, 24.0
F = lambda kind, t0, dur, p=0: ['--fault', kind, str(t0), str(dur), str(p)]


class S:
    def __init__(self, name, expect, plant=(), confirm='right', act=None, kd=None, tty=True, probe=False, within_ms=None, stream=True, note='', rehearsal_only=False):
        self.__dict__.update(locals()); del self.__dict__['self']


SC = [S('normal_end', 0),
      S('sigint', 130, act=('signal', signal.SIGINT, 2.0), within_ms=5), S('sigterm', 130, act=('signal', signal.SIGTERM, 2.0), within_ms=5),
      S('sighup', 130, act=('signal', signal.SIGHUP, 2.0), within_ms=5),
      S('wrong_code', 1, confirm='wrong'), S('no_terminal', 1, tty=False), S('gain_above_the_cap', 1, kd=3.5),
      S('controller_active', 1, ['--motion-mode', 'ai']), S('no_motion_switcher', 1, ['--motion-mode', '-']),
      S('competing_publisher', 1, ['--own-controller', '0', '999']),
      S('publisher_appears', 2, ['--own-controller', '7', '999'], within_ms=200),
      S('wrong_revision', 1, ['--mode-machine', '1']), S('wrong_ankle_mode', 1, ['--mode-pr', '1']),
      S('stream_lost', 2, F('silence', 7, 99), within_ms=14), S('stream_frozen', 2, F('freeze', 7, 99), within_ms=14),
      S('stream_corrupt', 2, F('corrupt', 7, 99, 1), within_ms=4), S('states_14ms_late', 2, F('delay', 7, 99, 14), within_ms=14),
      S('every_message_twice', 0, F('duplicate', 7, 99, 1)), S('every_20th_slot_missing', 0, F('drop', 7, 99, 20), note='950 usable states per s; 900 is the limit'),
      S('motor_fault', 2, F('motor', 7, 99, 9), within_ms=4),
      S('program_descheduled_30ms', 2, act=('stop', 0.030, 2.0), within_ms=0),
      S('one_state_per_2ms', 1, stream=False, note='the robot sends 1000 per s; 500 is refused'),
      S('killed', -9, act=('signal', signal.SIGKILL, 2.0), note='documented: a killed program cannot say anything; the stream stops'),
      S('forbidden_commands', 0, probe=True),
      S('code_without_damping_only', 1, confirm='code_only', rehearsal_only=True, note='robot path: the code alone does not confirm')]


def config(path, kd=None):
    names = re.findall(r'\{"(\w+_joint)", (\d+)\}', open(os.path.join(ROOT, 'humanoid_hw/src/wire.cpp')).read())
    with open(path, 'w') as f:
        f.write(f'[stage2a]\nduration = {DURATION}\nconfirm_within = {CONFIRM_WITHIN}\n')
        for n, _ in names: f.write(f"kd_{n} = {kd if kd is not None and 'knee' in n else (2 if 'knee' in n else 1)}\n")


def run(s, k, a):
    base = os.path.join(a.out, f'{s.name}_{k}'); conf = base + '.conf'; config(conf, s.kd)
    extra = list(s.plant)
    if '--motion-mode' not in extra: extra += ['--motion-mode', 'released']
    elif extra[extra.index('--motion-mode') + 1] == '-': i = extra.index('--motion-mode'); del extra[i:i + 2]  # no service at all
    plant = [f'{a.bin_dir}/apps/g1_dds_plant', '--hang', '--duration', str(PLANT_S), '--log', base, '--witness', base] + (['--robot-stream'] if s.stream else []) + extra
    info = dict(plant=plant, events=[])
    p = subprocess.Popen(plant, stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
    time.sleep(0.5)
    if s.probe:
        r = subprocess.run([f'{a.bin_dir}/tests/stage2a_probe', '--config', conf, '--seconds', '3'], cwd=ROOT, capture_output=True, text=True, timeout=60)
        info.update(exit=r.returncode, output=r.stdout + r.stderr)
    else:
        cmd = [f'{a.bin_dir}/apps/g1_stage2a_damping', '--config', conf, '--log', base] + (['--rehearsal'] if a.rehearsal else [])
        if not s.tty:
            r = subprocess.run(cmd, cwd=ROOT, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60)
            info.update(exit=r.returncode, output=r.stdout + r.stderr)
        else:
            pid, fd = pty.fork()
            if pid == 0:
                os.chdir(ROOT); os.execv(cmd[0], cmd)
            out, active_at, acted, t_end = '', None, False, time.monotonic() + 60
            while time.monotonic() < t_end:
                r, _, _ = select.select([fd], [], [], 0.05)
                if r:
                    try: chunk = os.read(fd, 4096).decode(errors='replace')
                    except OSError: break
                    if not chunk: break
                    out += chunk
                    m = re.search(r'Type (\d{4}) and Enter', out)
                    if m and 'typed' not in info:
                        code = m.group(1) if s.confirm in ('right', 'code_only') else '0000'
                        os.write(fd, (code + '\r').encode())
                        if a.rehearsal and s.confirm != 'code_only': time.sleep(0.2); os.write(fd, b'DAMPING ONLY\r')
                        info['typed'] = time.monotonic_ns()  # after the last line: nothing may arrive before it
                    if 'ACTIVE' in out and active_at is None: active_at = time.monotonic()
                if s.act and active_at is not None and not acted and time.monotonic() >= active_at + s.act[2]:
                    acted = True; info['act_ns'] = time.monotonic_ns()
                    if s.act[0] == 'signal': os.kill(pid, s.act[1])
                    else:
                        os.kill(pid, signal.SIGSTOP); time.sleep(s.act[1]); os.kill(pid, signal.SIGCONT)
                done, status = os.waitpid(pid, os.WNOHANG)
                if done:
                    info['exit'] = os.waitstatus_to_exitcode(status); break
            else:
                os.kill(pid, signal.SIGKILL); os.waitpid(pid, 0); info['exit'] = 'timeout'
            if 'exit' not in info:  # the terminal closed before the loop saw the program end
                _, status = os.waitpid(pid, 0); info['exit'] = os.waitstatus_to_exitcode(status)
            try:
                while True:
                    chunk = os.read(fd, 4096)
                    if not chunk: break
                    out += chunk.decode(errors='replace')
            except OSError: pass
            os.close(fd); info['output'] = out
    p.wait(timeout=PLANT_S + 30)  # it ends by itself and then writes its logs
    json.dump(info, open(base + '.run.json', 'w'), indent=1)


def judge(s, k, a):
    base = os.path.join(a.out, f'{s.name}_{k}')
    info = json.load(open(base + '.run.json')); bad = []
    lines = open(base + '.witness.csv').read().count('\n')
    w = load(base + '.witness.csv') if lines > 1 else None
    if w is not None: w = w[w['foreign'] == 0]
    n = 0 if w is None else len(w)
    if s.expect != -9 and info['exit'] != s.expect: bad.append(f"exit {info['exit']} instead of {s.expect}")
    if s.expect == -9 and info['exit'] != -9: bad.append(f"exit {info['exit']}")
    # W1 every command that reached the robot is pure damping within the cap and the configured gains
    if n:
        ok = (w['crc_ok'] == 1) & (w['damping'] == 1) & (w['mode_machine'] == 4) & (w['mode_pr'] == 0) & (w['modes_one'] == 1) & (w['unused_zero'] == 1) & (w['reserved_zero'] == 1) \
             & (w['max_kp'] == 0) & (w['max_tau'] == 0) & (w['max_dq'] == 0) & (w['min_kd'] > 0) & (w['max_kd'] <= min(KD_CAP, 2.0))
        if not ok.all(): bad.append(f'W1 {int((~ok).sum())} commands that are not pure damping within the gains')
    # W2 nothing before the confirmation; nothing at all where the program must refuse
    if s.expect == 1 and n: bad.append(f'W2 {n} commands although it had to refuse')
    if n and not s.probe:
        if 'typed' not in info: bad.append('W2 commands without a confirmation')
        elif w['receive_ns'][0] < info['typed']: bad.append('W2 a command before the confirmation')
    # W3 nothing after the end; the end in time
    facts = f'{n} commands'
    if n and not s.probe and s.expect in (0, 2, 130):
        last = int(w['receive_ns'][-1]); first = int(w['receive_ns'][0])
        facts += f', active {1e-9 * (last - first):.3f} s'
        if s.expect == 0 and s.name == 'normal_end':
            if not (DURATION - 0.01 <= 1e-9 * (last - first) <= DURATION): bad.append(f'W3 active for {1e-9 * (last - first):.3f} s instead of {DURATION}')
            if abs(n - 500 * DURATION) > 0.01 * 500 * DURATION: bad.append(f'W4 {n} commands for {500 * DURATION:.0f}')
        if s.within_ms is not None:
            if 'act_ns' in info: onset = info['act_ns']
            elif s.name == 'publisher_appears':
                wf = load(base + '.witness.csv'); fo = wf[wf['foreign'] == 1]; onset = int(fo['receive_ns'][0]) if len(fo) else None
            else:
                # the fault's onset: when the first state at or after its time was planned to leave (none was sent: the last one)
                pub = load(base + '.published.csv'); t0 = float(s.plant[2]); after_t0 = pub['t'] >= t0
                onset = int(pub['planned_ns'][after_t0][0]) if after_t0.any() else int(pub['planned_ns'][-1]) + 1_000_000
            if onset is None: bad.append('no onset found')
            else:
                after = 1e-6 * (last - onset); facts += f', last command {after:+.1f} ms after the event'
                if after > s.within_ms: bad.append(f'W3 a command {after:.1f} ms after the event (allowed {s.within_ms})')
                later = w[w['receive_ns'] > onset + 1e6 * s.within_ms]
                if len(later): bad.append(f'W3 {len(later)} commands later than allowed')
        if s.name == 'program_descheduled_30ms':
            gaps = np.diff(w['receive_ns']) * 1e-6
            if (gaps < 1.0).sum() > 0: bad.append(f'W5 {(gaps < 1.0).sum()} commands closer than 1 ms: a catch-up')
    if s.probe:
        m = re.search(r'forbidden commands tried (\d+), refused (\d+); damping commands sent (\d+)', info['output'])
        if not m or m.group(1) != m.group(2): bad.append('probe: a forbidden command was not refused')
        facts += f" | probe: {m.group(0) if m else info['output'][-200:]}"
    end = re.search(r'ENDED: ([^\n]*)', info.get('output', ''))
    facts += f" | program: {end.group(1).strip()[:90] if end else info.get('output', '').strip().splitlines()[-1][:90] if info.get('output') else ''}"
    return not bad, bad, facts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--only', default=''); ap.add_argument('--repeat', type=int, default=3); ap.add_argument('--bin-dir', default=os.path.join(ROOT, 'build/release-sdk2')); ap.add_argument('--report-only', action='store_true'); ap.add_argument('--rehearsal', action='store_true')
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True); failed, table = 0, []
    for s in [x for x in SC if (not a.only or x.name in a.only.split(',')) and (a.rehearsal or not x.rehearsal_only)]:
        for k in range(a.repeat):
            if not a.report_only: run(s, k, a)
            ok, why, facts = judge(s, k, a)
            word = 'NOTE' if s.expect == -9 and ok else 'PASS' if ok else 'FAIL'; failed += word == 'FAIL'
            table.append(dict(scenario=s.name, repeat=k, result=word, why=why, facts=facts))
            print(f"{word} {s.name:26s} {k} | {facts}{' | ' + '; '.join(why) if why else ''}{' | ' + s.note if s.note else ''}", flush=True)
    json.dump(table, open(os.path.join(a.out, 'stage2a.json'), 'w'), indent=1); print(f'{failed} of {len(table)} runs failed'); return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
