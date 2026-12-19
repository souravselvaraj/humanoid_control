#!/usr/bin/env python3
"""g1_release_mode against the simulated robot and its simulated mode service (D-075), on loopback, through a terminal.
Usage: scripts/release_mode_test.py OUT [--bin-dir build/robot] [--rehearsal]
Judged from the simulated service's own count of calls (release, select, set/get silent) and the per-slot witness (no LowCmd from
the tool, ever), not from what the tool prints.
"""
import argparse, json, os, re, subprocess, sys, time

sys.dont_write_bytecode = True
from pty_run import run as pty_run
from witness_logs import load_witness_slots

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# name: (plant options, what is typed, expected exit, expected release calls, a word the output must contain)
CASES = {'developer_mode_released': (['--motion-mode', 'ai'], 'right', 0, '>=1', 'RELEASED'),
         'controller_still_commanding': (['--motion-mode', 'ai', '--own-controller', '0', '999'], 'right', 1, '0', 'switch to Developer Mode first'),
         'already_released': (['--motion-mode', 'released'], 'right', 0, '0', 'nothing to do'),
         'writer_appears_during_the_wait': (['--motion-mode', 'ai', '--own-controller', '7', '999'], 'right', 2, '1', 'STOPPED'),
         'wrong_code_then_ctrl_c': (['--motion-mode', 'ai'], 'wrong', 130, '0', 'nothing was released'),
         'no_mode_service': ([], 'right', 1, '0', 'no answer')}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--bin-dir', default=os.path.join(ROOT, 'build/robot')); ap.add_argument('--rehearsal', action='store_true')
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True); failed = 0
    for name, (plant_args, typed, exit_expected, releases, word) in CASES.items():
        base = os.path.abspath(os.path.join(a.out, name))
        p = subprocess.Popen([f'{a.bin_dir}/apps/g1_dds_plant', '--robot-stream', '--duration', '30', '--set', 'simulation.rope=true', '--witness-slots', base] + plant_args,
                             stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
        time.sleep(0.5)
        cmd = [f'{a.bin_dir}/apps/g1_release_mode'] + (['--rehearsal'] if a.rehearsal else [])
        answers = [('confirm', r'Type (\d{4}) and Enter, then RELEASE', lambda m: ([m.group(1), 'RELEASE'] if typed == 'right' else ['0000', 'RELEASE']))]
        actions = [('ctrl_c', r'Type \d{4} and Enter', 3.0, 'ctrl_c')] if typed == 'wrong' else []
        code, out, info = pty_run(cmd, ROOT, answers, actions, timeout=90)
        p.wait(timeout=90)
        plant = open(base + '.plant.txt').read()
        calls = re.search(r'motion_switcher calls: check (\d+), select (\d+), release (\d+), set_silent (\d+), get_silent (\d+)', plant)
        w = load_witness_slots(base + '.witness_slots.bin')
        ours = int((w['foreign'] == 0).sum())
        bad = []
        if code != exit_expected: bad.append(f'exit {code} instead of {exit_expected}')
        if word not in out: bad.append(f'"{word}" not in the output')
        if ours: bad.append(f'{ours} LowCmd messages from the tool')
        if name != 'no_mode_service':
            if not calls: bad.append('no call count from the simulated service')
            else:
                rel, others = int(calls.group(3)), int(calls.group(2)) + int(calls.group(4)) + int(calls.group(5))
                if others: bad.append(f'{others} select or silent calls')
                if (releases == '0' and rel != 0) or (releases == '1' and rel != 1) or (releases == '>=1' and rel < 1): bad.append(f'{rel} release calls (expected {releases})')
        last = [l for l in out.splitlines() if l.strip()][-1] if out.strip() else ''
        failed += bool(bad)
        print(f"{'FAIL' if bad else 'PASS'} {name:32s} exit {code} | {calls.group(0) if calls else 'no service'} | {last[:130]}{' | ' + '; '.join(bad) if bad else ''}", flush=True)
        json.dump(dict(exit=code, output=out, info=info), open(base + '.run.json', 'w'), indent=1)
    print(f'{failed} of {len(CASES)} failed'); return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
