#!/usr/bin/env python3
"""The start command of docs/HARDWARE_COMMISSIONING.md, ended in every way an operator can end it, in a real terminal (pty), against
the simulated robot on loopback. Judged from the robot's log: damping within 50 ms, and nothing else afterwards (D1, D2 of
docs/DEPLOYMENT_ACCEPTANCE.md). Usage: scripts/hw_launch_test.py OUT_DIR --deployment DIR [--repeat 3] [--bin-dir DIR]
"""
import argparse, os, pty, signal, subprocess, sys, time

sys.dont_write_bytecode = True
import numpy as np
from hw_timing_report import load

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PREFIX = ['scripts/start_controller.sh']
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--repeat', type=int, default=3); ap.add_argument('--plant', default='--robot-stream'); ap.add_argument('--bin-dir', default=os.path.join(ROOT, 'build/release-sdk2/apps'))
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
failed = 0
for how in ('ctrl_c', 'window_closed', 'sigint_to_the_process', 'sigterm_to_the_process', 'regular_end'):
    for k in range(a.repeat):
        base = os.path.abspath(os.path.join(a.out, f'{how}_{k}'))
        plant = subprocess.Popen([f'{a.bin_dir}/g1_dds_plant', '--duration', '14', '--log', base] + a.plant.split(), stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
        pid, terminal = pty.fork()  # the child gets its own session with this terminal, as in a terminal window
        if pid == 0:
            os.chdir(ROOT)
            os.execvp(PREFIX[0], PREFIX + [f'{a.bin_dir}/g1_dds_control', '--deployment', a.deployment, '--vx', '0.1', '--duration', '8' if how == 'regular_end' else '30'])
        time.sleep(9.0)
        t = time.monotonic_ns()
        if how == 'ctrl_c': os.write(terminal, b'\x03')
        elif how == 'window_closed': os.close(terminal)
        elif how == 'sigint_to_the_process': os.kill(pid, signal.SIGINT)
        elif how == 'sigterm_to_the_process': os.kill(pid, signal.SIGTERM)
        plant.wait(timeout=60)
        if how != 'window_closed':
            try:
                while os.read(terminal, 65536): pass
            except OSError: pass
            os.close(terminal)
        os.waitpid(pid, 0)
        time.sleep(0.5)
        left = subprocess.run(['pgrep', '-x', 'g1_dds_control'], capture_output=True, text=True).stdout.split()
        c = load(base + '.commands.csv'); d = np.where(c['damping'] == 1)[0]
        after = (c['receive_ns'][d[0]] - t) * 1e-6 if len(d) else None
        gap = (c['receive_ns'][d[0]] - c['receive_ns'][d[0] - 1]) * 1e-6 if len(d) else None  # from the last active command
        ok = len(d) > 0 and bool((c['damping'][d[0]:] == 1).all()) and not left and (gap <= 50 if how == 'regular_end' else -3 <= after <= 50)
        failed += not ok
        print(f"{'PASS' if ok else 'FAIL'} {how:24s} {k} | damping {'never' if after is None else (f'{gap:.1f} ms after the last active command' if how == 'regular_end' else f'{after:.1f} ms after the event')}"
              f", {len(d)} damping commands, last word {'damping' if len(c) and c['damping'][-1] else 'ACTIVE'}{', STILL RUNNING ' + str(left) if left else ''}", flush=True)
print(f'{failed} failed'); sys.exit(1 if failed else 0)
