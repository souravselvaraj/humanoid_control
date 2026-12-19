#!/usr/bin/env python3
"""Rehearses scripts/lab_session.sh (steps 0 to 4) on loopback against the simulated robot hanging from its hoist, its mode service
answering "ai" with nobody writing (as in Developer Mode): an operator presses Enter at every step, types each program's code and
word, and skips step 5 (the supported start has its own test series). Judged from the session's own records; the simulated robot's
witness is kept beside them. Usage: scripts/lab_session_rehearsal.py
"""
import glob, os, pty, re, select, signal, subprocess, sys, time

sys.dont_write_bytecode = True
from witness_logs import load_witness_slots

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
base = os.path.join(ROOT, 'bench_results/d75/lab_session_rehearsal')
os.makedirs(os.path.dirname(base), exist_ok=True)
plant = subprocess.Popen([os.path.join(ROOT, 'build/robot/apps/g1_dds_plant'), '--robot-stream', '--duration', '600', '--motion-mode', 'ai', '--witness-slots', base,
                          '--set', 'simulation.rope=true', '--set', 'simulation.rope_k=3000', '--set', 'simulation.rope_above_com=0.4', '--set', 'simulation.joint_damping=0.5',
                          '--set', 'simulation.joint_friction=0.3'], stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
time.sleep(1.0)
env = dict(os.environ, REHEARSAL='1')
pid, fd = pty.fork()
if pid == 0:
    os.chdir(ROOT); os.execve('/bin/bash', ['bash', 'scripts/lab_session.sh', 'lo'], env)
out, pos_step, pos_type, t_end = '', 0, 0, time.monotonic() + 1500
while time.monotonic() < t_end:
    r, _, _ = select.select([fd], [], [], 0.1)
    if r:
        try: chunk = os.read(fd, 4096).decode(errors='replace')
        except OSError: break
        if not chunk: break
        out += chunk
    m = re.compile(r'================ ([^\n]*)\n[^\n]*\nEnter runs it, s skips it, q ends the session: ').search(out, pos_step)
    if m:
        pos_step = m.end(); answer = 's' if m.group(1).startswith('5.') else ''
        time.sleep(0.5); os.write(fd, (answer + '\r').encode()); print('step:', m.group(1)[:60], '->', answer or 'Enter', flush=True)
    m = re.compile(r'Type (\d{4}) and Enter, then (.+?) and Enter').search(out, pos_type)
    if m:
        pos_type = m.end(); time.sleep(0.3)
        os.write(fd, (m.group(1) + '\r').encode()); time.sleep(0.3); os.write(fd, (m.group(2) + '\r').encode())
        print('   typed the code and', m.group(2), flush=True)
    done, status = os.waitpid(pid, os.WNOHANG)
    if done: break
else:
    os.kill(pid, signal.SIGKILL)
try:
    while True:
        chunk = os.read(fd, 4096)
        if not chunk: break
        out += chunk.decode(errors='replace')
except OSError: pass
plant.wait(timeout=1000)  # its witness is written at its regular end (600 s)
open(base + '.session.txt', 'w').write(out)
D = sorted(glob.glob(os.path.join(ROOT, 'bench_results/rehearsal_session_*')))[-1]
checks = {'dry run as found: refused (mode active)': 'the robot\'s motion controller is active' in open(D + '/dryrun_found.txt').read(),
          'release: RELEASED': 'RELEASED' in open(D + '/release.txt').read(),
          'dry run after the release: READY': 'DRY RUN, READY' in open(D + '/dryrun_released.txt').read(),
          'stage 2a: the full time': 'time is up' in open(D + '/stage2a.txt').read()}
for f in sorted(glob.glob(D + '/2b_*.txt')):
    if f.endswith('.observe.txt'): continue
    checks['stage 2b ' + os.path.basename(f)[3:-4] + ': done'] = 'ENDED: done' in open(f).read()
checks['stage 3: done'] = 'ENDED: done' in open(D + '/stage3.txt').read()
for k, v in checks.items(): print(('PASS ' if v else 'FAIL ') + k)
print('session records in', D)
