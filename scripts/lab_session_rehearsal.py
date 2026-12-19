#!/usr/bin/env python3
"""Rehearses scripts/lab_session.sh (steps 0 to 4) on loopback against the simulated robot hanging from its hoist, its mode service
answering "ai" with nobody writing (as in Developer Mode): an operator presses Enter at every step, types each program's code and
word, and skips steps 5a and 5b (the supported start has its own test series: scripts/handover_test.py). --only P,Q runs
only the steps whose titles begin with one of them (the simulated robot then lives 180 s, not 600). Judged from the session's own records; the simulated robot's
witness is kept beside them. --ctrl-c: Ctrl-C at the first step's prompt (it must not start the step) and during stage 3's hold
(damping must be the simulated robot's last command; ENDED and the posture log must still be written, through tee -i).
5a, when selected by --only: the simulated robot hangs (its hoist is not lowered), so no GROUND: the code and the deployment's id
are typed, Ctrl-C once POSTURE HELD is shown (damping must be the last command; the ticks, the recording beside it and the check
must exist; 5b's question must follow). --plant-s: the simulated robot's life (default 600; 180 with --only).
Usage: scripts/lab_session_rehearsal.py [--only 1.,4.] [--ctrl-c] [--plant-s S]
"""
import glob, os, pty, re, select, signal, subprocess, sys, time

sys.dont_write_bytecode = True
ONLY = tuple(sys.argv[sys.argv.index('--only') + 1].split(',')) if '--only' in sys.argv else ()  # e.g. 1.,4.: only those steps
CTRL_C = '--ctrl-c' in sys.argv
PLANT_S = sys.argv[sys.argv.index('--plant-s') + 1] if '--plant-s' in sys.argv else ('180' if ONLY else '600')
from witness_logs import load_witness_slots, commands, joint_slots

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
base = os.path.join(ROOT, 'bench_results/d75/lab_session_rehearsal')
os.makedirs(os.path.dirname(base), exist_ok=True)
plant = subprocess.Popen([os.path.join(ROOT, 'build/robot/apps/g1_dds_plant'), '--robot-stream', '--duration', PLANT_S, '--motion-mode', 'ai', '--witness-slots', base,
                          '--set', 'simulation.rope=true', '--set', 'simulation.rope_k=3000', '--set', 'simulation.rope_above_com=0.4', '--set', 'simulation.joint_damping=0.5',
                          '--set', 'simulation.joint_friction=0.6'], stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
time.sleep(1.0)
env = dict(os.environ, REHEARSAL='1')
pid, fd = pty.fork()
if pid == 0:
    os.chdir(ROOT); os.execve('/bin/bash', ['bash', 'scripts/lab_session.sh', 'lo'], env)
out, pos_step, pos_type, t_end = '', 0, 0, time.monotonic() + 1500
prompt_interrupted, hold_interrupted = False, False
in_5a, stopped_5a, typed_5a = False, False, -1
while time.monotonic() < t_end:
    r, _, _ = select.select([fd], [], [], 0.1)
    if r:
        try: chunk = os.read(fd, 4096).decode(errors='replace')
        except OSError: break
        if not chunk: break
        out += chunk
    m = re.compile(r'================ ([^\n]*)\n[^\n]*\nEnter runs it, s skips it, q ends the session: ').search(out, pos_step)
    if m:
        title = m.group(1); selected = bool(ONLY) and title.startswith(ONLY)
        pos_step = m.end(); answer = '' if (selected or (not ONLY and title[0] != '5')) else 's'
        if title.startswith('5a.') and selected: in_5a = True
        if CTRL_C and not prompt_interrupted:  # Ctrl-C at the prompt: asked again, nothing started
            # Ctrl-C, then Enter: the Enter must NOT start the step (asked again); then the scripted answer
            prompt_interrupted = True; time.sleep(0.5); os.write(fd, b'\x03'); time.sleep(0.5); os.write(fd, b'\r')
            print('step:', m.group(1)[:60], '-> Ctrl-C, Enter', flush=True); time.sleep(1.5)
        time.sleep(0.5); os.write(fd, (answer + '\r').encode()); print('step:', m.group(1)[:60], '->', answer or 'Enter', flush=True)
    if CTRL_C and not hold_interrupted and out.count('  held: ') >= 3:  # Ctrl-C during stage 3's hold
        hold_interrupted = True; os.write(fd, b'\x03'); print('   Ctrl-C in the hold', flush=True)
    m = re.compile(r'Type (\d{4}) and Enter, then (.+?) and Enter').search(out, pos_type)
    if m:
        word = m.group(2); dep = re.match(r"the deployment's id \(first 8 characters: (\w{8})\)", word)
        if dep: word = dep.group(1)  # the controller's prompt: the deployment's id, not a fixed word
        pos_type = m.end(); time.sleep(0.3)
        os.write(fd, (m.group(1) + '\r').encode()); time.sleep(0.3); os.write(fd, (word + '\r').encode())
        print('   typed the code and', word, flush=True)
        if in_5a and dep: typed_5a = pos_type
    if typed_5a >= 0 and not stopped_5a and 'POSTURE HELD. Lower the support' in out[typed_5a:]:  # the program's line (the step's text has the words too)
        stopped_5a = True; time.sleep(2.0); os.write(fd, b'\x03'); print('   Ctrl-C at POSTURE HELD (5a)', flush=True)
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
plant.wait(timeout=1000)  # its witness is written at its regular end
open(base + '.session.txt', 'w').write(out)
D = sorted(glob.glob(os.path.join(ROOT, 'bench_results/rehearsal_session_*')))[-1]
def has(name, text):
    return os.path.exists(D + '/' + name) and text in open(D + '/' + name).read()
checks = {k: has(f, t) for k, f, t in (('dry run as found: refused (mode active)', 'dryrun_found.txt', 'the robot\'s motion controller is active'),
                                        ('release: RELEASED', 'release.txt', 'RELEASED'), ('dry run after the release: READY', 'dryrun_released.txt', 'DRY RUN, READY'),
                                        ('stage 2a: the full time', 'stage2a.txt', 'time is up')) if os.path.exists(D + '/' + f) or not ONLY}
for f in sorted(glob.glob(D + '/2b_*.txt')):
    if f.endswith('.observe.txt'): continue
    checks['stage 2b ' + os.path.basename(f)[3:-4] + ': done'] = 'ENDED: done' in open(f).read()
if os.path.exists(D + '/stage3.txt') or not ONLY:
    checks['stage 3: done'] = has('stage3.txt', 'ENDED: stopped by the operator' if CTRL_C else 'ENDED: done')
    checks['stage 3: the hold shown with every joint settled'] = has('stage3.txt', 'settled yes')
if CTRL_C:
    first = out.find('Enter runs it'); started = min([i for i in (out.find('# g1_'), out.find('THE ROBOT')) if i >= 0] or [len(out)])
    checks['Ctrl-C then Enter at a prompt: asked again, nothing started'] = '(interrupted: nothing started; asked again)' in out[:started] and \
        (bool(ONLY and not '0.'.startswith(ONLY)) and not os.path.exists(D + '/dryrun_found.txt') or not ONLY)  # step 0 skipped after it
    checks['Ctrl-C in the hold: the posture log written'] = os.path.exists(D + '/stage3.posture.csv')
    names, slots = joint_slots(); c = commands(load_witness_slots(base + '.witness_slots.bin'), slots)
    last = slice(-5, None)
    checks['Ctrl-C in the hold: the last 5 commands damping (kp 0, kd > 0, tau 0)'] = bool((c['kp'][last] == 0).all() and (c['kd'][last] > 0).all() and (c['tau'][last] == 0).all())
if in_5a:
    checks['5a: confirmed, then ended by the Ctrl-C at POSTURE HELD'] = typed_5a >= 0 and stopped_5a and os.path.exists(D + '/stage4_shadow.txt') and \
        re.search(r'^supported start: ', open(D + '/stage4_shadow.txt', errors='replace').read(), re.M) is not None
    checks['5a: ticks.csv and the recording beside it written'] = os.path.exists(D + '/stage4_shadow.ticks.csv') and os.path.getsize(D + '/stage4_shadow.raw') > 100000
    checks['5a: the check ran (no GROUND: nothing to check)'] = has('stage4_shadow.check.txt', 'NO GROUND')
    checks["5a: 5b's question followed"] = '5b. stage 4' in out[out.find('5a. stage 4'):]
    names, slots = joint_slots(); c = commands(load_witness_slots(base + '.witness_slots.bin'), slots)
    checks['5a: the last 5 commands damping'] = bool((c['kp'][-5:] == 0).all() and (c['kd'][-5:] > 0).all() and (c['tau'][-5:] == 0).all())
for k, v in checks.items(): print(('PASS ' if v else 'FAIL ') + k)
print('session records in', D)
