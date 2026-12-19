#!/usr/bin/env python3
"""g1_posture (stages 2b and 3, D-075) against the simulated robot hanging from a hoist, on loopback. ROBOT BUILD.
Criteria fixed before the runs: docs/POSTURE_HANDOVER_ACCEPTANCE.md, part A.

Usage: scripts/posture_matrix.py OUT --deployment DIR [--bin-dir build/robot] [--repeat 3] [--only NAME,...] [--report-only]
The program runs in a pseudo-terminal through the gate (--rehearsal unless a scenario says otherwise); everything is judged from
the simulated robot's per-slot witness and joint log, never from the program's own account.
"""
import argparse, json, os, re, sys, tempfile

sys.dont_write_bytecode = True
import numpy as np
from hw_timing_report import load
from pty_run import run as pty_run
from witness_logs import commands, joint_slots, load_joints, load_witness_slots

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLANT_S, HOLD_S, FAULT_T = 40.0, 8.0, 14.0
NAMES, SLOTS = joint_slots()


class S:
    def __init__(self, name, expect, plant=(), mode=('posture',), confirm='right', act=None, fault=None, within_ms=None, loss='hold', tty=True, rehearsal=True, note=''):
        self.__dict__.update(locals()); del self.__dict__['self']


SC = [S(f'posture_hold_{l}', 0, loss=l) for l in ('hold', 'limp', 'damp')] + \
     [S('posture_sigint', 130, act=('ACTIVE', 4.0, 'ctrl_c'), within_ms=4)] + \
     [S(f'posture_stream_lost_{l}', 2, fault=('silence', FAULT_T, 99, 0), within_ms=14, loss=l) for l in ('hold', 'limp', 'damp')] + \
     [S('posture_stream_frozen', 2, fault=('freeze', FAULT_T, 99, 0), within_ms=14),
      S('posture_motor_fault', 2, fault=('motor', FAULT_T, 99, 9), within_ms=4),
      S('posture_publisher_appears', 2, plant=('--own-controller', str(FAULT_T), '999'), within_ms=200),
      S('posture_controller_reactivated', 5, plant=('--motion-mode-at', str(FAULT_T), 'ai'), within_ms=700),
      S('controller_active', 1, plant=('--motion-mode', 'ai')), S('competing_publisher', 1, plant=('--own-controller', '0', '999')),
      S('wrong_code', 1, confirm='wrong'), S('code_only', 1, confirm='code_only'), S('no_terminal', 1, tty=False)] + \
     [S(f'joint_{k}_{j.split("_joint")[0]}', 0, mode=('joint', j, k)) for j, k in
      (('left_knee_joint', 'pulse'), ('left_knee_joint', 'step'), ('left_ankle_pitch_joint', 'pulse'), ('left_ankle_pitch_joint', 'step'), ('left_elbow_joint', 'pulse'))]


# Refused before anything joins DDS (no plant needed): (name, arguments, the reason it must give, build)
REFUSALS = [('no_such_interface', ['--hardware', '--interface', 'nonexistent0'], 'no such interface', 'robot'),
            ('loopback_is_not_the_robot', ['--hardware', '--interface', 'lo'], "not the robot's network", 'robot'),
            ('hardware_without_interface', ['--hardware'], 'needs --interface', 'robot'),
            ('robot_domain_given', ['--hardware', '--interface', 'nonexistent0', '--domain', '0'], 'no --domain', 'robot'),
            ('rehearsal_on_domain_0', ['--rehearsal', '--domain', '0'], "domain 0 is the robot's", 'robot'),
            ('default_build_has_no_robot_network', ['--rehearsal'], "cannot reach the robot's network", 'default')]


def refusals(a):
    failed = 0
    for name, args, why, build in [r for r in REFUSALS if r[0] not in a.skip.split(',')]:
        bindir = a.bin_dir if build == 'robot' else os.path.join(ROOT, 'build/release-sdk2')
        cmd = [f'{bindir}/apps/g1_posture', '--deployment', a.deployment, '--config', a.config, '--posture'] + args
        code, out, _ = pty_run(cmd, ROOT, timeout=20)
        ok = code == 1 and why in out; failed += not ok
        print(f"{'PASS' if ok else 'FAIL'} refused: {name:36s} exit {code} | {(out.strip().splitlines() or [''])[-1][:120]}", flush=True)
    return failed


def conf_values(path):
    v = {}
    for line in open(path):
        m = re.match(r'\s*(\w+)\s*=\s*([-+0-9.eE]+)', line)
        if m: v[m.group(1)] = float(m.group(2))
    return v


def urdf_limits(deployment):
    robot = open(os.path.join(deployment, 'robot.conf')).read()
    urdf = os.path.join(deployment, re.search(r'urdf\s*=\s*(\S+)', robot).group(1))
    text = open(urdf).read(); lo, hi = [], []
    for n in NAMES:
        m = re.search(r'<joint name="%s".*?<limit[^>]*lower="([-0-9.e]+)"[^>]*upper="([-0-9.e]+)"' % n, text, re.S)
        lo.append(float(m.group(1))); hi.append(float(m.group(2)))
    return np.array(lo), np.array(hi)


def run(s, k, a):
    base = os.path.abspath(os.path.join(a.out, f'{s.name}_{k}'))
    conf = base + '.conf'
    open(conf, 'w').write(open(a.config).read().replace('[posture]', f'[posture]\nhold_s = {HOLD_S}', 1))
    extra = list(s.plant)
    if '--motion-mode' not in extra: extra += ['--motion-mode', 'released']
    if s.fault: extra += ['--fault', s.fault[0], str(s.fault[1]), str(s.fault[2]), str(s.fault[3])]
    plant = [f'{a.bin_dir}/apps/g1_dds_plant', '--robot-stream', '--duration', str(PLANT_S), '--log', base, '--witness', base, '--witness-slots', base, '--log-joints', base,
             '--set', 'simulation.rope=true', '--set', 'simulation.joint_damping=0.5', '--set', 'simulation.joint_friction=0.3', '--command-loss', s.loss, '20'] + extra
    import subprocess, time
    p = subprocess.Popen(plant, stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
    time.sleep(0.5)
    mode = ['--posture'] if s.mode[0] == 'posture' else ['--joint', s.mode[1], '--test', s.mode[2]]
    cmd = [f'{a.bin_dir}/apps/g1_posture', '--deployment', a.deployment, '--config', conf, '--log', base] + mode + (['--rehearsal'] if s.rehearsal else [])
    if not s.tty:
        r = subprocess.run(cmd, cwd=ROOT, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=120)
        code, out, info = r.returncode, r.stdout + r.stderr, {}
    else:
        word = 'POSTURE' if s.mode[0] == 'posture' else s.mode[1]
        def lines(m):
            c = m.group(1)
            if s.confirm == 'wrong': return ['0000', word]
            if s.confirm == 'code_only': return [c]
            return [c, word] if s.rehearsal else [c]
        answers = [('confirm', r'Type (\d{4}) and Enter', lines)]
        actions = [('active', r'ACTIVE', 0.0, 'noop')] + ([('act',) + s.act] if s.act else [])
        code, out, info = pty_run(cmd, ROOT, answers, actions, timeout=120)
    p.wait(timeout=PLANT_S + 60)
    json.dump(dict(exit=code, output=out, info=info, plant=plant, cmd=cmd), open(base + '.run.json', 'w'), indent=1)


def judge(s, k, a):
    base = os.path.join(a.out, f'{s.name}_{k}')
    r = json.load(open(base + '.run.json')); info = r['info']; bad = []
    if r['exit'] != s.expect: bad.append(f"P6 exit {r['exit']} instead of {s.expect}")
    w = load_witness_slots(base + '.witness_slots.bin') if os.path.exists(base + '.witness_slots.bin') else None
    ours = w[w['foreign'] == 0] if w is not None else []
    n = len(ours); facts = f'{n} commands'
    if s.expect == 1:
        if n: bad.append(f'P1 {n} commands although it had to refuse')
        return not bad, bad, facts + ' | ' + (r['output'].strip().splitlines() or [''])[-1][:100]
    if not n: return False, bad + ['no command at all'], facts
    if 'confirm' not in info or ours['ns'][0] < info['confirm']: bad.append('P1 a command before the confirmation')
    c = commands(ours, SLOTS)
    damp = (c['kp'] == 0).all(1) & (c['tau'] == 0).all(1) & (c['dq'] == 0).all(1) & (c['kd'] > 0).all(1)
    v = conf_values(a.config); lo, hi = urdf_limits(a.deployment)
    if s.mode[0] == 'posture':
        kp = np.array([v['kp_' + j] for j in NAMES]); kd = np.maximum(np.array([v['kd_' + j] for j in NAMES]), v.get('kd_damping', 1.0))
        live = ~damp
        ok = (c['kp'][live] <= kp + 1e-4).all() and (c['kd'][live] <= kd + 1e-4).all() and (c['tau'][live] == 0).all() and (np.abs(c['dq'][live]) <= v['v_ref_max'] * (1 + 1e-5) + 1e-6).all() \
             and ((c['kp'][live] == 0) | ((c['q'][live] >= lo - 1e-4) & (c['q'][live] <= hi + 1e-4))).all()
        if not ok: bad.append('P2 a posture command outside its envelope')
    else:
        jt = NAMES.index(s.mode[1]); others = [i for i in range(len(NAMES)) if i != jt]
        kdd = v.get('kd_damping', 1.0)
        o_ok = (c['kp'][:, others] == 0).all() and (c['tau'][:, others] == 0).all() and (c['dq'][:, others] == 0).all() and (np.abs(c['kd'][:, others] - kdd) < 1e-5).all()
        t_ok = (c['kp'][:, jt] <= v['kp'] + 1e-4).all() and (np.abs(c['tau'][:, jt]) <= v['amplitude'] + 1e-4).all()
        if not o_ok: bad.append('P2 another joint than the tested one was not pure damping')
        if not t_ok: bad.append('P2 the tested joint outside its envelope')
    if not damp[-1]: bad.append('P5 the last command is not damping')
    # P3 the applied torque per 1 ms step, while commanding, except around the switch to damping
    jns, q, dq, tau = load_joints(base + '.joints.bin')
    # the switch to damping at the end: the first damping command after the last other one (the gain ramp starts at kp 0, which
    # is damping too)
    live_idx = np.where(~damp)[0]
    first_damp = int(ours['ns'][live_idx[-1] + 1]) if len(live_idx) and live_idx[-1] + 1 < n else int(ours['ns'][-1])
    win = (jns >= ours['ns'][0]) & (jns < first_damp - 3_000_000)
    steps = np.abs(np.diff(tau[win], axis=0)).max() if win.sum() > 2 else 0.0
    facts += f', torque step up to {steps:.2f} N m'
    if steps > 1.0: bad.append(f'P3 the applied torque changed by {steps:.2f} N m in 1 ms')
    if s.name.startswith('posture_hold'):
        target = np.array([float(x) for x in re.search(r'# target posture \(model order\):([-0-9. ]+)', r['output']).group(1).split()])
        last = (jns >= first_damp - 2_000_000_000) & (jns < first_damp)
        err = np.abs(q[last] - target).max() if last.any() else 9.0
        facts += f', last 2 s of the hold within {err:.3f} rad of the target'
        if err > 0.10: bad.append(f'P4 a joint {err:.3f} rad from the standing posture at the end of the hold')
    if s.within_ms is not None:
        if s.act: onset = info.get('act')
        elif s.fault:
            pub = load(base + '.published.csv'); after = pub['t'] >= s.fault[1]
            onset = int(pub['planned_ns'][after][0]) if after.any() else None
        else:
            if s.name == 'posture_controller_reactivated':  # the switch's time: FAULT_T after the plant's start (its published log)
                pub = load(base + '.published.csv'); after = pub['t'] >= FAULT_T; onset = int(pub['planned_ns'][after][0]) if after.any() else None
            else:
                fo = w[w['foreign'] == 1]; onset = int(fo['ns'][0]) if len(fo) else None
        if onset is None: bad.append('no onset')
        else:
            # the final damping: the block that ends the run (it may begin before the event: discovery can see another writer
            # before its first message arrives)
            d = [live_idx[-1] + 1] if len(live_idx) and live_idx[-1] + 1 < n else []
            if not len(d): bad.append('P5 no damping after the event')
            else:
                after_ms = 1e-6 * (int(ours['ns'][d[0]]) - onset); facts += f', damping {after_ms:+.1f} ms after the event'
                if after_ms > s.within_ms: bad.append(f'P5 damping {after_ms:.1f} ms after the event (allowed {s.within_ms})')
                if not damp[d[0]:].all(): bad.append('P5 something else than damping after the first damping')
                if int(ours['ns'][d[0]]) < onset - 1_000_000 and not s.name.startswith('posture_publisher'): bad.append('P5 damping before the event')
                dur = 1e-9 * (int(ours['ns'][-1]) - int(ours['ns'][d[0]])); facts += f', end {dur:.2f} s later'
                lo_s, hi_s = (1.0, 1.2) if s.name == 'posture_publisher_appears' else (v.get('abort_damping_s', 2.0) - 0.1, v.get('abort_damping_s', 2.0) + 0.1)
                if not (lo_s <= dur <= hi_s): bad.append(f'P5 the end {dur:.2f} s after the first damping (allowed {lo_s} to {hi_s})')
            if 'active' in info: facts += f', the event {1e-9 * (onset - info["active"]):.1f} s after ACTIVE'
    end = re.search(r'ENDED: ([^\n]*)', r['output'])
    facts += ' | ' + (end.group(1).strip()[:110] if end else (r['output'].strip().splitlines() or [''])[-1][:110])
    return not bad, bad, facts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--config', default=os.path.join(ROOT, 'humanoid_examples/humanoid_g1/config/posture.conf'))
    ap.add_argument('--bin-dir', default=os.path.join(ROOT, 'build/robot')); ap.add_argument('--repeat', type=int, default=3); ap.add_argument('--only', default=''); ap.add_argument('--report-only', action='store_true')
    # --skip: refusal cases not to run (CLAUDE.md: --hardware only with an interface that does not exist; lo exists)
    ap.add_argument('--skip', default='')
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True); failed, table = 0, []
    if not a.report_only and (not a.only or 'refusals' in a.only.split(',')): failed += refusals(a)
    for s in [x for x in SC if not a.only or x.name in a.only.split(',')]:
        for k in range(a.repeat):
            if not a.report_only: run(s, k, a)
            ok, why, facts = judge(s, k, a); failed += not ok
            table.append(dict(scenario=s.name, repeat=k, ok=ok, why=why, facts=facts))
            print(f"{'PASS' if ok else 'FAIL'} {s.name:30s} {k} | {facts}{' | ' + '; '.join(why) if why else ''}", flush=True)
    json.dump(table, open(os.path.join(a.out, 'posture.json'), 'w'), indent=1); print(f'{failed} of {len(table)} runs failed'); return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
