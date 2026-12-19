#!/usr/bin/env python3
"""The controller's supported start (g1_dds_control --supported-start, D-075) against the simulated robot hanging from a hoist,
on loopback. ROBOT BUILD. Criteria fixed before the runs: docs/POSTURE_HANDOVER_ACCEPTANCE.md, part B.

Usage: scripts/handover_test.py OUT --deployment DIR [--bin-dir build/robot] [--repeat 1] [--only NAME,...] [--report-only]
In a pseudo-terminal through the gate (--rehearsal), the operator's steps typed: the code and the deployment's id, GROUND once the
posture is held and the hoist lowered, HANDOVER once READY. Judged from the simulated robot's witness, joint and support logs.
"""
import argparse, json, os, re, subprocess, sys, time

sys.dont_write_bytecode = True
import numpy as np
from hw_timing_report import load
from pty_run import run as pty_run
from witness_logs import commands, joint_slots, load_joints, load_witness_slots

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAMES, SLOTS = joint_slots()
# The hoist (plant time, s; lowering, m): an elastic one (3 kN/m: 10.5 cm of stretch under the whole weight; an assumption),
# attached above the centre of mass, held until 28 s (the posture held by then), lowered by 33 s to 0.375 m (the feet then carry
# about 65 % of the weight: the middle of the window where the controller can take over, D-075), then to slack (0.48) from 48 to
# 53 s, the controller standing.
LOWER = '0 0 28 0 33 0.375 48 0.375 53 0.48'
ROPE_K = '3000'
GROUND_AT, PLANT_S, RUN_S = 34.5, 75.0, 60.0
SHADOW_ONLY_LOWER = '0 0 28 0 33 0.375 45 0.375 50 0'  # step 5a: lowered as usual, raised back (feet free) from 45 to 50 s
OBSERVE = os.path.join(ROOT, 'build/release-sdk2/apps/g1_hw_observe')  # read-only recorder (not a robot-build program)
WEIGHT = 9.81 * 32.1069


class S:
    def __init__(self, name, expect, loss='hold', act=None, fault=None, plant=(), within_ms=None, rehearsal=True, extra=(), note='', lower=None, no_handover=False, record=False):
        self.__dict__.update(locals()); del self.__dict__['self']


LOSSES = ('hold', 'limp', 'damp')
SC = [S(f'normal_{l}', 0, loss=l) for l in LOSSES] + \
     [S(f'ctrl_c_in_move_{l}', 130, loss=l, act=('POSTURE STAGE', 4.0, 'ctrl_c'), within_ms=6) for l in LOSSES] + \
     [S(f'ctrl_c_in_shadow_{l}', 130, loss=l, act=('GROUND:', 1.0, 'ctrl_c'), within_ms=6) for l in LOSSES] + \
     [S(f'ctrl_c_in_blend_{l}', 130, loss=l, act=('HANDOVER:', 0.4, 'ctrl_c'), within_ms=6) for l in LOSSES] + \
     [S(f'stream_lost_in_shadow_{l}', 2, loss=l, act=('GROUND:', 1.0, 'mark'), within_ms=14) for l in LOSSES] + \
     [S(f'writer_appears_in_shadow_{l}', 3, loss=l, act=('GROUND:', 1.0, 'mark'), within_ms=200) for l in LOSSES] + \
     [S(f'controller_reactivated_in_shadow_{l}', 5, loss=l, act=('GROUND:', 1.0, 'mark'), within_ms=700) for l in LOSSES] + \
     [S('shadow_only', 130, act=('READY FOR HANDOVER', 17.0, 'ctrl_c'), within_ms=6, lower=SHADOW_ONLY_LOWER, no_handover=True, record=True,
        note='step 5a of scripts/lab_session.sh: GROUND, READY, no HANDOVER; the hoist raised until the feet are free; Ctrl-C')]


def run(s, k, a):
    base = os.path.abspath(os.path.join(a.out, f'{s.name}_{k}'))
    extra = list(s.plant)
    plant = [f'{a.bin_dir}/apps/g1_dds_plant', '--robot-stream', '--duration', str(PLANT_S), '--log', base, '--witness', base, '--witness-slots', base, '--log-joints', base,
             '--motion-mode', 'released', '--set', 'simulation.rope=true', '--set', 'simulation.joint_damping=0.5', '--set', 'simulation.joint_friction=0.3', '--set', f'simulation.rope_lowering={s.lower or LOWER}', '--set', f'simulation.rope_k={ROPE_K}', '--set', 'simulation.rope_above_com=0.4',
             '--command-loss', s.loss, '20'] + extra
    # Faults that start in the shadow: at a plant time found from the start of the shadow (GROUND typed at GROUND_AT + 1 s).
    if s.name.startswith('stream_lost_in_shadow'): plant += ['--fault', 'silence', str(GROUND_AT + 1.5), '99', '0']
    if s.name.startswith('writer_appears_in_shadow'): plant += ['--own-controller', str(GROUND_AT + 1.5), '999']
    if s.name.startswith('controller_reactivated_in_shadow'): plant += ['--motion-mode-at', str(GROUND_AT + 1.5), 'ai']
    p = subprocess.Popen(plant, stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
    t_plant = time.monotonic()
    time.sleep(0.5)
    rec = subprocess.Popen([OBSERVE, '--interface', 'lo', '--domain', '77', '--seconds', str(PLANT_S - 2), '--raw', base + '.states.raw'], stdout=open(base + '.observe.txt', 'w'),
                           stderr=subprocess.STDOUT, cwd=ROOT) if s.record else None
    cmd = [f'{a.bin_dir}/apps/g1_dds_control', '--rehearsal', '--deployment', a.deployment, '--supported-start', '--posture-config', a.config, '--duration', str(RUN_S), '--log', base] + list(s.extra)
    answers = [('confirm', r"Type (\d{4}) and Enter, then the deployment's id \(first 8 characters: (\w{8})\)", lambda m: [m.group(1), m.group(2)]),
               ('ground', r'POSTURE HELD', lambda m: ['GROUND'], t_plant + GROUND_AT),
               ('handover', r'READY FOR HANDOVER', lambda m: ['HANDOVER'])][:2 if s.no_handover else 3]
    actions = [(n, rx, 0.0, 'noop') for n, rx in (('posture_seen', 'POSTURE STAGE'), ('ground_seen', 'GROUND:'), ('blend_seen', 'HANDOVER: the commands pass'), ('controller_seen', 'CONTROLLER:'))]
    if s.act: actions.append(('act', s.act[0], s.act[1], 'noop' if s.act[2] == 'mark' else s.act[2]))
    code, out, info = pty_run(['scripts/start_controller.sh'] + cmd, ROOT, answers, actions, timeout=PLANT_S + 30)
    p.wait(timeout=PLANT_S + 60)
    if rec: rec.wait(timeout=60)
    json.dump(dict(exit=code, output=out, info=info, plant=plant, cmd=cmd, t_plant_ns=int(t_plant * 1e9)), open(base + '.run.json', 'w'), indent=1)


def judge(s, k, a):
    base = os.path.join(a.out, f'{s.name}_{k}')
    r = json.load(open(base + '.run.json')); info = r['info']; bad = []
    w = load_witness_slots(base + '.witness_slots.bin')
    ours, fo = w[w['foreign'] == 0], w[w['foreign'] == 1]
    n = len(ours); facts = f'{n} commands'
    if not n: return False, ['no command'], facts
    c = commands(ours, SLOTS)
    damp = (c['kp'] == 0).all(1) & (c['tau'] == 0).all(1) & (c['dq'] == 0).all(1) & (c['kd'] > 0).all(1)
    # H1 one writer, never silent
    gap = 1e-6 * np.diff(ours['ns']).max() if n > 1 else 0.0
    facts += f', longest gap {gap:.1f} ms'
    if gap > 20.0: bad.append(f'H1 {gap:.1f} ms without a command')
    if len(fo) and not s.name.startswith('writer_appears'): bad.append('H1 another writer')
    # H2 nothing before the confirmation; only posture commands before HANDOVER
    if 'confirm' not in info or ours['ns'][0] < info['confirm']: bad.append('H2 a command before the confirmation')
    kp_post = np.array([float(re.search(r'kp_%s\s*=\s*([0-9.]+)' % j, open(a.config).read()).group(1)) for j in NAMES])
    before = ours['ns'] < info.get('handover', 1 << 62)
    if not ((c['tau'][before] == 0).all() and (c['kp'][before] <= kp_post + 1e-4).all()): bad.append('H2 a controller command before HANDOVER')
    if not damp[-1]: bad.append('H5 the last command is not damping')
    jns, q, dq, tau = load_joints(base + '.joints.bin')
    step = np.r_[0.0, np.abs(np.diff(tau, axis=0)).max(1)]
    sup = load(base + '.support.csv')
    pub = load(base + '.published.csv'); off = np.median(pub['planned_ns'] - pub['t'] * 1e9)
    plant_t = lambda ns: (ns - off) * 1e-9
    if s.expect == 0:
        if 'handover' not in info or 'controller_seen' not in info: bad.append('no handover')
        else:
            h = info['handover']; b0, b1 = h, h + 1_000_000_000
            pre = step[(jns >= h - 2_000_000_000) & (jns < h)].max(); bl = step[(jns >= b0) & (jns < b1 + 5_000_000)].max(); post = step[(jns >= b1 + 5_000_000) & (jns < b1 + 2_005_000_000)].max()
            facts += f' | torque step: hold {pre:.2f}, blend {bl:.2f}, controller {post:.2f} N m'
            if bl > max(pre, post) + 1e-6: bad.append(f'H3 the blend adds a jump: {bl:.2f} N m')
            tension_blend = np.interp(plant_t(h), sup['t'], sup['tension'])
            facts += f', hoist at HANDOVER {100 * tension_blend / WEIGHT:.0f} % of the weight'
        # the final damping block (the posture stage's gain ramp starts at kp 0, which is damping too: not counted)
        live = np.where(~damp)[0]
        end_i = live[-1] + 1 if len(live) and live[-1] + 1 < n else n - 1
        first_end = int(ours['ns'][end_i])
        if len(live) and damp[live[0]:end_i].any(): bad.append('H4 damping before the end')
        te = plant_t(first_end); last = (sup['t'] >= te - 5.0) & (sup['t'] < te)
        tension, tilt, feet = sup['tension'][last].max(), sup['tilt'][last].max(), (sup['fz_left'] + sup['fz_right'])[last].min()
        facts += f' | last 5 s: hoist {100 * tension / WEIGHT:.1f} %, tilt {tilt:.3f}, feet {100 * feet / WEIGHT:.0f} %'
        if not (tension < 0.05 * WEIGHT and tilt < 0.1 and feet > 0.9 * WEIGHT): bad.append('H4 not standing on its own')
    else:
        if s.name.startswith('stream_lost') or s.name.startswith('controller_reactivated'):
            # the plant's event time on the host clock through its publications' offset (a silenced plant publishes nothing at or
            # after the event, so the first publication after it does not exist: until 2026-12-19 this gave "no onset")
            onset = int(round((GROUND_AT + 1.5) * 1e9 + off))
        elif s.name.startswith('writer_appears'): onset = int(fo['ns'][0]) if len(fo) else None
        else: onset = info.get('act')
        if onset is None: bad.append('no onset')
        else:
            live = np.where(~damp)[0]  # the final damping block (it may begin before the event: discovery first)
            d = [live[-1] + 1] if len(live) and live[-1] + 1 < n else []
            if not len(d): bad.append('H6 no damping after the event')
            else:
                ms = 1e-6 * (int(ours['ns'][d[0]]) - onset); facts += f', damping {ms:+.1f} ms after the event'
                if ms > s.within_ms: bad.append(f'H6 damping {ms:.1f} ms after the event (allowed {s.within_ms})')
                if not damp[d[0]:].all(): bad.append('H6 something else than damping after the first damping')
        low = sup['base_z'][sup['t'] >= 2.0].min(); facts += f', lowest base {low:.3f} m'
        if s.no_handover:  # 5a: the feet carried weight in the shadow, and were free again at the Ctrl-C
            if 'handover' in info or 'controller_seen' in info or 'blend_seen' in info: bad.append('5a a handover happened')
            if 'act' in info:
                ta = plant_t(info['act']); feet = sup['fz_left'] + sup['fz_right']
                fa = np.interp(ta, sup['t'], feet) / WEIGHT; fmax = feet[(sup['t'] > GROUND_AT) & (sup['t'] < 45.0)].max() / WEIGHT
                facts += f', feet {100 * fmax:.0f} % in the shadow, {100 * fa:.0f} % at the Ctrl-C'
                if fa > 0.05: bad.append(f'5a the feet still carried {100 * fa:.0f} % at the Ctrl-C')
        if low < 0.45: bad.append(f'H6 the robot fell to {low:.3f} m')
    # Another writer in the shadow: the simulated robot's own controller acts on the joints at once, so the posture stage's error
    # bound may end the run (exit 2) before discovery sees the writer (exit 3); H6 (damping within 200 ms, only damping after)
    # judges either; docs/POSTURE_HANDOVER_ACCEPTANCE.md names no exit code for it (2026-12-19: 2 accepted besides 3).
    allowed = (2, 3) if s.name.startswith('writer_appears') else (s.expect,)
    if r['exit'] not in allowed: bad.append(f"exit {r['exit']} instead of {s.expect}")
    end = re.search(r'supported start: ([^\n]*)', r['output'])
    facts += ' | ' + (end.group(1).strip()[:100] if end else (r['output'].strip().splitlines() or [''])[-1][:100])
    return not bad, bad, facts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--config', default=os.path.join(ROOT, 'humanoid_examples/humanoid_g1/config/posture.conf'))
    ap.add_argument('--bin-dir', default=os.path.join(ROOT, 'build/robot')); ap.add_argument('--repeat', type=int, default=1); ap.add_argument('--only', default=''); ap.add_argument('--report-only', action='store_true')
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True); failed, table = 0, []
    for s in [x for x in SC if not a.only or x.name in a.only.split(',')]:
        for k in range(a.repeat):
            if not a.report_only: run(s, k, a)
            ok, why, facts = judge(s, k, a); failed += not ok
            table.append(dict(scenario=s.name, repeat=k, ok=ok, why=why, facts=facts))
            print(f"{'PASS' if ok else 'FAIL'} {s.name:30s} {k} | {facts}{' | ' + '; '.join(why) if why else ''}", flush=True)
    json.dump(table, open(os.path.join(a.out, 'handover.json'), 'w'), indent=1); print(f'{failed} of {len(table)} runs failed'); return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
