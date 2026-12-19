#!/usr/bin/env python3
"""Another writer appears while the controller stands (D-075, item 5 of the owner's request of 2026-12-18): the accepted reaction
(damping for about 1 s, then damping as the last word) against stopping at once (--on-conflict silence). EVALUATION on loopback,
not a decision: what the robot does then depends on its firmware's behaviour when commands stop, which is unknown, so every case
runs under three models of it (--command-loss hold|limp|damp 20). The simulated foreign controller's commands act on the robot
(--foreign-applies), the last received winning; it sends damping or a hold of the standing posture (kp 60, kd 2).

Usage: scripts/conflict_eval.py OUT --deployment DIR [--bin-dir build/robot] [--report-only]
"""
import argparse, json, os, re, subprocess, sys, time

sys.dont_write_bytecode = True
import numpy as np
from witness_logs import load_witness_slots

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
T_FOREIGN, PLANT_S, RUN_S = 10.0, 22.0, 30.0
FOREIGN = {'damping': [], 'hold': ['--own-controller-hold', '60', '2']}
SUPPORT = {'free': [], 'hoist': ['--set', 'simulation.rope=true', '--set', 'simulation.rope_lowering=0 0.05', '--rope-standing']}


def one(a, reaction, foreign, loss, support):
    base = os.path.abspath(os.path.join(a.out, f'{reaction}_{foreign}_{loss}_{support}'))
    if not a.report_only:
        plant = [f'{a.bin_dir}/apps/g1_dds_plant', '--robot-stream', '--duration', str(PLANT_S), '--log', base, '--witness-slots', base, '--own-controller', str(T_FOREIGN), '999',
                 '--foreign-applies', '--command-loss', loss, '20'] + FOREIGN[foreign] + SUPPORT[support]
        p = subprocess.Popen(plant, stdout=open(base + '.plant.txt', 'w'), stderr=subprocess.STDOUT, cwd=ROOT)
        time.sleep(0.5)
        ctl = [f'{a.bin_dir}/apps/g1_dds_control', '--deployment', a.deployment, '--duration', str(RUN_S), '--on-conflict', reaction]
        r = subprocess.run(ctl, cwd=ROOT, capture_output=True, text=True, timeout=120)
        open(base + '.control.txt', 'w').write(r.stdout + r.stderr)
        p.wait(timeout=PLANT_S + 60)
    out = open(base + '.plant.txt').read()
    fell = re.search(r'FELL at ([0-9.]+)', out); tilt = re.search(r'largest tilt ([0-9.]+)', out)
    w = load_witness_slots(base + '.witness_slots.bin'); ours, fo = w[w['foreign'] == 0], w[w['foreign'] == 1]
    after = ours[ours['ns'] >= fo['ns'][0]] if len(fo) else ours[:0]
    return dict(reaction=reaction, foreign=foreign, loss=loss, support=support, fell=bool(fell), t_fall=float(fell.group(1)) if fell else None,
                largest_tilt=float(tilt.group(1)) if tilt else None, ours_after=len(after), ours_for_s=1e-9 * (int(after['ns'][-1]) - int(fo['ns'][0])) if len(after) else 0.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--deployment', required=True); ap.add_argument('--bin-dir', default=os.path.join(ROOT, 'build/robot')); ap.add_argument('--report-only', action='store_true')
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True); rows = []
    for support in SUPPORT:
        for foreign in FOREIGN:
            for loss in ('hold', 'limp', 'damp'):
                for reaction in ('damping', 'silence'):
                    r = one(a, reaction, foreign, loss, support); rows.append(r)
                    print(f"{support:5s} foreign {foreign:7s} loss {loss:4s} ours {reaction:7s} | {'FELL at %.2f s' % r['t_fall'] if r['fell'] else 'upright'}, largest tilt {r['largest_tilt']} | "
                          f"our commands after the other writer's first: {r['ours_after']} over {r['ours_for_s']:.2f} s", flush=True)
    json.dump(rows, open(os.path.join(a.out, 'conflict.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
