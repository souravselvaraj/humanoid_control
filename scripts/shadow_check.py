#!/usr/bin/env python3
"""The check between steps 5a and 5b of scripts/lab_session.sh (docs/HARDWARE_COMMISSIONING.md, stage 4), from the files the
session itself writes: PREFIX.ticks.csv of g1_dds_control (its handover phase per tick, host monotonic start_ns), the raw
recording beside it (g1_hw_observe --raw, the same clock) and the run's transcript. Read-only; nothing is sent.
  window: the longest stretch in READY FOR HANDOVER (which needs the feet to carry 50 to 90 % of the weight, the posture settled
          and the estimator ready), 0.5 s trimmed at both ends; without READY: the shadow from GROUND + 2 s to 3 s before its end
  the legs against the IMU: g1_estimator_replay --assume standing over that window (feet flat on a level floor): the legs' tilt,
          the IMU quaternion's and the accelerometer's (D-071), feet gated by the estimator
  the shadow controller: the transcript's line "mpc: policies on time N, late N, expired N, rejected N"
Thresholds (the owner's decision, 2026-12-19: stage 4's criterion is 0.02 rad between the legs' tilt and the IMU's; the
readiness check uses 0.05 rad because the IMU quaternion sat 15.7 to 18 mrad off its own accelerometer on this robot): both shown.
Usage: scripts/shadow_check.py PREFIX RAW [TRANSCRIPT] [--deployment DIR]
"""
import os, re, subprocess, sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from hw_timing_report import load
from readonly_report import read

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SHADOW, READY = 1, 2  # humanoid_hw/handover.hpp: Posture, Shadow, Ready, Blend, Reverting, Controller, Damping, Ended


def longest(mask):
    """(first, last) indices of the longest run of True."""
    best, start = (None, None), None
    for i, v in enumerate(np.r_[mask, False]):
        if v and start is None: start = i
        elif not v and start is not None:
            if best[0] is None or i - 1 - start > best[1] - best[0]: best = (start, i - 1)
            start = None
    return best


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    dep = sys.argv[sys.argv.index('--deployment') + 1] if '--deployment' in sys.argv else os.path.join(ROOT, 'humanoid_examples/humanoid_g1/deployment/laptop_v3')
    if dep in args: args.remove(dep)
    if len(args) < 2: print(__doc__); return 2
    prefix, raw = args[0], args[1]
    transcript = args[2] if len(args) > 2 else None
    t = load(prefix + '.ticks.csv'); ns, ph = t['start_ns'].astype(np.int64), t['handover']
    a, b = longest(ph == READY)
    if a is not None and (ns[b] - ns[a]) > 2e9:
        lo, hi, what = ns[a] + 5e8, ns[b] - 5e8, f'READY FOR HANDOVER, {(ns[b] - ns[a]) * 1e-9:.1f} s'
    else:
        s = np.where(ph == SHADOW)[0]
        if not len(s): print('NO GROUND in this run: nothing to check'); return 1
        lo, hi, what = ns[s[0]] + 2e9, ns[s[-1]] - 3e9, 'the shadow (READY was never reached)'
        if hi - lo < 2e9: print('the shadow lasted too short a time to check'); return 1
    t0 = int(read(raw)['ns'][0])
    f, u = (lo - t0) * 1e-9, (hi - t0) * 1e-9
    print(f'window: {what}; {f:.2f} to {u:.2f} s of the recording')
    out = subprocess.run([os.path.join(ROOT, 'build/release-sdk2/apps/g1_estimator_replay'), raw, '--deployment', dep, '--assume', 'standing',
                          '--from', f'{f:.3f}', '--until', f'{u:.3f}'], capture_output=True, text=True).stdout
    print(out.rstrip())
    ok = True
    g = re.search(r'gated feet (\d+) \+ (\d+)', out)
    m = re.search(r'from the legs on a level floor ([-+0-9.]+), ([-+0-9.]+) \| minus it: IMU quaternion ([-+0-9.]+), ([-+0-9.]+), accelerometer ([-+0-9.]+), ([-+0-9.]+)', out)
    if not g or not m: print('RESULT: the replay printed no result'); return 1
    gated = int(g.group(1)) + int(g.group(2))
    dq, da = np.hypot(float(m.group(3)), float(m.group(4))), np.hypot(float(m.group(5)), float(m.group(6)))
    print(f'\nfeet gated by the estimator: {gated} (must be 0)')
    print(f'the IMU quaternion minus the legs: {dq:.1f} mrad; the accelerometer minus the legs: {da:.1f} mrad '
          f'(stage 4 criterion 20 mrad: {"within" if dq <= 20 else "BEYOND"}; readiness bound 50 mrad: {"within" if dq <= 50 else "BEYOND"})')
    ok &= gated == 0 and dq <= 20
    if transcript and os.path.exists(transcript):
        p = re.search(r'mpc: policies on time (\d+), late (\d+), expired (\d+), rejected (\d+)', open(transcript, errors='replace').read())
        if p: print(f'shadow controller: plans on time {p.group(1)}, late {p.group(2)}, expired {p.group(3)}, rejected {p.group(4)} (whole run)')
        else: print('shadow controller: no "mpc:" line in the transcript')
    print('RESULT: ' + ('within stage 4\'s criterion' if ok else 'NOT within stage 4\'s criterion (see above): the owner decides before 5b'))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
