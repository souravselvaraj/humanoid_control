#!/usr/bin/env python3
"""Summary of g1_mpc_sim --integration-study logs (D-066). Usage: scripts/integration_study.py NAME=CSV [NAME=CSV ...]
Median / P99 over plans. Units: mm/s, 1e-3 m^2/s, mm, mrad, mrad; sole drift mm and mrad."""
import csv, sys
import numpy as np
Q = [('com_vel', 1e3), ('ang_mom', 1e3), ('pos', 1e3), ('ori', 1e3)]
for a in sys.argv[1:]:
    name, path = a.split('=', 1)
    R = list(csv.DictReader(open(path)))
    print(f'== {name}: {len({r["t"] for r in R})} plans')
    for kind in ('step', 'step_kin', 'rollout', 'rollout_kin'):
        for m in ('euler', 'midpoint', 'analytic', 'hybrid'):
            r = [x for x in R if x['kind'] == kind and x['method'] == m]
            if r:
                print(f'  {kind:12s}{m:9s} ' + '  '.join(f"{q} {np.median([s * float(x[q]) for x in r]):.3g}/{np.percentile([s * float(x[q]) for x in r], 99):.3g}" for q, s in Q))
    for k in sorted({int(x['stage']) for x in R if x['kind'] == 'plan'}):
        r = [x for x in R if x['kind'] == 'plan' and int(x['stage']) == k]
        print(f'  published plan after {20 * k:3d} ms: ' + '  '.join(f"{q} {np.median([s * float(x[q]) for x in r]):.3g}/{np.percentile([s * float(x[q]) for x in r], 99):.3g}" for q, s in Q)
              + f"  | held soles moved {np.median([float(x['sole_mm']) for x in r]):.2g}/{np.percentile([float(x['sole_mm']) for x in r], 99):.2g} mm, "
              f"{np.median([float(x['sole_mrad']) for x in r]):.2g}/{np.percentile([float(x['sole_mrad']) for x in r], 99):.2g} mrad")
