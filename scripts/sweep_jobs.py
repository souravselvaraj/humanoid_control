"""Safe parallelism for simulation sweeps on a desktop machine.

limit(requested): the number of concurrent simulations that fits in the memory that is free now, keeping RESERVE_MB for the
rest of the system. A 22-job sweep once filled 15 GB and the kernel killed the user's editor (2026-12-15).
yield_to_desktop(): this process and its children run at low priority and are the kernel's first choice when memory runs
out (both are unprivileged and affect only this sweep).
"""
import os, sys

MB_PER_JOB = 500   # g1_mpc_sim peak resident memory (550 MB before the model-loading fix of 2026-12-15, 480 MB after)
RESERVE_MB = 3000


def available_mb():
    with open('/proc/meminfo') as f:
        return next(int(line.split()[1]) for line in f if line.startswith('MemAvailable')) // 1024


def limit(requested):
    fits = max(1, (available_mb() - RESERVE_MB) // MB_PER_JOB)
    if fits < requested:
        print(f'# {requested} jobs requested, {fits} fit in the free memory', file=sys.stderr)
    return min(requested, fits)


def yield_to_desktop():
    os.nice(5)
    with open('/proc/self/oom_score_adj', 'w') as f:
        f.write('900')
