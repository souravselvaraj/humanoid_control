#!/usr/bin/env python3
"""What makes the controller miss its 2 ms periods (M12, D-067): one kind of load at a time beside a run over DDS.

Usage: scripts/hw_stall_study.py OUT_DIR --arms NAME,... [--repeat 4] [--duration 20] [--seconds-warm 3]
Arms are LOAD[+pin][+excl][+lock], interleaved per repetition:
  loads   idle          nothing
          cpuN          N busy loops
          simsN         N concurrent g1_mpc_sim of 10 s, started again and again (as on the evening of 2026-12-15)
          longsimsN     N concurrent g1_mpc_sim that run through (no starts)
          startsN       N loops of 0.1 s simulations: almost only model compilation (all cores) and allocation
          allocN        N processes that map, touch and free 400 MB in a loop
          fillMB        memory held until only MB are available
          heatS         all CPUs busy for S seconds before the run, nothing during it
          squeezePCT    the controller's own cgroup limited to PCT % of its usual memory (MemoryHigh, unprivileged)
  +pin    control thread, MPC worker, writer on CPUs 3, 4, 5; the simulated robot on CPU 1
  +excl   the load may not use CPUs 1, 3, 4, 5
  +lock   the controller locks its memory (mlockall, within the user's limit)
Loads run at normal priority except the simulations, which run as the sweeps do (nice 5). A guard stops a run's load when less
than GUARD_MB are available. Only processes started here are ever stopped. No privileged setting is touched.
Per run: the timing report of both sides, page faults and preemptions per thread, swap traffic, pressure stall information,
temperature and throttling. Writes OUT_DIR/runs.jsonl.
"""
import argparse, json, mmap, os, random, re, signal, subprocess, sys, threading, time

sys.dont_write_bytecode = True
from hw_timing_report import analyse
from mpc_latency_protocol import thermal
from outage_paired import SENSORS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
B = os.path.join(ROOT, 'build/release-sdk2/apps')
SIM = os.path.join(ROOT, 'bench_results/d60_frozen/g1_mpc_sim')
DEPLOYMENT = os.path.join(ROOT, 'humanoid_examples/humanoid_g1/deployment/laptop_v1')
GUARD_MB = 1200
PINNED = {1, 3, 4, 5}


def meminfo():
    return {l.split(':')[0]: int(l.split()[1]) // 1024 for l in open('/proc/meminfo')}


def vm():
    d = dict(l.split() for l in open('/proc/vmstat'))
    r = {k: int(d[k]) for k in ('pswpin', 'pswpout', 'pgmajfault', 'allocstall_normal', 'allocstall_movable', 'compact_stall') if k in d}
    for res in ('memory', 'cpu', 'io'):
        for l in open(f'/proc/pressure/{res}'):
            r[f'psi_{res}_{l.split()[0]}_us'] = int(l.rsplit('=', 1)[1])
    return r


class Load:
    """Subprocesses of one load, restarted until stopped."""
    def __init__(self, kind, exclude):
        self.stopping, self.procs, self.threads, self.lock = False, set(), [], threading.Lock()
        self.cpus = sorted(set(range(os.cpu_count())) - (PINNED if exclude else set()))
        m = re.fullmatch(r'([a-z]+)(\d+)', kind)
        self.name, self.n = (m.group(1), int(m.group(2))) if m else (kind, 0)
        count = {'idle': 0, 'fill': 1, 'squeeze': 0, 'heat': os.cpu_count()}.get(self.name, self.n)
        for i in range(count):
            t = threading.Thread(target=self._loop, args=(i,), daemon=True); t.start(); self.threads.append(t)

    def _command(self, i):
        sim = lambda seconds: [SIM, '--gait', 'walk', '--vx', '0.1', '--estimator', 'ekf', '--duration', str(seconds), '--set', f'simulation.seed={i + 1}']
        me = [sys.executable, '-B', os.path.abspath(__file__), '--child']
        return {'cpu': me + ['spin'], 'heat': me + ['spin'], 'sims': sim(10), 'longsims': sim(600), 'starts': sim(0.1), 'alloc': me + ['churn'], 'fill': me + ['fill', str(self.n)]}[self.name]

    def _loop(self, i):
        time.sleep(0.15 * i)
        low = self.name in ('sims', 'longsims', 'starts')
        def setup():
            os.sched_setaffinity(0, self.cpus)
            if low: os.nice(5)
            with open('/proc/self/oom_score_adj', 'w') as f: f.write('900')
        while not self.stopping:
            with self.lock:
                if self.stopping: return
                p = subprocess.Popen(self._command(i), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=setup, cwd=ROOT)
                self.procs.add(p)
            p.wait()
            self.procs.discard(p)

    def stop(self):
        self.stopping = True
        with self.lock:
            for p in list(self.procs): p.kill()
        for t in self.threads: t.join(timeout=10)


def child(what, *a):
    if what == 'spin':
        while True: pass
    size = 400 << 20
    if what == 'churn':
        while True:
            m = mmap.mmap(-1, size)
            for k in range(0, size, 4096): m[k] = 1
            m.close()
    if what == 'fill':  # random bytes: compressed swap cannot make them small
        held, target = [], int(a[0])
        block = os.urandom(1 << 20)
        while True:
            if meminfo()['MemAvailable'] > target + 64:
                m = mmap.mmap(-1, 64 << 20)
                for k in range(64): m[k << 20:(k + 1) << 20] = block
                held.append(m)
            else:
                for m in held: m[random.randrange(len(m))] = 1  # keep some of it in use
                time.sleep(0.02)


def run(arm, rep, a):
    parts = arm.split('+'); load_name, flags = parts[0], set(parts[1:])
    base = os.path.join(a.out, f'{arm}_{rep}')
    load = Load(load_name, 'excl' in flags)
    if load.name == 'heat':
        time.sleep(load.n); load.stop()
    time.sleep(a.warm if load_name != 'idle' and load.name != 'heat' else 0.5)
    noise = sum((['--set', f'simulation.{k}={v}'] for k, v in SENSORS.items()), ['--set', f'simulation.seed={900 + rep}'])
    plant = [f'{B}/g1_dds_plant', '--duration', str(a.duration), '--log', base] + noise + (['--cpu', '1'] if 'pin' in flags else [])
    control = [f'{B}/g1_dds_control', '--deployment', a.deployment, '--vx', '0.1', '--duration', str(a.duration + 5), '--log', base]
    if 'pin' in flags: control += ['--cpu-rt', '3', '--cpu-mpc', '4', '--cpu-writer', '5']
    if 'lock' in flags: control += ['--mlock']
    if load_name.startswith('squeeze'):
        control = ['systemd-run', '--user', '--scope', '-q', '-p', f'MemoryHigh={int(load_name[7:]) * a.rss // 100}M'] + control
    start_temp = thermal([3]).get('temp_x86_pkg_temp')
    before, vm0, low, guarded = thermal([3, 4, 5]), vm(), [10 ** 6], False
    with open(base + '.plant.txt', 'w') as fp, open(base + '.control.txt', 'w') as fc:
        p = subprocess.Popen(plant, stdout=fp, stderr=fp, cwd=ROOT); c = subprocess.Popen(control, stdout=fc, stderr=fc, cwd=ROOT)
        rss = 0
        while p.poll() is None or c.poll() is None:
            m = meminfo()['MemAvailable']; low.append(m)
            if m < GUARD_MB and not guarded: guarded = True; load.stop()
            try: rss = max(rss, next(int(l.split()[1]) // 1024 for l in open(f'/proc/{c.pid}/status') if l.startswith('VmHWM')))
            except (OSError, StopIteration): pass
            time.sleep(0.1)
    vm1, after = vm(), thermal([3, 4, 5])
    load.stop()
    pt, ct = open(base + '.plant.txt').read(), open(base + '.control.txt').read()
    r = dict(arm=arm, rep=rep, start_temp=start_temp, upright='plant result: upright' in pt, damping='no damping received' not in pt, min_available_mb=min(low[1:] or low), guarded=guarded, control_hwm_mb=rss,
             swap_in=vm1['pswpin'] - vm0['pswpin'], swap_out=vm1['pswpout'] - vm0['pswpout'], major_faults_system=vm1['pgmajfault'] - vm0['pgmajfault'],
             direct_reclaim=sum(vm1.get(k, 0) - vm0.get(k, 0) for k in ('allocstall_normal', 'allocstall_movable')), compact_stall=vm1.get('compact_stall', 0) - vm0.get('compact_stall', 0),
             psi_ms={k[4:-3]: round((vm1[k] - vm0[k]) / 1000) for k in vm0 if k.startswith('psi')}, temp=after.get('temp_x86_pkg_temp'), throttle_ms=after['pkg_throttle_ms'] - before['pkg_throttle_ms'])
    try: r['timing'] = analyse(base)
    except Exception as e: r['timing'] = None; r['error'] = f'{type(e).__name__}: {e}'; r['control_says'] = ct.strip().splitlines()[-1][:160] if ct.strip() else ''
    return r


def show(arm, rows):
    t = [r['timing'] for r in rows if r['timing']]
    d = [x for r in t for x in r['delays_over_2ms']]
    by = {}
    for x in d: by.setdefault(x['where'], []).append(x)
    w = lambda k: max((r[k] for r in rows), default=0)
    print(f"{arm:20s} runs {len(rows)}, ended in damping {sum(r['damping'] for r in rows)} | missing commands % {[round(100 * x['missing_commands'], 2) for x in t]} | state age at tick max "
          f"{max((x['stages_ms']['state sent to its command received']['max'] for x in t), default=float('nan')):.1f} ms | available MB min {min(r['min_available_mb'] for r in rows)} | swap in/out pages {w('swap_in')}/{w('swap_out')} | "
          f"direct reclaim {w('direct_reclaim')} | PSI ms mem {max(r['psi_ms'].get('memory_some', 0) for r in rows)} cpu {max(r['psi_ms'].get('cpu_some', 0) for r in rows)} | {w('temp')} C, throttled {w('throttle_ms')} ms")
    for k, v in sorted(by.items(), key=lambda kv: -len(kv[1])):
        print(f"{'':22s}{k}: {len(v)} delays > 2 ms, longest {max(x['ms'] for x in v):.1f} ms, with a major page fault {sum(x['major_faults'] > 0 for x in v)}, preempted {sum(x['preemptions'] > 0 for x in v)}")


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '--child': return child(*sys.argv[2:])
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--arms', default='idle'); ap.add_argument('--repeat', type=int, default=4); ap.add_argument('--duration', type=float, default=20.0)
    ap.add_argument('--seconds-warm', dest='warm', type=float, default=3.0); ap.add_argument('--rss', type=int, default=200, help='usual peak memory of the controller [MB] for squeezePCT'); ap.add_argument('--deployment', default=DEPLOYMENT); ap.add_argument('--report-only', action='store_true')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, 'runs.jsonl')
    arms = a.arms.split(',')
    if not a.report_only:
        for rep in range(a.repeat):
            for arm in arms:
                with open(path, 'a') as f: f.write(json.dumps(run(arm, rep, a)) + '\n')
    rows = [json.loads(l) for l in open(path)]
    for arm in dict.fromkeys(r['arm'] for r in rows): show(arm, [r for r in rows if r['arm'] == arm])


if __name__ == '__main__':
    main()
