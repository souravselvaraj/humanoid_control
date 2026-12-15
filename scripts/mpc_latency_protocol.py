#!/usr/bin/env python3
"""Controlled MPC latency protocol (D-053): sequential runs, pinned threads, interleaved variants, thermal records.

Each run is ONE g1_mpc_sim process; nothing else of ours runs meanwhile. The control thread is pinned to --cpu-rt and the
MPC worker (realtime) to --cpu-mpc (pthread affinity of our own threads; unprivileged). Variants are interleaved per
seed (A/B/C, A/B/C, ...). Before and after every run the per-core thermal-throttle counters and total throttle time of
the used CPUs, the package throttle counter, the temperatures and the frequencies are read (sysfs, read-only); during
the run the frequencies of the used CPUs are sampled every 0.2 s. The harness itself should be pinned to an E-core
(taskset -c 10 python3 ...).

Scenarios: sensor (EKF, sensor axis: biases + twice the nominal noise; the seed sets the draws), nominal (ground truth,
no noise), stand (sensor axis, standing).
Usage: scripts/mpc_latency_protocol.py OUT --variant NAME="ARGS" [--variant ...] [--seeds 133,163,...] [--duration 60]
         [--scenario sensor|nominal|stand] [--realtime] [--cpu-rt 3] [--cpu-mpc 4] [--bin PATH] [--config-dir DIR]
         [--cooldown 5]
Writes OUT/runs.csv (one row per run: variant, seed, outcome, throttle deltas, temperatures, frequencies) and one timing CSV
per run (OUT/<variant>_<scenario>_<seed>.csv); summarize with scripts/mpc_timing_report.py.
"""
import argparse, csv, os, re, shlex, statistics, subprocess, threading, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SENSOR = ['--estimator', 'ekf', '--set', 'simulation.noise_q=0.002', '--set', 'simulation.noise_dq=0.04', '--set', 'simulation.noise_gyro=0.01',
          '--set', 'simulation.noise_accel=0.1', '--set', 'simulation.noise_orientation=0.004', '--set', 'simulation.bias_q=0.002',
          '--set', 'simulation.bias_gyro=0.005', '--set', 'simulation.bias_accel=0.05', '--set', 'simulation.bias_orientation=0.005']


def rd(path, default=''):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return default


def thermal(cpus):
    d = {}
    for c in cpus:
        b = f'/sys/devices/system/cpu/cpu{c}'
        d[f'cpu{c}_throttle_count'] = int(rd(f'{b}/thermal_throttle/core_throttle_count', '0') or 0)
        d[f'cpu{c}_throttle_ms'] = int(rd(f'{b}/thermal_throttle/core_throttle_total_time_ms', '0') or 0)
    d['pkg_throttle_count'] = int(rd('/sys/devices/system/cpu/cpu0/thermal_throttle/package_throttle_count', '0') or 0)
    d['pkg_throttle_ms'] = int(rd('/sys/devices/system/cpu/cpu0/thermal_throttle/package_throttle_total_time_ms', '0') or 0)
    for z in sorted(os.listdir('/sys/class/thermal')):
        if z.startswith('thermal_zone'):
            t = rd(f'/sys/class/thermal/{z}/type')
            if t in ('x86_pkg_temp', 'TCPU'):
                d[f'temp_{t}'] = int(rd(f'/sys/class/thermal/{z}/temp', '0') or 0) / 1000.0
    d['load1'] = float(rd('/proc/loadavg', '0').split()[0])
    return d


class FreqSampler(threading.Thread):
    # Also samples, every 0.2 s, the CPU each thread of the watched process last ran on (/proc/PID/task/TID/stat field 39):
    # the main (control) thread is TID == PID; with the serial pool the only other long-lived thread is the MPC worker.
    def __init__(self, cpus):
        super().__init__(daemon=True)
        self.cpus, self.samples, self.stop = cpus, {c: [] for c in cpus}, threading.Event()
        self.pid, self.placement = None, {}

    def run(self):
        while not self.stop.is_set():
            for c in self.cpus:
                v = rd(f'/sys/devices/system/cpu/cpu{c}/cpufreq/scaling_cur_freq')
                if v:
                    self.samples[c].append(int(v) / 1000.0)
            if self.pid:
                try:
                    for tid in os.listdir(f'/proc/{self.pid}/task'):
                        st = rd(f'/proc/{self.pid}/task/{tid}/stat')
                        if st:
                            cpu = int(st.rsplit(')', 1)[1].split()[36])
                            role = 'main' if int(tid) == self.pid else f't{tid}'
                            self.placement.setdefault(role, []).append(cpu)
                except (OSError, ValueError, IndexError):
                    pass
            time.sleep(0.2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--variant', action='append', required=True, help='NAME="extra args"')
    ap.add_argument('--seeds', default='133,163,184,195,196')
    ap.add_argument('--duration', type=float, default=60.0)
    ap.add_argument('--scenario', default='sensor', choices=['sensor', 'nominal', 'stand'])
    ap.add_argument('--realtime', action='store_true')
    ap.add_argument('--cpu-rt', type=int, default=3)
    ap.add_argument('--cpu-mpc', type=int, default=4)
    ap.add_argument('--bin', default=os.path.join(ROOT, 'build/release/apps/g1_mpc_sim'))
    ap.add_argument('--config-dir', default='')
    ap.add_argument('--cooldown', type=float, default=5.0)
    ap.add_argument('--record-cpus', default='', help='further CPUs to record (pool helpers), e.g. 4,5,2')
    ap.add_argument('--no-pin', action='store_true', help='no thread pinning at all (the OS places every thread)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    variants = []
    for v in a.variant:  # NAME=ARGS; a token --bin=PATH in ARGS selects that variant's binary (arms of different builds interleave)
        name, _, args = v.partition('=')
        toks = shlex.split(args)
        binary = next((t.split('=', 1)[1] for t in toks if t.startswith('--bin=')), a.bin)
        nopin = '--nopin' in toks  # per-variant: this arm runs unpinned (interleaved with pinned arms)
        # per-variant CPUs: --rtcpu=N --mpccpu=N override --cpu-rt / --cpu-mpc for this arm
        rtc = next((int(t.split('=', 1)[1]) for t in toks if t.startswith('--rtcpu=')), a.cpu_rt)
        mpcc = next((int(t.split('=', 1)[1]) for t in toks if t.startswith('--mpccpu=')), a.cpu_mpc)
        keep = [t for t in toks if not t.startswith(('--bin=', '--rtcpu=', '--mpccpu=')) and t != '--nopin']
        variants.append((name, keep, binary, nopin, rtc, mpcc))
    cpus = [a.cpu_rt] + ([a.cpu_mpc] if a.realtime else [])
    cpus += [int(c) for c in a.record_cpus.split(',') if c and int(c) not in cpus]
    rows = []
    manifest = os.path.join(a.out, 'runs.csv')
    for seed in [int(s) for s in a.seeds.split(',')]:
        for name, extra, binary, v_nopin, cpu_rt, cpu_mpc in variants:
            no_pin = a.no_pin or v_nopin
            tag = f'{name}_{a.scenario}_{seed}' + ('_rt' if a.realtime else '')
            args = [binary]
            if a.config_dir:
                args += ['--config', f'{a.config_dir}/simulation.conf', '--wbc-config', f'{a.config_dir}/wbc_weighted.conf',
                         '--mpc-config', f'{a.config_dir}/mpc.conf']
            args += ['--gait', 'stand' if a.scenario == 'stand' else 'walk', '--vx', '0.1', '--duration', str(a.duration),
                     '--set', f'simulation.seed={seed}', '--mpc-timing-csv', os.path.join(a.out, tag + '.csv')]
            if not no_pin:
                args += ['--cpu-rt', str(cpu_rt)]
            if a.scenario in ('sensor', 'stand'):
                args += SENSOR
            if a.realtime:
                args += ['--realtime'] + ([] if no_pin else ['--cpu-mpc', str(cpu_mpc)])
            args += extra
            time.sleep(a.cooldown)
            before = thermal(cpus)
            fs = FreqSampler(cpus)
            fs.start()
            t0 = time.time()
            # The harness itself may run under taskset (e.g. on an E-core): its affinity mask is inherited. Unpinned runs reset
            # the child to every online CPU; pinned runs set their threads' affinity themselves (D-053 review).
            all_cpus = set(range(os.cpu_count() or 1))
            pre = (lambda: os.sched_setaffinity(0, all_cpus)) if no_pin else None
            proc = subprocess.Popen(args, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, preexec_fn=pre)
            fs.pid = proc.pid
            time.sleep(0.5)
            allowed = rd(f'/proc/{proc.pid}/status').split('Cpus_allowed_list:')[-1].split()[0] if proc.poll() is None else '?'
            out, _ = proc.communicate()
            wall = time.time() - t0
            fs.stop.set()
            fs.join()
            after = thermal(cpus)
            with open(os.path.join(a.out, tag + '.txt'), 'w') as f:
                f.write(' '.join(shlex.quote(x) for x in args) + '\n' + out)
            fell = re.search(r'FALL detected at t = ([0-9.]+)', out)
            x = re.search(r'\| base \(([-0-9.]+),', out)
            stepping = 'planner mode stepping' in out
            rej = re.search(r'published (\d+), rejected (\d+)', out)
            miss = re.search(r'deadline misses (\d+), inputs dropped (\d+)', out)
            r = dict(variant=name, seed=seed, scenario=a.scenario, realtime=int(a.realtime), wall_s=f'{wall:.1f}', cpus_allowed=allowed,
                     outcome='fall' if fell else ('walk' if stepping else 'stop'), x=x.group(1) if x else '',
                     published=rej.group(1) if rej else '', rejected=rej.group(2) if rej else '',
                     deadline_misses=miss.group(1) if miss else '', inputs_dropped=miss.group(2) if miss else '')
            for k in before:
                if k.endswith('_count') or k.endswith('_ms'):
                    r[f'd_{k}'] = after[k] - before[k]
            r['temp_before'] = before.get('temp_x86_pkg_temp', '')
            r['temp_after'] = after.get('temp_x86_pkg_temp', '')
            r['load1_before'] = before['load1']
            # Thread placement: fraction of samples on P-cores (0-5 on this laptop) for the control thread and the busiest other
            # thread (the MPC worker with the serial pool).
            def pfrac(v):
                return f'{sum(c <= 5 for c in v) / len(v):.2f}' if v else ''
            others = sorted((k for k in fs.placement if k != 'main'), key=lambda k: -len(fs.placement[k]))
            r['main_on_pcore'] = pfrac(fs.placement.get('main', []))
            r['worker_on_pcore'] = pfrac(max((fs.placement[k] for k in others), key=len, default=[]))
            for c in cpus:
                s = fs.samples[c]
                r[f'cpu{c}_mhz_median'] = f'{statistics.median(s):.0f}' if s else ''
                r[f'cpu{c}_mhz_min'] = f'{min(s):.0f}' if s else ''
            rows.append(r)
            print(f"{tag:32s} {r['outcome']:4s} x {r['x']:>7s} rejected {r['rejected']:>4s} wall {wall:5.1f} s | throttle ms "
                  + ' '.join(f"cpu{c} {r[f'd_cpu{c}_throttle_ms']}" for c in cpus) + f" pkg {r['d_pkg_throttle_ms']} | temp "
                  f"{r['temp_before']}->{r['temp_after']} | MHz " + ' '.join(f"{r[f'cpu{c}_mhz_median']}" for c in cpus), flush=True)
            with open(manifest, 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)


if __name__ == '__main__':
    main()
