#!/usr/bin/env python3
"""Walking-stability study (D-058, D-060): how estimation errors enter the estimator - MPC - WBC loop, at 0.1-0.4 m/s.

One binary and one configuration directory for every arm; the only difference between arms is what the subcommand varies
(plus --extra, which applies to all). Lockstep, so results are deterministic per seed and timing plays no role.

  boundary    largest constant (or sine/noise/stance-locked/delay) state error, injected into the true state, that still walks
              for --duration with every onset; per axis, speed and consumer
  replay      the EKF's error recorded along the true-state trajectory (--mix all), replayed open-loop on the true state:
              does the error alone explain a fall, or is the loop through the estimator needed?
  substitute  EKF in the loop, true values for chosen channels, for EVERY consumer (a substitution for one consumer only
              makes the MPC and the WBC disagree about the state: that is a different experiment, see D-058)
  seeds       outcome per seed for named variants (--variant "NAME=--set a=b ...")
  cop         lateral centre of pressure in single support: planned, commanded, plant; DCM error against the footstep plan

Usage: scripts/walk_study.py OUT SUBCOMMAND [--bin PATH] [--config-dir DIR] [--speeds 0.2,0.3,0.4] [--seeds 3-12] [--rti 2]
                             [--duration 20] [--jobs 12] [--extra "ARGS"] ...
Sensor noise: the robustness 'sensor' axis (twice the nominal noise, biases drawn per seed); --clean for none.
"""
import argparse, concurrent.futures as cf, csv, os, re, shlex, subprocess

import sweep_jobs

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GAITS = {0.1: {}, 0.2: dict(max_step=0.20, t_swing=0.5, t_double=0.5), 0.3: dict(max_step=0.20, t_swing=0.4, t_double=0.25),
         0.4: dict(max_step=0.25, t_swing=0.4, t_double=0.2), 0.5: dict(max_step=0.30, t_swing=0.4, t_double=0.2)}  # D-056, D-066
SENSOR = dict(noise_q=0.002, noise_dq=0.04, noise_gyro=0.01, noise_accel=0.1, noise_orientation=0.004, bias_q=0.002, bias_gyro=0.005,
              bias_accel=0.05, bias_orientation=0.005)
LADDER = dict(angle=[2, 5, 10, 15, 20, 30, 40, 60, 80, 120], velocity=[5, 10, 20, 30, 50, 75, 100, 150, 200], delay=[2, 4, 6, 10, 14, 20, 30, 40, 60, 80])
ALL_AXES = 'roll,pitch,vx,vy,vz,wx,wy,wz'


def seeds_of(s):
    out = []
    for part in s.split(','):
        a, _, b = part.partition('-')
        out += list(range(int(a), int(b or a) + 1))
    return out


class Study:
    def __init__(self, a):
        self.a = a
        self.noise = [] if a.clean else sum((['--set', f'simulation.{k}={v}'] for k, v in SENSOR.items()), [])

    def run(self, v, seed, extra=()):
        a = self.a
        args = [a.bin, '--gait', 'walk', '--vx', str(v), '--duration', str(a.duration), '--config', f'{a.config_dir}/simulation.conf',
                '--wbc-config', f'{a.config_dir}/wbc_weighted.conf', '--mpc-config', f'{a.config_dir}/mpc.conf',
                '--set', f'mpc.iterations={a.rti}', '--set', f'simulation.seed={seed}']
        for k, x in GAITS[v].items():
            args += ['--set', f'gait.{k}={x}']
        args += shlex.split(a.extra) + list(extra)
        p = subprocess.run(args, cwd=ROOT, capture_output=True, text=True)
        g = lambda pat: (re.search(pat, p.stdout).group(1) if re.search(pat, p.stdout) else '')
        if not g(r'\| base \(([-0-9.]+)'):
            raise RuntimeError(f'run failed: {" ".join(args)}\n{p.stderr[-500:]}')
        fall, mode, x = g(r'FALL detected at t = ([0-9.]+)'), g(r'safety: mode (\w+)') or 'off', float(g(r'\| base \(([-0-9.]+)'))
        walked = not fall and mode in ('nominal', 'off') and 'planner mode stepping' in p.stdout
        return dict(outcome='fall' if fall else ('walk' if walked else 'stop'), t_fall=fall, x=x, rejected=int(g(r'rejected (\d+)') or 0),
                    mode=mode, steps=g(r'steps (\d+)'), wbc_failures=g(r'wbc: failures (\d+)'))

    def map(self, jobs, f):
        with cf.ThreadPoolExecutor(self.a.jobs) as ex:
            return list(ex.map(f, jobs))

    def save(self, name, rows):
        os.makedirs(self.a.out, exist_ok=True)
        with open(f'{self.a.out}/{name}.csv', 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

    # ---- subcommands -------------------------------------------------------------------------------------------------------
    def boundary(self):
        a = self.a
        def one(c):
            v, axis, sign = c
            ladder = LADDER['delay'] if a.kind == 'delay' else LADDER['angle' if axis in ('roll', 'pitch') else 'velocity']
            ok, bad = 0, None
            for mag in ladder:
                amp, par = (0.0, 1e-3 * mag) if a.kind == 'delay' else (sign * 1e-3 * mag, a.param)
                n = sum(self.run(v, 3 + i, ['--err', axis, a.kind, str(amp), str(par), '--err-into', a.into, '--err-window', str(on), '0.5', '1e9'])
                        ['outcome'] == 'walk' for i, on in enumerate((1.0, 1.35, 1.7)))
                if n < 3:
                    bad = (mag, n)
                    break
                ok = mag
            return dict(speed=v, axis=axis, sign=sign, kind=a.kind, param=a.param, into=a.into, walks_up_to=ok, first_failure=bad[0] if bad else '',
                        walks_at_failure=bad[1] if bad else '')
        signs = (1, -1) if a.kind in ('bias', 'stance') else (1,)
        rows = self.map([(v, x, s) for v in a.speeds for x in a.axes.split(',') for s in signs], one)
        self.save(f'boundary_{a.kind}_{a.into.replace(",", "+")}', rows)
        unit = 'ms' if a.kind == 'delay' else 'mrad | mm/s'
        for r in rows:
            print(f"{r['speed']} m/s {r['kind']:6s} {r['axis']:5s} {'+' if r['sign'] > 0 else '-'} into {r['into']:8s}: walks up to {r['walks_up_to']:4d}, "
                  f"first failure {r['first_failure'] or 'none'} ({r['walks_at_failure'] or 0}/3 walk) [{unit}]")

    def replay(self):
        a = self.a
        rec = f'{a.out}/recorded_errors'; os.makedirs(rec, exist_ok=True)
        path = lambda v, s: f'{rec}/v{v}_s{s}.csv'
        jobs = [(v, s) for v in a.speeds for s in a.seeds]
        self.map(jobs, lambda j: self.run(*j, ['--estimator', 'ekf', '--mix', 'all', '--est-error-csv', path(*j)] + self.noise))
        arms = [('none (encoder noise only)', None), (ALL_AXES, 'all'), ('roll,pitch', 'all'), ('vx,vy,vz', 'all'), ('roll,pitch', 'mpc'), ('roll,pitch', 'wbc')]
        run = lambda j: self.run(j[0], j[1], self.noise + ['--err-joints'] + ([] if j[3] is None else
                                 ['--err-replay', path(j[0], j[1]), j[2], '1', '0', '--err-into', j[3]]))
        full = [(v, s, ax, into) for ax, into in arms for v, s in jobs]
        rows = [dict(speed=j[0], seed=j[1], axes=j[2], into=j[3] or '-', **r) for j, r in zip(full, self.map(full, run))]
        self.save('replay', rows)
        self.table(rows, ('speed', 'axes', 'into'))

    def substitute(self):
        arms = self.a.channels.split(';')
        jobs = [(v, c, s) for v in self.a.speeds for c in arms for s in self.a.seeds]
        rows = [dict(speed=j[0], true_channels=j[1], seed=j[2], **r) for j, r in
                zip(jobs, self.map(jobs, lambda j: self.run(j[0], j[2], ['--estimator', 'ekf'] + self.noise + (['--mix', j[1]] if j[1] != 'none' else []))))]
        self.save('substitute', rows)
        self.table(rows, ('speed', 'true_channels'))

    def seeds(self):
        variants = [(n, shlex.split(x)) for n, _, x in (v.partition('=') for v in self.a.variant)]
        jobs = [(v, n, x, s) for v in self.a.speeds for n, x in variants for s in self.a.seeds]
        rows = [dict(speed=j[0], variant=j[1], seed=j[3], **r) for j, r in
                zip(jobs, self.map(jobs, lambda j: self.run(j[0], j[3], ['--estimator', 'ekf'] + self.noise + j[2])))]
        self.save('seeds', rows)
        self.table(rows, ('speed', 'variant'))

    def cop(self):
        import numpy as np
        os.makedirs(self.a.out, exist_ok=True)
        for v in self.a.speeds:
            f = f'{self.a.out}/cop_v{v}.csv'
            r = self.run(v, 3, ['--diag-csv', f])
            h = open(f).readline().strip().split(',')
            d = np.genfromtxt(f, delimiter=',', skip_header=1, invalid_raise=False)
            d = d[d[:, 0] > 5]
            g = lambda n: d[:, h.index(n)]
            left, right = (g('contact_l') > 0) & (g('contact_r') == 0), (g('contact_r') > 0) & (g('contact_l') == 0)
            inward = lambda n: 1e3 * np.r_[g(f'{n}_copy_l')[left], -g(f'{n}_copy_r')[right]]  # negative: toward the other foot
            q = lambda x: '[' + ' '.join(f'{y:+5.1f}' for y in np.nanpercentile(x, [10, 50, 90])) + ']'
            edge = lambda x: np.nanmean(np.abs(x) > 20.5)
            plan, cmd, plant = inward('pol'), inward('wbc'), inward('gt')
            xi = 1e3 * np.r_[g('true_xi_ey')[left], -g('true_xi_ey')[right]]
            print(f"{v} m/s {r['outcome']}: single-support CoP_y [mm] P10/50/90 plan {q(plan)} (at the edge {edge(plan):.0%}) | WBC {q(cmd)} ({edge(cmd):.0%}) | "
                  f"plant {q(plant)} | DCM error (inward < 0) {q(xi)}")

    @staticmethod
    def table(rows, keys):
        groups = {}
        for r in rows:
            groups.setdefault(tuple(r[k] for k in keys), []).append(r)
        for k, rs in groups.items():
            n = lambda o: sum(r['outcome'] == o for r in rs)
            print(f"{' | '.join(str(x) for x in k):60s} walk {n('walk'):3d} stop {n('stop'):3d} fall {n('fall'):3d} of {len(rs)} | rejected plans "
                  f"{sum(r['rejected'] for r in rs)} | falls at {[float(r['t_fall']) for r in rs if r['t_fall']][:10]}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out'); p.add_argument('subcommand', choices=['boundary', 'replay', 'substitute', 'seeds', 'cop'])
    p.add_argument('--bin', default=f'{ROOT}/build/release/apps/g1_mpc_sim')
    p.add_argument('--config-dir', default=f'{ROOT}/humanoid_examples/humanoid_g1/config')
    p.add_argument('--speeds', default='0.2,0.3,0.4'); p.add_argument('--seeds', default='3-12'); p.add_argument('--rti', type=int, default=2)
    p.add_argument('--duration', type=float, default=20.0); p.add_argument('--jobs', type=int, default=12); p.add_argument('--extra', default='')
    p.add_argument('--clean', action='store_true', help='no sensor noise or biases')
    p.add_argument('--axes', default='roll,pitch,vx,vy'); p.add_argument('--kind', default='bias', choices=['bias', 'sine', 'noise', 'stance', 'delay'])
    p.add_argument('--param', type=float, default=0.0, help='sine: Hz; noise: hold time [s]; stance: smoothing [s]')
    p.add_argument('--into', default='all', help='all, or a comma list of wbc, mpc, contact')
    p.add_argument('--channels', default='none;tilt;vel;tilt,vel;yaw;omega;joints', help='substitute: semicolon-separated channel lists')
    p.add_argument('--variant', action='append', default=[], help='seeds: NAME=ARGS (repeatable)')
    a = p.parse_args()
    sweep_jobs.yield_to_desktop()
    a.jobs = sweep_jobs.limit(a.jobs)
    a.speeds = [float(x) for x in a.speeds.split(',')]
    a.seeds = seeds_of(a.seeds)
    getattr(Study(a), a.subcommand)()


if __name__ == '__main__':
    main()
