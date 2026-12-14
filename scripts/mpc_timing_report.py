#!/usr/bin/env python3
"""MPC request timing report (D-053) from g1_mpc_sim --mpc-timing-csv files.

Rows of kind 'req' (one per MPC request collected by the control thread) carry the phase times of CentroidalMpc and the
request path stamps (monotonic wall clock); rows of kind 'act' carry policy activations (activation age = activation -
request start). Several files are pooled (P99.9 needs many requests: one 60 s run has about 3000).

Tags: cold (the first, cold-start request; reported separately), standing (no swing stage in the horizon), walking (a
swing stage in the horizon), transition (a contact mode of stages 0..2 changed against the warm start), rejected,
burst (rejected requests in runs of >= 3 consecutive rejections, and the request that ends such a run), reseeded.

Usage: scripts/mpc_timing_report.py FILE.csv [FILE.csv ...] [--deadline-us 20000] [--phases] [--by-tag]
"""
import argparse, csv, math, sys

PHASES = ['measured_state', 'shift', 'plan_sampling', 'reference_inputs', 'ocp_config', 'eval_derivatives', 'eval_values', 'linearize',
          'qp_project', 'qp_recreate', 'qp_pack', 'qp_solve', 'qp_unpack', 'qp_recover', 'qp_scale', 'qp_check', 'line_search',
          'residuals', 'sqp_logging', 'gate', 'policy_copy']


def pct(v, p):
    if not v:
        return float('nan')
    s = sorted(v)
    return s[min(len(s) - 1, int(p * len(s)))]


def load(paths):
    reqs, acts = [], []
    for path in paths:
        with open(path) as f:
            rows = list(csv.DictReader(f))
        run = [r for r in rows if r['kind'] == 'req']
        # rejection bursts within this run
        streak = []
        for r in run:
            r['file'] = path
            r['burst'] = False
            if r['published'] == '0':
                streak.append(r)
            else:
                if len(streak) >= 3:
                    for x in streak:
                        x['burst'] = True
                    r['burst_end'] = True
                streak = []
        if len(streak) >= 3:
            for x in streak:
                x['burst'] = True
        reqs += run
        header = list(rows[0].keys()) if rows else []
        for r in rows:
            if r['kind'] == 'act':
                # the activation age is the last non-empty field of the row
                vals = [r[h] for h in header if r.get(h) not in (None, '')]
                acts.append(dict(file=path, t=float(r['t']), seq=int(r['seq']), age_us=float(vals[-1])))
    return reqs, acts


def f(r, k):
    v = r.get(k, '')
    return float(v) if v not in ('', None) else float('nan')


def summary(name, v, deadline=None):
    if not v:
        return f'{name:28s} n 0'
    s = f'{name:28s} n {len(v):6d}  P50 {pct(v, .5)/1e3:6.2f}  P95 {pct(v, .95)/1e3:6.2f}  P99 {pct(v, .99)/1e3:6.2f}  ' \
        f'P99.9 {pct(v, .999)/1e3:6.2f}  max {max(v)/1e3:6.2f} ms'
    if deadline:
        miss = sum(x > deadline for x in v)
        s += f'  > {deadline/1e3:.0f} ms: {miss} ({100*miss/len(v):.2f} %)'
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('files', nargs='+')
    ap.add_argument('--deadline-us', type=float, default=20000.0)
    ap.add_argument('--phases', action='store_true', help='phase breakdown (median request vs requests above P95)')
    ap.add_argument('--by-tag', action='store_true')
    a = ap.parse_args()
    reqs, acts = load(a.files)
    cold = [r for r in reqs if r['cold'] == '1']
    warm = [r for r in reqs if r['cold'] != '1']
    print(f'{len(a.files)} file(s): {len(reqs)} requests ({len(cold)} cold), {len(acts)} activations')
    for key, label in [('mpc_total', 'MPC compute (update())'), ('compute_us', 'worker compute'), ('req_to_pub_us', 'request -> publication'),
                       ('queue_us', 'scheduling (queue) delay'), ('arrival_us', 'request -> receipt (RT)')]:
        print(summary(label + ', steady', [f(r, key) for r in warm if not math.isnan(f(r, key))], a.deadline_us if key in ('req_to_pub_us', 'arrival_us', 'mpc_total') else None))
    print(summary('MPC compute, cold start', [f(r, 'mpc_total') for r in cold]))
    if acts:
        print(summary('activation age', [x['age_us'] for x in acts]))
    if a.by_tag:
        tags = {
            'standing': lambda r: r['horizon_swing'] == '0',
            'walking': lambda r: r['horizon_swing'] == '1',
            'transition (stages 0..2)': lambda r: r['transition_near'] == '1',
            'rejected': lambda r: r['published'] == '0',
            'in burst (>= 3 rejected)': lambda r: r['burst'],
            'reseeded': lambda r: r['reseeded'] == '1',
            'adaptive extra iteration': lambda r: r['extra'] not in ('0', ''),
        }
        for name, pred in tags.items():
            sel = [r for r in warm if pred(r)]
            print(summary('  ' + name, [f(r, 'mpc_total') for r in sel], a.deadline_us))
    n_pub = sum(r['published'] == '1' for r in warm)
    print(f'published {n_pub} / {len(warm)} steady requests; rejected by reason: ' +
          ', '.join(f'{k} {v}' for k, v in sorted({r["reason"]: sum(x["reason"] == r["reason"] for x in warm if x["published"] == "0") for r in warm if r["published"] == "0"}.items())))
    if a.phases and warm:
        tot = [f(r, 'mpc_total') for r in warm]
        p50, p95 = pct(tot, .5), pct(tot, .95)
        mid = [r for r in warm if abs(f(r, 'mpc_total') - p50) <= 0.1 * p50]
        slow = [r for r in warm if f(r, 'mpc_total') >= p95]
        print(f'\nphase means [us]: requests within 10 % of the median ({len(mid)}) | requests >= P95 ({len(slow)})')
        for ph in PHASES + ['sqp_total', 'mpc_total', 'qp_iterations', 'deriv_passes', 'value_passes', 'gate_passes', 'sqp_calls',
                            'it0_us', 'it1_us', 'it2_us', 'it0_qp', 'it1_qp', 'it2_qp', 'it0_qpsolve', 'it1_qpsolve', 'it2_qpsolve']:
            m1 = sum(f(r, ph) for r in mid) / max(1, len(mid))
            m2 = sum(f(r, ph) for r in slow) / max(1, len(slow))
            print(f'  {ph:18s} {m1:9.1f} | {m2:9.1f}')


if __name__ == '__main__':
    sys.exit(main())
