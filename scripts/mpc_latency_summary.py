#!/usr/bin/env python3
"""Per-arm summary of a latency protocol directory (scripts/mpc_latency_protocol.py output; D-053).

For each variant: outcomes (walk / stop / fall), rejected plans, rejection bursts (>= 3 consecutive), pooled
request-to-publication latency over all seeds (P50 / P95 / P99 / P99.9 / max, steady state: cold start excluded),
requests over the deadline, walking and transition tags, policy arrival classes (realtime), and the thermal record
(throttle time on the measured CPUs, median frequency of the control CPU).
Usage: scripts/mpc_latency_summary.py DIR [--deadline-us 20000] [--key req_to_pub_us]
"""
import argparse, csv, glob, os, statistics, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mpc_timing_report import load, pct, f  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--deadline-us', type=float, default=20000.0)
    ap.add_argument('--key', default='req_to_pub_us')
    a = ap.parse_args()
    runs = list(csv.DictReader(open(os.path.join(a.dir, 'runs.csv'))))
    variants = list(dict.fromkeys(r['variant'] for r in runs))
    print(f"{'arm':12s} {'walk/stop/fall':>14s} {'rej':>4s} {'bursts':>6s} | {'P50':>6s} {'P95':>6s} {'P99':>6s} {'P99.9':>6s} {'max':>6s} ms "
          f"| >{a.deadline_us/1e3:.0f}ms | walk P99 | trans P99 | arrivals on/late/exp | throttle ms (max) | MHz")
    for v in variants:
        rr = [r for r in runs if r['variant'] == v]
        files = sorted(glob.glob(os.path.join(a.dir, f'{v}_*.csv')))
        reqs, _ = load(files)
        warm = [r for r in reqs if r['cold'] != '1']
        lat = [f(r, a.key) for r in warm]
        walk = [f(r, a.key) for r in warm if r['horizon_swing'] == '1']
        trans = [f(r, a.key) for r in warm if r['transition_near'] == '1']
        bursts, run_ = 0, 0
        for fname in files:  # bursts per file
            run_ = 0
            for r in [x for x in reqs if x['file'] == fname and x['cold'] != '1']:
                if r['published'] == '0':
                    run_ += 1
                else:
                    bursts += run_ >= 3
                    run_ = 0
            bursts += run_ >= 3
        oc = {o: sum(r['outcome'] == o for r in rr) for o in ('walk', 'stop', 'fall')}
        rej = sum(int(r['rejected'] or 0) for r in rr)
        miss = sum(x > a.deadline_us for x in lat)
        arr = [x.get('arrival', '') for x in warm]
        thr_keys = [k for k in rr[0] if k.startswith('d_cpu') and k.endswith('_throttle_ms')]
        thr = max((int(r[k]) for r in rr for k in thr_keys), default=0)
        mhz_key = next((k for k in rr[0] if k.endswith('_mhz_median')), None)
        mhz = statistics.median(float(r[mhz_key]) for r in rr if r[mhz_key]) if mhz_key else float('nan')
        print(f"{v:12s} {oc['walk']:4d}/{oc['stop']:d}/{oc['fall']:d}       {rej:4d} {bursts:6d} | {pct(lat, .5)/1e3:6.2f} {pct(lat, .95)/1e3:6.2f} "
              f"{pct(lat, .99)/1e3:6.2f} {pct(lat, .999)/1e3:6.2f} {max(lat)/1e3:6.2f}    | {miss:4d} ({100*miss/max(1, len(lat)):.2f} %) | "
              f"{pct(walk, .99)/1e3:6.2f} | {pct(trans, .99)/1e3:6.2f} | {arr.count('on_time')}/{arr.count('late')}/{arr.count('expired')} | "
              f"{thr:5d} | {mhz:.0f}")


if __name__ == '__main__':
    main()
