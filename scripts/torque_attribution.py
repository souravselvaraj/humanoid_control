#!/usr/bin/env python3
"""Why a plan's joint torque prediction differs from the WBC's torque (D-064). Input: the logs of
g1_mpc_sim --torque-attribution PREFIX. Usage: scripts/torque_attribution.py PREFIX [PREFIX ...] [--stages 1,2,5,10]

For plan n (state at t0) and stage k the prediction is compared with the WBC's torque in the window [t0 + k dt, t0 + (k+1) dt),
averaged over its ticks. All comparisons are per joint and signed, scaled by the joint's effort limit, over the twelve leg
joints (the arms are held). The error splits exactly (see apps/torque_attribution.hpp):
    feedback | state deviation | contact wrench choice | accelerations not given | remaining model | replanning
Shares: cov(term, error) / var(error), which add up to 1. "Skill" = 1 - mean square error / variance of the torque (1: perfect,
0: no better than the mean, negative: worse). Correlation alone hides gain and offset errors.
"""
import argparse, csv
import numpy as np

DT, TICK = 0.02, 0.002


def load(prefix):
    eff = np.array([float(r[1]) for r in csv.reader(open(prefix + '_effort.csv'))])
    names = [r[0] for r in csv.reader(open(prefix + '_effort.csv'))]
    leg = [i for i, n in enumerate(names) if any(x in n for x in ('hip', 'knee', 'ankle'))]
    hp = open(prefix + '_plans.csv').readline().strip().split(',')
    plans = {}
    with open(prefix + '_plans.csv') as f:
        next(f)
        for line in f:
            x = line.rstrip('\n').split(',')
            p = plans.setdefault((x[1], round(float(x[0]), 3)), {})
            p[int(x[2])] = (int(x[3]), int(x[4]), np.array(x[6:], float)[leg] / eff[leg])
    t = np.genfromtxt(prefix + '_ticks.csv', delimiter=',', skip_header=1)
    n = len(names)
    g = lambda i: t[:, 7 + i * n:7 + (i + 1) * n][:, leg] / eff[leg]
    return dict(t=t[:, 0], t0=np.round(t[:, 1], 3), cl=t[:, 2] > 0, cr=t[:, 3] > 0, good=(t[:, 5] > 0) & (t[:, 6] > 0), wbc=g(0), ff=g(1), ref=g(2), lam=g(3), acc=g(4),
                plans=plans, legs=[names[i] for i in leg])


def samples(d, model, k, shift=0, every=False):
    """Per (plan, stage k): window means of the WBC variants, the prediction, the plan in force, contact phase, distance to a contact change.
    Windows in which an auxiliary solution (plan wrenches enforced, accelerations given) failed are left out unless every:
    the split needs them, but which windows they are depends on the controller, so controllers must be compared on all."""
    tick = np.round(d['t'] / TICK).astype(int)
    index = {x: i for i, x in enumerate(tick)}
    change = np.where(np.diff(d['cl'].astype(int)) | np.diff(d['cr'].astype(int)))[0] + 1
    tc = d['t'][change] if len(change) else np.array([-1e9])
    out = []
    for (m, t0), p in d['plans'].items():
        if m != model or k not in p:
            continue
        a = int(round((t0 + k * DT) / TICK)) + shift
        idx = [index.get(a + j) for j in range(10)]
        if any(i is None for i in idx):
            continue
        idx = np.array(idx)
        if not every and not d['good'][idx].all():
            continue
        force = []
        for i in idx:  # the policy in force at this tick, at its own stage
            q = d['plans'].get((model, d['t0'][i]))
            s = int((d['t'][i] - d['t0'][i]) / DT + 1e-6)
            if q is None or s not in q:
                break
            force.append(q[s][2])
        if len(force) < 10:
            continue
        sl, sr, pred = p[k]
        cl, cr = d['cl'][idx], d['cr'][idx]
        mid = d['t'][idx].mean()
        out.append((t0, d['wbc'][idx].mean(0), d['ff'][idx].mean(0), d['ref'][idx].mean(0), d['lam'][idx].mean(0), d['acc'][idx].mean(0), np.mean(force, 0), pred, d['wbc'][idx[0]],
                    bool((cl == sl).all() and (cr == sr).all()), bool(sl and sr), np.min(np.abs(tc - mid))))
    f = lambda i: np.array([o[i] for o in out])
    return dict(wbc=f(1), ff=f(2), ref=f(3), lam=f(4), acc=f(5), force=f(6), pred=f(7), first=f(8), match=f(9), double=f(10), far=f(11))


def corr(a, b):
    """Mean over joints of the correlation; joints weighted by their torque variance."""
    va = a.var(0)
    c = [np.corrcoef(a[:, j], b[:, j])[0, 1] if va[j] > 0 and b[:, j].std() > 0 else 0.0 for j in range(a.shape[1])]
    return float(np.average(c, weights=va))


def skill(y, x):
    return 1.0 - ((y - x) ** 2).mean() / y.var(0).mean()


def rms(x):
    return float(np.sqrt((x ** 2).mean()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('prefix', nargs='+'); ap.add_argument('--stages', default='1,2,5,10')
    a = ap.parse_args()
    for prefix in a.prefix:
        d = load(prefix)
        print(f'\n===== {prefix}')
        for k in map(int, a.stages.split(',')):  # comparable between controllers
            x = samples(d, 'fd', k, every=True)
            print(f"all windows, stage {k}: n {len(x['wbc'])} corr {corr(x['wbc'], x['pred']):.3f} skill {skill(x['wbc'], x['pred']):+.3f} rms {100 * rms(x['wbc'] - x['pred']):.2f} %")
        s = samples(d, 'fd', 1)
        old_a, old_b = np.abs(s['first']).max(1), np.abs(s['pred']).max(1)
        print(f"first metric (largest |ratio| over the joints, one tick): corr {np.corrcoef(old_a, old_b)[0, 1]:.2f} | same data, per joint and signed: corr "
              f"{corr(s['first'], s['pred']):.2f}, window mean instead of one tick: {corr(s['wbc'], s['pred']):.2f}")
        print('acceleration model (stage 1, window means):  ' + ' | '.join(
            f"{m}: corr {corr(x['wbc'], x['pred']):.2f} skill {skill(x['wbc'], x['pred']):+.2f} rms {100 * rms(x['wbc'] - x['pred']):.1f} %"
            for m, x in ((m, samples(d, m, 1)) for m in ('fd', 'bal', 'bal0'))))
        best = max(('fd', 'bal', 'bal0'), key=lambda m: skill(*(lambda x: (x['wbc'], x['pred']))(samples(d, m, 1))))
        lags = list(range(-15, 16, 1))
        c = []
        for L in lags:
            x = samples(d, best, 1, L)
            c.append(skill(x['wbc'], x['pred']))
        i = int(np.argmax(c))
        z = samples(d, best, 1)
        chain = [('the WBC', 'wbc'), ('... without feedback', 'ff'), ('... at the policy state', 'ref'), ('... with the plan\'s wrenches', 'lam'), ('... and accelerations', 'acc')]
        print('the plan in force against: ' + ' | '.join(f"{n} corr {corr(z[k], z['force']):.2f} rms {100 * rms(z[k] - z['force']):.1f} %" for n, k in chain))
        print(f'timing (model {best}): best lag {2 * lags[i]:+d} ms (skill {c[i]:+.2f} against {c[lags.index(0)]:+.2f} at 0)')
        for k in map(int, a.stages.split(',')):
            x = samples(d, best, k)
            parts = [('feedback', x['wbc'] - x['ff']), ('state deviation', x['ff'] - x['ref']), ('wrench choice', x['ref'] - x['lam']),
                     ('accelerations', x['lam'] - x['acc']), ('model', x['acc'] - x['force']),
                     ('replanning', x['force'] - x['pred'])]
            e = x['wbc'] - x['pred']
            assert np.allclose(sum(p for _, p in parts), e)
            print(f'-- stage {k} ({1e3 * (k + 0.5) * DT:.0f} ms ahead), {len(e)} windows: corr {corr(x["wbc"], x["pred"]):.2f}, skill {skill(x["wbc"], x["pred"]):+.2f}, '
                  f'error rms {100 * rms(e):.1f} % of the limit')
            sel = {'all': np.ones(len(e), bool), 'double support, > 30 ms from a change': x['double'] & (x['far'] > 0.03) & x['match'],
                   'single support, > 30 ms from a change': ~x['double'] & (x['far'] > 0.03) & x['match'], 'within 30 ms of a contact change': x['far'] <= 0.03,
                   'planned contact mode differs from the actual': ~x['match']}
            total = (e ** 2).sum()
            for name, m in sel.items():
                if m.sum() < 20:
                    print(f'     {name:46s} n {int(m.sum())}')
                    continue
                ee = e[m] - e[m].mean(0)
                var = (ee ** 2).sum()
                share = ', '.join(f'{n} {((p[m] - p[m].mean(0)) * ee).sum() / var:+.2f}' for n, p in parts)
                print(f'     {name:46s} n {int(m.sum()):4d}  corr {corr(x["wbc"][m], x["pred"][m]):+.2f}  rms {100 * rms(e[m]):4.1f} %  {100 * (e[m] ** 2).sum() / total:3.0f} % of the '
                      f'squared error | shares: {share}')
        x = samples(d, best, 1)
        e = x['wbc'] - x['pred']
        worst = np.argsort(-(e ** 2).mean(0))[:5]
        print('   joints with the largest error (stage 1): ' + ', '.join(f"{d['legs'][j].replace('_joint', '')} {100 * rms(e[:, j]):.1f} %" for j in worst))


if __name__ == '__main__':
    main()
