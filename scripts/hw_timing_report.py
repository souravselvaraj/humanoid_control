#!/usr/bin/env python3
"""Timing of one controller run over DDS, from the logs of both sides (M12, D-067).

Usage: scripts/hw_timing_report.py PREFIX [--from 1.5] [--until -0.5] [--json FILE] [--quiet]
PREFIX: the --log prefix given to both g1_dds_plant (.published.csv, .commands.csv) and g1_dds_control (.ticks.csv, .states.csv,
.wire.csv, .mpc.csv). All times are CLOCK_MONOTONIC of one computer, so they can be subtracted. The window counts from the
robot's release; a negative --until counts from the end of its states.

The control frequency is taken from the ROBOT's side: commands received against states sent. The controller's own count is
printed next to it and must agree. "Missing commands" is the share that the 0.5 % criterion judges.
"""
import argparse, json, sys
import numpy as np

STAGES = [('robot: sent after its planned time', 'planned', 'sent'), ('DDS: state sent to received', 'sent', 'received'), ('control thread: received to tick start', 'received', 'start'),
          ('control tick: start to write()', 'start', 'stamp'), ('writer: write() to taken', 'stamp', 'taken'), ('writer: certification', 'taken', 'certified'),
          ('DDS: command certified to received', 'certified', 'arrived')]


def load(path):
    with open(path) as f: names = f.readline().strip().split(',')
    conv = {i: (lambda x: int(x, 16)) for i, n in enumerate(names) if 'faults' in n}
    a = np.genfromtxt(path, delimiter=',', skip_header=1, converters=conv, dtype=None, encoding='ascii', names=names)
    return np.atleast_1d(a)


def stats(x):
    x = np.asarray(x, float)
    if not len(x): return dict(n=0)
    return dict(n=len(x), p50=float(np.percentile(x, 50)), p95=float(np.percentile(x, 95)), p99=float(np.percentile(x, 99)), p999=float(np.percentile(x, 99.9)), max=float(x.max()))


def analyse(prefix, start=1.5, until=-0.5):
    pub, com = load(prefix + '.published.csv'), load(prefix + '.commands.csv')
    tick, state, wire, mpc = (load(prefix + s) for s in ('.ticks.csv', '.states.csv', '.wire.csv', '.mpc.csv'))
    r = {}
    rel = pub[pub['t'] > 0.0]
    end = rel['t'].max() + until if until < 0 else until
    win = rel[(rel['t'] >= start) & (rel['t'] < end)]
    a, b = win['sent_ns'][0], win['sent_ns'][-1]
    # --- the robot's view: one command per state?
    c = com['receive_ns'][(com['receive_ns'] >= a) & (com['receive_ns'] < b + 2_000_000)]
    damp = com['damping'][(com['receive_ns'] >= a) & (com['receive_ns'] < b)]
    r['window_s'] = (b - a) * 1e-9
    # One command is due per 2 ms slot of the robot, whether a state was sent in it or not, and however many were. Logs from
    # before 2026-12-17 have no slot length: there one state was planned per slot.
    planned = np.unique(win['planned_ns'])
    slot_ns, tick_ns = (float(win[k][0]) if k in win.dtype.names else None for k in ('slot_ns', 'tick_ns'))
    states = int(round((planned[-1] - planned[0]) / (slot_ns or np.median(np.diff(planned))))) + 1
    r['states_sent'] = states; r['commands_received'] = len(c); r['damping_received'] = int(damp.sum())
    r['control_hz'] = len(c) / ((b - a) * 1e-9)
    r['missing_commands'] = 1.0 - len(c) / states
    gaps = np.diff(c) * 1e-6
    r['command_interval_ms'] = stats(gaps)
    r['command_gaps_over_ms'] = {str(g): int((gaps > g).sum()) for g in (3, 5, 10)}
    # --- the controller's own account of the same window
    T = tick[(tick['start_ns'] >= a) & (tick['start_ns'] < b)]
    r['own_ticks'] = len(T); r['own_skipped'] = int(T['skipped'].sum()); r['own_skipped_share'] = float(T['skipped'].sum() / max(1, len(T) + T['skipped'].sum()))
    r['counts_agree'] = bool(abs(len(T) - len(c)) <= 3)
    # --- observations: where they went
    got = state[(state['receive_ns'] >= a) & (state['receive_ns'] < b)]
    sent_ticks = set(win['robot_tick'].tolist()); got_ticks = set(got['robot_tick'].tolist())
    r['observations'] = dict(lost_on_the_way=len(sent_ticks - got_ticks - {int(win['robot_tick'][-1])}), rejected=int((got['seq'] == 0).sum()),
                             overwritten_before_use=int(np.maximum(T['new_states'].astype(int) - 1, 0).sum()), ticks_on_an_old_state=int((T['new_states'] == 0).sum()),
                             ticks_on_a_late_state=int(((T['new_states'] > 0) & (T['on_time'] == 0)).sum()))
    # --- consistency of the clocks and of the sequence state -> tick -> command
    dt, ds = np.diff(T['t']), np.diff(T['start_ns']) * 1e-6
    err = (T['t'] - T['now']) * 1e3
    tenth = max(1, len(T) // 10)
    r['consistency'] = dict(controller_time_advances=bool((dt > 0).all()), max_abs_t_minus_host_ms=float(np.abs(err).max()), t_minus_host_first_tenth_ms=float(np.median(err[:tenth])),
                            t_minus_host_last_tenth_ms=float(np.median(err[-tenth:])), shortest_time_between_ticks_ms=float(ds.min()),
                            catch_up_ticks=int(((ds < 1.0) & (T['new_states'][1:] == 0)).sum()),  # a tick right after another without a new state
                            state_never_from_the_future=bool((T['receive_ns'] <= T['start_ns']).all()), commands_numbered_without_gap=bool((np.diff(T['command'].astype(np.int64)) == 1).all()),
                            robot_clock_ppm=float(1e6 * (np.polyfit(win['robot_tick'].astype(float) - win['robot_tick'][0], (win['planned_ns'] - win['planned_ns'][0]).astype(float), 1)[0] / (1e6 * round((tick_ns or 2e6) / 1e6)) - 1)))
    # --- the way of each command, stage by stage
    sent = dict(zip(pub['robot_tick'][::-1].tolist(), zip(pub['planned_ns'][::-1].tolist(), pub['sent_ns'][::-1].tolist())))  # the first message of a tick is the one used
    W = {int(s): i for i, s in enumerate(wire['command'])}
    arrivals = com['receive_ns']
    rows = []
    for x in T:
        i = W.get(int(x['command'])); s = sent.get(int(x['robot_tick']))
        if i is None or s is None: continue
        w = wire[i]; j = np.searchsorted(arrivals, w['certified_ns'])
        if j >= len(arrivals): continue
        rows.append((s[0], x['sent_ns'], x['receive_ns'], x['start_ns'], w['stamp_ns'], w['taken_ns'], w['certified_ns'], arrivals[j], x['new_states'], x['wbc_us'], x['work_us'], x['wake_us']))
    P = np.array(rows, dtype=float); names = ['planned', 'sent', 'received', 'start', 'stamp', 'taken', 'certified', 'arrived']; col = {n: i for i, n in enumerate(names)}
    fresh = P[P[:, 8] > 0]
    r['stages_ms'] = {label: stats((fresh[:, col[y]] - fresh[:, col[x]]) * 1e-6) for label, x, y in STAGES}
    r['stages_ms']['state sent to its command received'] = stats((fresh[:, col['arrived']] - fresh[:, col['sent']]) * 1e-6)
    r['wbc_ms'] = stats(P[:, 9] * 1e-3); r['tick_ms'] = stats(P[:, 10] * 1e-3); r['wake_ms'] = stats(P[:, 11] * 1e-3)
    r['ticks_longer_than_2ms'] = int((T['work_us'] > 2000).sum())
    # --- MPC requests
    M = mpc[(mpc['request_ns'] >= a) & (mpc['request_ns'] < b)]
    d = lambda x, y: (M[y] - M[x]) * 1e-6
    r['mpc_ms'] = {'request to publication': stats(d('request_ns', 'output_published_ns')), 'waiting for the worker': stats(d('request_ns', 'worker_start_ns')),
                   'computing': stats(d('worker_start_ns', 'solve_done_ns')), 'publication to use': stats(d('output_published_ns', 'received_ns'))}
    r['mpc'] = dict(requests=len(M), over_20_ms=int((d('request_ns', 'output_published_ns') > 20).sum()), on_time=int((M['arrival'] == 0).sum()), late=int((M['arrival'] == 1).sum()),
                    expired=int((M['arrival'] == 2).sum()), superseded=int(np.maximum(np.diff(M['seq'].astype(np.int64)) - 1, 0).sum()), rejected=int((M['arrival'] == 3).sum()), request_interval_ms=stats(np.diff(M['request_ns']) * 1e-6),
                    requests_expected=int(round((b - a) / 20e6)))
    r['wbc_failures'] = int((T['wbc_ok'] == 0).sum()); r['safety_modes'] = {str(m): int((T['mode'] == m).sum()) for m in np.unique(T['mode'])}; r['disarmed_ticks'] = int((T['armed'] == 0).sum())
    # --- every delay above 2 ms: which stage, and did the thread fault or get preempted?
    ev = []
    pw = pub[(pub['sent_ns'] >= a) & (pub['sent_ns'] < b)]
    for k in np.where(pw['sent_ns'] - pw['planned_ns'] > 2e6)[0]:
        q = pw[max(0, k - 1)]; ev.append(('robot', pw['sent_ns'][k], (pw['sent_ns'][k] - pw['planned_ns'][k]) * 1e-6, pw['majflt'][k] - q['majflt'], pw['nivcsw'][k] - q['nivcsw']))
    ok = got[got['sent_ns'] > 0]
    for k in np.where(ok['receive_ns'] - ok['sent_ns'] > 2e6)[0]:
        q = ok[max(0, k - 1)]; ev.append(('state transport/receive thread', ok['receive_ns'][k], (ok['receive_ns'][k] - ok['sent_ns'][k]) * 1e-6, ok['majflt'][k] - q['majflt'], ok['nivcsw'][k] - q['nivcsw']))
    for k in range(len(T)):
        q = T[max(0, k - 1)]
        for what, v in (('control thread wake-up', T['wake_us'][k] * 1e-3), ('control tick', T['work_us'][k] * 1e-3)):
            if v > 2.0: ev.append((what, T['start_ns'][k], v, T['majflt'][k] - q['majflt'], T['nivcsw'][k] - q['nivcsw']))
    w = wire[(wire['stamp_ns'] >= a) & (wire['stamp_ns'] < b)]
    for k in np.where(w['sent_ns'] - w['stamp_ns'] > 2e6)[0]:
        q = w[max(0, k - 1)]; ev.append(('writer thread', w['sent_ns'][k], (w['sent_ns'][k] - w['stamp_ns'][k]) * 1e-6, w['majflt'][k] - q['majflt'], w['nivcsw'][k] - q['nivcsw']))
    r['delays_over_2ms'] = [dict(where=e[0], t=float((e[1] - rel['sent_ns'][0]) * 1e-9), ms=float(e[2]), major_faults=int(e[3]), preemptions=int(e[4])) for e in sorted(ev, key=lambda e: e[1])]
    return r


def show(r):
    f = lambda s: f"P50 {s['p50']:7.3f}  P95 {s['p95']:7.3f}  P99 {s['p99']:7.3f}  P99.9 {s['p999']:7.3f}  max {s['max']:7.3f}" if s['n'] else 'no samples'
    print(f"window {r['window_s']:.1f} s | ROBOT'S COUNT: {r['states_sent']} states due, {r['commands_received']} commands received = {r['control_hz']:.2f} Hz, missing {100 * r['missing_commands']:.3f} % "
          f"| controller's own: {r['own_ticks']} ticks, skipped {100 * r['own_skipped_share']:.3f} % | {'agree' if r['counts_agree'] else 'DISAGREE'}")
    print('command gaps longer than 3 / 5 / 10 ms:', ' / '.join(str(v) for v in r['command_gaps_over_ms'].values()), '| observations:', ', '.join(f"{k.replace('_', ' ')} {v}" for k, v in r['observations'].items()))
    print('consistency:', ', '.join(f"{k.replace('_', ' ')} {v if isinstance(v, (bool, int)) else format(v, '.3f')}" for k, v in r['consistency'].items()))
    print('interval between commands at the robot [ms]     ', f(r['command_interval_ms']))
    for k, v in r['stages_ms'].items(): print(f'{k:48s}', f(v))
    print(f"{'wake-up delay of the control thread':48s}", f(r['wake_ms'])); print(f"{'control tick (estimator, WBC, supervisor)':48s}", f(r['tick_ms'])); print(f"{'  of it the WBC':48s}", f(r['wbc_ms']))
    for k, v in r['mpc_ms'].items(): print(f"{'MPC, ' + k:48s}", f(v))
    m = r['mpc']; print(f"MPC requests {m['requests']} of {m['requests_expected']} expected, over 20 ms {m['over_20_ms']}, on time {m['on_time']}, late {m['late']}, expired {m['expired']}, rejected {m['rejected']}, superseded while the worker was busy {m['superseded']}")
    print(f"ticks longer than 2 ms {r['ticks_longer_than_2ms']} | WBC failures {r['wbc_failures']} | ticks per safety mode {r['safety_modes']} (0 nominal, 1 degraded, 2 hold, 3 damping) | disarmed ticks {r['disarmed_ticks']} | damping commands {r['damping_received']}")
    e = r['delays_over_2ms']
    by = {}
    for x in e: by.setdefault(x['where'], []).append(x)
    print('delays over 2 ms by origin:', '; '.join(f"{k} {len(v)} (longest {max(x['ms'] for x in v):.1f} ms, with major page faults {sum(x['major_faults'] > 0 for x in v)}, preempted {sum(x['preemptions'] > 0 for x in v)})" for k, v in by.items()) or 'none')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('prefix'); ap.add_argument('--from', dest='start', type=float, default=1.5, help='after the MPC cold start at 1.0 s (about 0.1 s, the robot stands)'); ap.add_argument('--until', type=float, default=-0.5)
    ap.add_argument('--json'); ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args()
    r = analyse(a.prefix, a.start, a.until)
    if a.json: json.dump(r, open(a.json, 'w'), indent=1)
    if not a.quiet: show(r)
