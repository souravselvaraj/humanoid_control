#!/usr/bin/env python3
"""Offline evaluation of raw recordings of g1_hw_observe (docs/HARDWARE_READONLY.md): stream and gaps, noise at rest, IMU axes and
consistency, joints that moved. Usage: scripts/readonly_report.py FILE.raw [FILE.raw ...]
       scripts/readonly_report.py --expect forward|left|turn_left FILE.raw    (one movement by hand; exit code 0 if it was that one)
Quaternion (w, x, y, z), base in world; gyro and accelerometer in base axes (x forward, y left, z up)."""
import os, re, sys
import numpy as np

IMU = np.dtype([('q', '<f4', 4), ('g', '<f4', 3), ('a', '<f4', 3), ('rpy', '<f4', 3), ('T', '<i2'), ('p', 'u1', 2)])
MOT = np.dtype([('mode', 'u1'), ('p', 'u1', 3), ('q', '<f4'), ('dq', '<f4'), ('ddq', '<f4'), ('tau', '<f4'), ('T', '<i2', 2), ('vol', '<f4'), ('sensor', '<u4', 2), ('ms', '<u4'), ('r', '<u4', 4)])
STATE = np.dtype([('version', '<u4', 2), ('mode_pr', 'u1'), ('mode_machine', 'u1'), ('p', 'u1', 2), ('tick', '<u4'), ('imu', IMU), ('m', MOT, 35), ('remote', 'u1', 40), ('reserve', '<u4', 4), ('crc', '<u4')])
SLOTS = [*range(13), *range(15, 20), *range(22, 27)]
NAMES = {int(s): n[:-6] for n, s in re.findall(r'\{"(\w+_joint)", (\d+)\}', open(__file__.replace('scripts/readonly_report.py', 'humanoid_hw/src/wire.cpp')).read())}


def read(path):
    assert open(path, 'rb').read(8) == b'HCLOWST1' and STATE.itemsize == 2092, path
    rec = np.dtype([('ns', '<i8'), ('s', STATE)]); n = (os.path.getsize(path) - 8) // rec.itemsize
    return np.memmap(path, rec, 'r', 8, (n,))  # ten minutes are 1.3 GB


def rot(Q):
    w, x, y, z = Q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1), np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def report(path):
    d = read(path); s = d['s']; t = (d['ns'] - d['ns'][0]) * 1e-9; n = len(d)
    print(f'== {path}: {n} messages, {t[-1]:.1f} s')
    iv = np.diff(d['ns']) * 1e-6; dt = np.diff(s['tick'].astype(np.int64))
    print(f'stream: {(n - 1) / t[-1]:.1f} per s, ticks {(int(s["tick"][-1]) - int(s["tick"][0])) / t[-1]:.2f} per s, interval P99 {np.percentile(iv, 99):.2f} P99.9 {np.percentile(iv, 99.9):.2f} max {iv.max():.2f} ms, gaps > 3/5/10 ms: {(iv > 3).sum()}/{(iv > 5).sum()}/{(iv > 10).sum()}')
    for k in np.where(iv > 3)[0]:
        burst = int((np.cumsum(iv[k + 1:k + 40]) < 0.5 * iv[k]).sum())
        print(f'   gap {iv[k]:5.1f} ms at {t[k]:6.2f} s: the tick went on by {dt[k]} ms -> ' + ('messages were lost' if dt[k] > 0.6 * iv[k] else 'delivered late') + f'; {burst} messages within the next {0.5 * iv[k]:.1f} ms')
    q = s['m']['q'][:, SLOTS].astype(float); dq = s['m']['dq'][:, SLOTS].astype(float); tau = s['m']['tau'][:, SLOTS].astype(float)
    Q, g, a = (s['imu'][k].astype(float) for k in ('q', 'g', 'a'))
    print('revision', np.unique(s['mode_machine']), 'ankle mode', np.unique(s['mode_pr']), 'motor modes', np.unique(s['m']['mode'][:, SLOTS]), 'fault codes', np.unique(s['m']['ms'][:, SLOTS]), f"temperatures {s['m']['T'][:, SLOTS].min()} to {s['m']['T'][:, SLOTS].max()} C, {s['m']['vol'][:, SLOTS].mean():.1f} V")
    moved = np.ptp(q, axis=0); still = moved < 0.005
    print(f'joints still (range < 5 mrad): {still.sum()} of 23; moved:', ', '.join(f'{NAMES[SLOTS[j]]} {moved[j]:.3f}' for j in np.argsort(-moved) if not still[j]) or 'none')
    R = rot(Q); up = R[:, 2, :]; tilt_pitch = np.arctan2(-up[:, 0], up[:, 2]); tilt_roll = np.arctan2(up[:, 1], up[:, 2]); yaw = np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0]))
    k = 211; f = lambda x: np.stack([np.convolve(x[:, i], np.ones(k) / k, 'same') for i in range(x.shape[1])], 1)
    am, gm = f(a), f(g); quiet = (np.linalg.norm(gm, axis=1) < 0.02) & (np.abs(np.linalg.norm(am, axis=1) - np.median(np.linalg.norm(am, axis=1))) < 0.1); quiet[:k] = quiet[-k:] = False
    print(f'base: forward tilt {tilt_pitch.min():+.3f} .. {tilt_pitch.max():+.3f}, right-down roll {tilt_roll.min():+.3f} .. {tilt_roll.max():+.3f}, heading {yaw.min() - yaw[0]:+.3f} .. {yaw.max() - yaw[0]:+.3f} rad | quiet {quiet.mean():.0%} of the time')
    if quiet.sum() > 1000:
        A = am[quiet]; U = up[quiet]; i = slice(None, None, 50)
        M = np.c_[np.tile(np.eye(3), (len(U[i]), 1)), U[i].reshape(-1, 1)]; sol, *_ = np.linalg.lstsq(M, A[i].reshape(-1), rcond=None)
        e = np.arccos(np.clip((A * U).sum(1) / np.linalg.norm(A, axis=1), -1, 1))
        print(f'accelerometer against the quaternion: {1e3 * np.median(e):.1f} mrad apart (range {1e3 * e.min():.1f} .. {1e3 * e.max():.1f}); |a| {np.linalg.norm(A, axis=1).mean():.3f} m/s^2; tilt seen by it minus quaternion: forward {1e3 * np.median(np.arctan2(-A[:, 0], A[:, 2]) - np.arctan2(-U[:, 0], U[:, 2])):+.1f}, roll {1e3 * np.median(np.arctan2(A[:, 1], A[:, 2]) - np.arctan2(U[:, 1], U[:, 2])):+.1f} mrad'
              + (f'; fitted bias {sol[:3].round(3)} m/s^2, g {sol[3]:.3f}' if np.ptp(U, axis=0).max() > 0.1 else ''))
    # angular velocity from the quaternion against the gyro
    st = 20; Rt = np.einsum('nji,njk->nik', R[:-st], R[st:]); h = (t[st:] - t[:-st])[:, None]
    w = np.stack([Rt[:, 2, 1] - Rt[:, 1, 2], Rt[:, 0, 2] - Rt[:, 2, 0], Rt[:, 1, 0] - Rt[:, 0, 1]], 1) / (2 * h); gg = np.stack([np.convolve(g[:, i], np.ones(st) / st, 'valid')[:len(w)] for i in range(3)], 1)
    fast = np.linalg.norm(gg, axis=1) > 0.1
    if fast.sum() > 500: print('gyro against the quaternion while moving, per axis: correlation', [round(float(np.corrcoef(w[fast, i], gg[fast, i])[0, 1]), 3) for i in range(3)], 'scale', [round(float((w[fast, i] @ gg[fast, i]) / (w[fast, i] @ w[fast, i])), 3) for i in range(3)])
    if still.sum() > 15:
        print(f'at rest: encoder noise max {1e3 * q[:, still].std(0).max():.3f} mrad, dq noise median {1e3 * np.median(dq[:, still].std(0)):.1f} max {1e3 * dq[:, still].std(0).max():.1f} mrad/s, tau_est up to {np.abs(tau[:, still].mean(0)).max():.2f} N m')
    if quiet.mean() > 0.9: print(f'gyro bias {(1e3 * g[quiet].mean(0)).round(2)} noise {(1e3 * g[quiet].std(0)).round(1)} mrad/s; accelerometer noise {a[quiet].std(0).round(3)} m/s^2; heading drift {1e3 * (yaw[-1] - yaw[0]) / t[-1]:+.2f} mrad/s')
    print()


EXPECT = {'forward': ('forward tilt', 'its top moves forward'), 'left': ('tilt to its left', 'its top moves to its left'), 'turn_left': ('turn to its left', 'counter-clockwise seen from above')}


def expect(path, what, least=3.0):
    """One movement by hand: does the quaternion say the direction asked for, and do gyro and accelerometer agree? Degrees."""
    s = read(path)['s']; t = (s['tick'].astype(np.int64) - int(s['tick'][0])) * 1e-3
    Q, g, a = (s['imu'][k].astype(float) for k in ('q', 'g', 'a')); R = rot(Q); up = R[:, 2, :]
    angle = {'forward': np.arctan2(-up[:, 0], up[:, 2]), 'left': np.arctan2(-up[:, 1], up[:, 2]), 'turn_left': np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0]))}
    start = t < t[0] + 0.5; move = {k: np.degrees(v - v[start].mean()) for k, v in angle.items()}
    k = int(np.argmax(np.abs(move[what]))); x = move[what][k]
    others = {n: float(m[k]) for n, m in move.items() if n != what}
    axis, sign = {'forward': (1, 1), 'left': (0, -1), 'turn_left': (2, 1)}[what]
    gyro = np.degrees(sign * float(np.sum((g[:k, axis] - g[start, axis].mean()) * np.diff(t, prepend=t[0])[:k])))
    near = np.abs(t - t[k]) < 0.15
    acc = None if what == 'turn_left' else np.degrees(float(np.arctan2(-a[near, {'forward': 0, 'left': 1}[what]].mean(), a[near, 2].mean()) - np.arctan2(-a[start, {'forward': 0, 'left': 1}[what]].mean(), a[start, 2].mean())))
    agree = gyro * x > 0 and abs(gyro - x) < 0.35 * abs(x) + 1 and (acc is None or (acc * x > 0 and abs(acc - x) < 0.35 * abs(x) + 1.5))
    word = 'TOO SMALL' if abs(x) < least else 'WRONG DIRECTION' if x < 0 else 'SENSORS DISAGREE' if not agree else 'OK'
    print(f"{word}: {EXPECT[what][0]} {x:+.1f} deg by the orientation, {gyro:+.1f} by the gyro" + ('' if acc is None else f', {acc:+.1f} by the accelerometer') + ' | at that moment also ' + ', '.join(f'{EXPECT[n][0]} {v:+.1f}' for n, v in others.items()))
    return word == 'OK'


if __name__ == '__main__':
    if len(sys.argv) == 4 and sys.argv[1] == '--expect': sys.exit(0 if expect(sys.argv[3], sys.argv[2]) else 1)
    for p in sys.argv[1:]: report(p)
