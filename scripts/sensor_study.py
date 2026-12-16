#!/usr/bin/env python3
"""Sensor character of the physical robot from raw recordings (docs/HARDWARE_FINDINGS.md, D-071). Offline.

Usage: scripts/sensor_study.py noise REST.raw              noise, filtering, spectrum, Allan deviation, velocity offsets
       scripts/sensor_study.py frames MOVEMENT.raw ...     is the accelerometer biased, or are the frames rotated?

`frames` uses two independent comparisons, with movements made by hand:
 1. The quaternion's own rate against the gyro, as a full matrix: rate_q = (I + E) gyro. An antisymmetric E = [d]x is a rotation d of
    the quaternion's frame against the gyro's. No accelerometer involved.
 2. Gyro and accelerometer alone: the attitude is integrated from the gyro, the vertical at the start of each file is unknown, and an
    accelerometer bias is fitted over all quiet moments. When the robot is turned about the vertical, a bias turns with the robot and
    gravity does not, which separates them. No quaternion involved; it is compared with the fitted vertical afterwards.
"""
import sys

sys.dont_write_bytecode = True
import numpy as np
import readonly_report as rr

G_LOCAL, G_SIGMA = 9.805, 0.02  # [m/s^2] gravity on the ground is 9.78 to 9.83 anywhere; only the vertical bias depends on it


def load(path):
    d = rr.read(path); s = d['s']; t = d['ns'].astype(np.int64) * 1e-9
    return t - t[0], s, *(np.array(s['imu'][k], float) for k in ('q', 'g', 'a'))


def skew(v): return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def exp(p):
    a = np.linalg.norm(p)
    if a < 1e-12: return np.eye(3) + skew(p)
    K = skew(p / a)
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def noise(path):
    t, s, Q, g, a = load(path); fs = (len(t) - 1) / t[-1]
    step = lambda x: float(np.min(np.diff(np.unique(x))))
    new = lambda x: float(np.any(x[1:] != x[:-1], 1).mean())
    print(f'{path}: {t[-1]:.0f} s, {fs:.1f} messages per s\nnew values in a message: gyro {new(g):.3f}, accelerometer {new(a):.3f}, quaternion {new(Q):.3f} | resolution: gyro {1e3 * step(g[:, 0]):.3f} mrad/s, accelerometer {1e3 * step(a[:, 0]):.3f} mm/s^2')
    acf = lambda x, k: float(((x - x.mean())[k:] * (x - x.mean())[:-k]).mean() / x.var())
    def density(x, lo, hi, N=1 << 15):  # one-sided, per sqrt(Hz)
        w = np.hanning(N); P = np.mean([np.abs(np.fft.rfft((x[k:k + N] - x[k:k + N].mean()) * w)) ** 2 for k in range(0, len(x) - N, N // 2)], 0) * 2 / (fs * (w ** 2).sum()); f = np.fft.rfftfreq(N, 1 / fs)
        return np.sqrt(np.median(P[(f >= lo) & (f < hi)]))
    def allan(x, tau):
        m = max(1, int(tau * fs)); c = np.cumsum(np.r_[0, x - x.mean()]); y = (c[m:] - c[:-m]) / m; d = y[m:] - y[:-m]
        return np.sqrt(0.5 * np.mean(d ** 2))
    for name, X, unit in (('gyro [mrad/s]', g, 1e3), ('accelerometer [mm/s^2]', a, 1e3)):
        for i in range(3):
            x = X[:, i] * unit
            print(f"{name} {'xyz'[i]}: mean {x.mean():9.2f} std {x.std():6.2f} | correlation after 1, 2, 3, 5 messages {acf(x, 1):+.2f} {acf(x, 2):+.2f} {acf(x, 3):+.2f} {acf(x, 5):+.2f} | density per sqrt(Hz) at 1-5 Hz {density(x, 1, 5):.3f}, 50-150 Hz "
                  f"{density(x, 50, 150):.3f}, 250-500 Hz {density(x, 250, 500):.3f} | Allan deviation at 0.1, 1, 10, 100 s " + ' '.join(f'{allan(x, v):.3f}' for v in (0.1, 1, 10, 100)))
    print('correlation between axes: gyro', np.corrcoef(g.T)[np.triu_indices(3, 1)].round(2), 'accelerometer', np.corrcoef(a.T)[np.triu_indices(3, 1)].round(2))
    q, dq = (np.array(s['m'][k][::5][:, rr.SLOTS], float) * 1e3 for k in ('q', 'dq'))
    n = len(dq) // 10; minutes = np.array([dq[i * n:(i + 1) * n].mean(0) for i in range(10)])
    print(f'encoders: q noise median {np.median(q.std(0)):.3f} largest {q.std(0).max():.3f} mrad | dq noise median {np.median(dq.std(0)):.1f} largest {dq.std(0).max():.1f} mrad/s'
          f' | dq OFFSET at rest: rms {np.sqrt(np.mean(dq.mean(0) ** 2)):.2f}, largest {np.abs(dq.mean(0)).max():.2f} mrad/s, its change between tenths of the recording at most {np.ptp(minutes, 0).max():.2f}')


def frames(paths, bias_gyro=np.array([-3.16, 1.38, -2.03]) * 1e-3):
    from scipy.optimize import least_squares
    data = [load(p) for p in paths]
    # 1. quaternion against gyro
    A, B, k = [], [], 21
    for t, _, Q, g, a in data:
        R = rr.rot(Q)
        for i in range(0, len(t) - k, k):
            E = R[i].T @ R[i + k]; w = (((g[i:i + k] + g[i + 1:i + k + 1]) / 2 - bias_gyro) * np.diff(t[i:i + k + 1])[:, None]).sum(0)
            if np.linalg.norm(w) > 0.002: A.append(w); B.append(np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]]) / 2)
    A, B = np.array(A), np.array(B); fit = lambda i: np.linalg.lstsq(A[i], B[i], rcond=None)[0].T - np.eye(3)
    E = fit(np.arange(len(A))); rng = np.random.default_rng(0); blocks = np.array_split(np.arange(len(A)), 40)
    sd = np.std([fit(np.concatenate([blocks[j] for j in rng.integers(0, 40, 40)])) for _ in range(300)], 0)
    print('1. quaternion rate = (I + E) gyro, E in 1e-3 (+- block bootstrap):'); [print('   ', '  '.join(f'{1e3 * E[i, j]:+6.1f} +- {1e3 * sd[i, j]:3.1f}' for j in range(3))) for i in range(3)]
    d = np.array([(E[2, 1] - E[1, 2]) / 2, (E[0, 2] - E[2, 0]) / 2, (E[1, 0] - E[0, 1]) / 2])
    print(f'   as a rotation of the frame [mrad]: {(1e3 * d).round(1)} | symmetric part, which a rotation cannot give: at most {1e3 * np.abs(E + E.T).max() / 2:.1f}')
    # 2. gyro and accelerometer
    W, obs = 50, []
    for t, _, Q, g, a in data:
        R = np.empty((len(t), 3, 3)); R[0] = np.eye(3)
        for i in range(len(t) - 1): R[i + 1] = R[i] @ exp((0.5 * (g[i] + g[i + 1]) - bias_gyro) * (t[i + 1] - t[i]))
        n = len(t) // W; gm = g[:n * W].reshape(n, W, 3).mean(1) - bias_gyro; am = a[:n * W].reshape(n, W, 3).mean(1)
        ok = (np.linalg.norm(gm, axis=1) < 0.15) & (np.abs(np.gradient(gm, axis=0)).max(1) / (W * 0.00095) < 0.5); mid = np.arange(n)[ok] * W + W // 2
        obs.append((R[mid], am[ok], rr.rot(Q)[mid][:, 2, :], t[mid]))
    def vertical(p, o):
        up = np.r_[p[:2], np.sqrt(max(1e-9, 1 - p[0] ** 2 - p[1] ** 2))]; v = np.einsum('nji,j->ni', o[0], up)
        return v - np.cross(p[2:5] * o[3][:, None], v)
    def residual(x):
        P = x[4:].reshape(-1, 5)
        return np.concatenate([((x[3] * vertical(p, o) + x[:3] - o[1]) / 0.02).ravel() for p, o in zip(P, obs)] + [P[:, 2:5].ravel() / 5e-4, [(x[3] - G_LOCAL) / G_SIGMA]])
    s = least_squares(residual, np.r_[0, 0, 0, 9.8, np.zeros(5 * len(obs))], loss='soft_l1', x_scale='jac'); sd = np.sqrt(np.diag(np.linalg.pinv(s.jac.T @ s.jac)))
    print(f'2. from gyro and accelerometer alone: accelerometer bias {s.x[:3].round(3)} +- {sd[:3].round(3)} m/s^2 (vertical: with g = {G_LOCAL} +- {G_SIGMA})')
    for path, p, o in zip(paths, s.x[4:].reshape(-1, 5), obs):
        v = vertical(p, o); print(f"   {path.split('/')[-1]:20s} vertical in base axes (forward, left) minus the fitted one [mrad]: quaternion {(1e3 * np.median(o[2] - v, 0)[:2]).round(1)}, accelerometer {(1e3 * np.median(o[1] / np.linalg.norm(o[1], axis=1)[:, None] - v, 0)[:2]).round(1)}")


if __name__ == '__main__':
    if len(sys.argv) < 3 or sys.argv[1] not in ('noise', 'frames'): raise SystemExit(__doc__)
    noise(sys.argv[2]) if sys.argv[1] == 'noise' else frames(sys.argv[2:])
