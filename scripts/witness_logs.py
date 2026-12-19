"""Readers of the simulated robot's binary logs (g1_dds_plant, D-075): --witness-slots and --log-joints."""
import os, re
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MOTOR = np.dtype([('mode', 'u1'), ('pad', 'u1', 3), ('q', '<f4'), ('dq', '<f4'), ('tau', '<f4'), ('kp', '<f4'), ('kd', '<f4'), ('reserve', '<u4')])
IMAGE = np.dtype([('mode_pr', 'u1'), ('mode_machine', 'u1'), ('pad', 'u1', 2), ('motor', MOTOR, 35), ('reserve', '<u4', 4), ('crc', '<u4')])
RECORD = np.dtype([('ns', '<i8'), ('foreign', '<i4'), ('size', '<i4'), ('image', IMAGE)])
assert MOTOR.itemsize == 28 and IMAGE.itemsize == 1004


def joint_slots():
    """(joint names in the model's order, their slots): the slot map of humanoid_hw/src/wire.cpp."""
    pairs = re.findall(r'\{"(\w+_joint)", (\d+)\}', open(os.path.join(ROOT, 'humanoid_hw/src/wire.cpp')).read())
    return [n for n, _ in pairs], np.array([int(k) for _, k in pairs])


def load_witness_slots(path):
    raw = open(path, 'rb').read()
    if raw[:8] != b'HCWITSL1': raise ValueError(path + ': not a witness_slots file')
    r = np.frombuffer(raw[8:], dtype=RECORD)
    if len(r) and (r['size'] != IMAGE.itemsize).any(): raise ValueError(path + ': image size differs')
    return r


def load_joints(path):
    """(host ns per step, q, dq, applied torque), each (steps, joints)."""
    raw = open(path, 'rb').read()
    if raw[:8] != b'HCJOINT1': raise ValueError(path + ': not a joints file')
    n = int(np.frombuffer(raw[8:12], '<i4')[0])
    rec = np.dtype([('ns', '<i8'), ('v', '<f4', 3 * n)])
    r = np.frombuffer(raw[12:], dtype=rec)
    v = r['v'].reshape(-1, 3, n)
    return r['ns'], v[:, 0, :], v[:, 1, :], v[:, 2, :]


def commands(records, slots):
    """Per command, per joint (model order): q, dq, tau_ff, kp, kd."""
    m = records['image']['motor'][:, slots]
    return {k: m[k].astype(float) for k in ('q', 'dq', 'tau', 'kp', 'kd')}
