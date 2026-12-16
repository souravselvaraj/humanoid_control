#!/usr/bin/env python3
"""Checksums of two patterned G1 messages, computed by Unitree's own Python SDK (no DDS, no network).

Run with an interpreter that has unitree_sdk2py installed; the numbers are the constants in
tests/humanoid_hw/test_hw_wire.cpp (HwWire.ChecksumAndLayoutMatchUnitreesPythonSdk), which builds the same pattern.
"""
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_, unitree_hg_msg_dds__LowState_
from unitree_sdk2py.utils.crc import CRC


def command():
    c = unitree_hg_msg_dds__LowCmd_()
    c.mode_pr, c.mode_machine = 0, 4
    for i, m in enumerate(c.motor_cmd):
        m.mode, m.q, m.dq, m.tau, m.kp, m.kd, m.reserve = i % 2, 0.01 * i, -0.02 * i, 0.5 * i, 10.0 + i, 0.1 * i, 1000 + i
    c.reserve = [7 * k + 1 for k in range(4)]
    return c


def state():
    s = unitree_hg_msg_dds__LowState_()
    s.version, s.mode_pr, s.mode_machine, s.tick = [3, 5], 0, 4, 123456
    u = s.imu_state
    u.quaternion, u.gyroscope, u.accelerometer, u.rpy, u.temperature = [0.5, -0.5, 0.5, 0.5], [0.1, 0.2, 0.3], [1.0, 2.0, 9.81], [0.4, 0.5, 0.6], 37
    for i, m in enumerate(s.motor_state):
        m.mode, m.q, m.dq, m.ddq, m.tau_est = i % 3, 0.01 * i, -0.02 * i, 0.03 * i, 0.5 * i
        m.temperature, m.vol, m.sensor, m.motorstate, m.reserve = [20 + i, -i], 48.0 + i, [i, 2 * i], i * i, [i, i + 1, i + 2, i + 3]
    s.wireless_remote = list(range(40))
    s.reserve = [11 * k for k in range(4)]
    return s


if __name__ == "__main__":
    print(f"command 0x{CRC().Crc(command()):08X}u")
    print(f"state   0x{CRC().Crc(state()):08X}u")
