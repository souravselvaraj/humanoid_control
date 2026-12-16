#!/usr/bin/env python3
"""Interoperability check (M12, D-067): Unitree's own Python SDK listens to g1_dds_plant and g1_dds_control on loopback and
verifies every message with Unitree's checksum code. Listens only; loopback only.

Usage (interpreter with unitree_sdk2py): hw_python_listener.py [--domain 77] [--seconds 15]
"""
import argparse, collections, sys, time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

ap = argparse.ArgumentParser(); ap.add_argument('--domain', type=int, default=77); ap.add_argument('--seconds', type=float, default=15.0)
a = ap.parse_args()
if a.domain == 0: sys.exit('domain 0 is the robot\'s')
ChannelFactoryInitialize(a.domain, 'lo')
crc, n = CRC(), collections.Counter()
last = {}


def check(name):
    def handler(m):
        n[name] += 1
        n[name + ' bad checksum'] += crc.Crc(m) != m.crc
        last[name] = m
    return handler


subs = [ChannelSubscriber('rt/lowstate', LowState_), ChannelSubscriber('rt/lowcmd', LowCmd_)]
for s, name in zip(subs, ('state', 'command')): s.Init(check(name), 10)
time.sleep(a.seconds)
for name in ('state', 'command'): print(f"{name}s received {n[name]}, checksum wrong by Unitree's code: {n[name + ' bad checksum']}")
if 'state' in last and 'command' in last:
    s, c = last['state'], last['command']
    print(f'last state: mode_machine {s.mode_machine}, knee q {s.motor_state[3].q:.4f} | last command: mode_machine {c.mode_machine}, mode_pr {c.mode_pr}, '
          f'knee q {c.motor_cmd[3].q:.4f} kp {c.motor_cmd[3].kp:.1f} tau {c.motor_cmd[3].tau:.2f}, slot 13 enabled {c.motor_cmd[13].mode}')
sys.exit(0 if n['state'] > 100 and n['command'] > 100 and not n['state bad checksum'] and not n['command bad checksum'] else 1)
