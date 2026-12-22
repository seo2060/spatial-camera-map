"""Example: send the quintic trajectory from robot_arm to an approved arm, with signed commands.

Robot side (prints instead of driving servos):  python3 arm_demo.py receive     (asks for the device key)
Control side:  python3 arm_demo.py send --url https://NAME.local:8443 --ca ~/.robot_guard/ca.crt --name "My robot arm"
"""
import argparse
import getpass
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'robot_arm'))
from link import Guard, Link, LinkError, Receiver  # noqa: E402

LIMITS = [(-3.5, 3.5)] * 6      # narrow these to match the real robot


def main():
    from hardware import quintic
    from kinematics import DEG, HOME
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['receive', 'send'])
    ap.add_argument('--url')
    ap.add_argument('--ca')
    ap.add_argument('--name')
    a = ap.parse_args()
    if a.mode == 'receive':
        key = getpass.getpass('Device key: ').strip()
        print('Waiting for commands. Press Ctrl+C to quit.')
        Receiver(key, lambda q: print('joints', ' '.join(f'{x:+.3f}' for x in q)), lambda: print('stop'),
                 LIMITS, HOME).serve()
        return
    if not (a.url and a.ca and a.name):
        ap.error('send needs --url, --ca and --name.')
    guard = Guard(a.url, getpass.getpass('Program token: ').strip(), os.path.expanduser(a.ca))
    goal, T, dt = HOME + 15 * DEG, 2.0, 0.02
    try:
        arm = guard.device(a.name)
        with Link(arm['ip'], arm['key'], guard=guard) as link:
            for q0, q1 in ((HOME, goal), (goal, HOME)):      # go there and back
                t0 = time.monotonic()
                while (t := time.monotonic() - t0) < T:
                    link.send(quintic(q0, q1, T, t)[0])
                    time.sleep(dt)
                link.send(q1)
    except (LinkError, OSError) as e:
        sys.exit(str(e))
    print('Done')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
