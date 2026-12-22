"""robot_arm 의 5차 궤적을 승인된 로봇팔에 서명해서 보내는 예제.

로봇 쪽(서보 대신 화면에 출력):   python3 arm_demo.py receive            (기기 키를 물어본다)
제어 쪽:   python3 arm_demo.py send --url https://이름.local:8443 --ca ~/.robot_guard/ca.crt --name "내 로봇팔"
"""
import argparse
import getpass
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'robot_arm'))
from link import Guard, Link, LinkError, Receiver  # noqa: E402

LIMITS = [(-3.5, 3.5)] * 6      # 실제 로봇에 맞게 좁혀서 쓴다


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
        key = getpass.getpass('기기 키: ').strip()
        print('명령을 기다립니다. 끝내려면 Ctrl+C')
        Receiver(key, lambda q: print('관절', ' '.join(f'{x:+.3f}' for x in q)), lambda: print('정지'),
                 LIMITS, HOME).serve()
        return
    if not (a.url and a.ca and a.name):
        ap.error('send 에는 --url, --ca, --name 이 필요합니다.')
    guard = Guard(a.url, getpass.getpass('프로그램 토큰: ').strip(), os.path.expanduser(a.ca))
    goal, T, dt = HOME + 15 * DEG, 2.0, 0.02
    try:
        arm = guard.device(a.name)
        with Link(arm['ip'], arm['key'], guard=guard) as link:
            for q0, q1 in ((HOME, goal), (goal, HOME)):      # 갔다가 돌아온다
                t0 = time.monotonic()
                while (t := time.monotonic() - t0) < T:
                    link.send(quintic(q0, q1, T, t)[0])
                    time.sleep(dt)
                link.send(q1)
    except (LinkError, OSError) as e:
        sys.exit(str(e))
    print('완료')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
