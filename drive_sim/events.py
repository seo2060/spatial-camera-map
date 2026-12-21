"""돌발 상황(돌발 변수). 시뮬레이션에 끼워 넣어 자율주행 시스템이 어떻게 버티는지 본다.

  pedestrian   주차된 차 뒤에서 어린이가 뛰어나온다 (가림, 인지-반응 지연, 마찰과 제동 거리)
  ice          빙판길: 마찰 계수 μ 가 0.8 → 0.15, 바퀴가 헛돌아 속도계가 실제보다 크게 읽힘
  glare        터널 출구의 햇빛 눈부심: 카메라가 몇 초 동안 아무것도 못 본다 (신호등 색도 모름)
  spoof        GPS 속임(스푸핑): 가짜 신호가 위치를 조금씩 끌고 간다 (한 번에 튀지 않아 문턱 검사를 통과)
  construction 공사 구간: 지도에 없던 라바콘이 우리 차로를 막는다 (지도 변화 감지, 차로 변경)
  cutin        옆 차로 차가 바로 앞으로 끼어든다
  kidnap       위치 납치: 추정 위치가 갑자기 엉뚱한 곳이 된다 (재부팅 뒤 잘못된 초기화)

각 사건은 dict 로 정의한다. 'lap' 은 몇 바퀴째(1부터)에 일어나는지, 's' 는 도로 위 위치.
"""
import numpy as np

from world import LANES
from lidar import box_segments

G = 9.81
MU_DRY = 0.8


class Scenario:
    def __init__(self, events, road):
        self.road = road
        self.ev = [dict(e, state='wait') for e in (events or [])]
        self.peds = []              # 활성 보행자 dict(x, y, s, d, vd, r)
        self.cones = np.zeros((0, 2))
        self.occluders = []         # 가리개(주차된 차) 상자 선분
        self.blind_until = -1.0
        self.spoof_on = None
        self.messages = []          # (t, 글) 뷰어 알림
        self.log = []               # (t, 종류, 내용) 분석용
        self.cutin_cars = []
        self.collisions = []
        rd = road
        for e in self.ev:           # 처음부터 있는 것: 가리개(주차된 차)
            if e['type'] == 'pedestrian' and e.get('occluder', True):
                sx, sy = rd.point(e['s'] - 4.0, -7.9)
                h = rd.pose(e['s'])[2]
                self.occluders.append(box_segments(sx, sy, h, 4.6, 1.9))

    # ---------------------------------------------------------------
    def _lap_ok(self, e, sim):
        if e.get('lap') is None:                 # 바퀴를 정하지 않으면 언제든
            return True
        return e['lap'] == int(sim.dist // self.road.L) + 1

    def add(self, e):
        """실행 중에 사건을 더한다 (실시간 뷰어의 돌발 버튼)."""
        e = dict(e, state='wait')
        self.ev.append(e)
        if e['type'] == 'pedestrian' and e.get('occluder', True):
            rd = self.road
            sx, sy = rd.point(e['s'] - 4.0, -7.9)
            self.occluders.append(box_segments(sx, sy, rd.pose(e['s'])[2], 4.6, 1.9))

    def note(self, t, kind, text):
        self.messages.append((t, text))
        self.log.append((t, kind, text))

    def update(self, sim, dt):
        rd, t = self.road, sim.t
        for e in self.ev:
            typ = e['type']
            if e['state'] == 'wait':
                if typ == 'kidnap' and t >= e['t']:
                    e['state'] = 'done'
                    for name in e.get('targets', list(sim.est)):
                        if name in sim.est:
                            sim.est[name].kidnap(e['dx'], e['dy'], e.get('dth', 0.0))
                    self.note(t, typ, f"위치 납치: 추정 위치가 {np.hypot(e['dx'], e['dy']):.0f} m 옮겨짐")
                    continue
                if typ == 'spoof' and t >= e['t0']:
                    e['state'] = 'on'
                    self.spoof_on = e
                    self.note(t, typ, 'GPS 속임 신호 시작 (천천히 끌고 감)')
                    continue
                if typ in ('ice', 'spoof', 'kidnap'):
                    continue
                if not self._lap_ok(e, sim):
                    continue
                ahead = rd.ds(sim.s_true, e['s'])
                if typ == 'pedestrian' and ahead < e.get('trigger', 26.0):
                    e['state'] = 'on'
                    x, y = rd.point(e['s'], -7.6)
                    self.peds.append(dict(x=x, y=y, s=e['s'], d=-7.6, vd=e.get('speed', 2.5), r=0.3,
                                          id=len(self.peds), t0=t, hit=False, stop_d=e.get('stop_d', LANES[1]),
                                          freeze=e.get('freeze', 3.0)))
                    self.note(t, typ, f'보행자 뛰어듦! (차와 {ahead:.0f} m)')
                elif typ == 'glare' and rd.ds(e['s'], sim.s_true) < 3.0:
                    e['state'] = 'done'
                    self.blind_until = t + e.get('dur', 5.0)
                    self.note(t, typ, f"햇빛 눈부심: 카메라 {e.get('dur', 5.0):.0f}초 동안 안 보임")
                elif typ == 'construction' and ahead < 160:
                    e['state'] = 'on'
                    s0, ln = e['s'], e.get('len', 50.0)
                    St = np.arange(s0, s0 + 16, 3.0)                        # 비스듬히 막는 테이퍼
                    Pt = rd.points(St, np.linspace(-6.8, -3.9, len(St)))
                    Sl = np.arange(s0 + 18, s0 + ln, 4.0)                   # 차로 왼쪽 가장자리를 따라
                    P = np.vstack([Pt, rd.points(Sl, np.full(len(Sl), -3.9))])
                    self.cones = P
                    self.note(t, typ, '지도에 없는 공사 구간 (라바콘)')
                elif typ == 'cutin' and ahead < 2.0:
                    e['state'] = 'done'
                    self.cutin_cars.append(e)
                    self.note(t, typ, '옆 차로 차가 끼어듦')
        # 보행자 움직임 (도로를 가로질러 왼쪽으로)
        for p in self.peds:
            stop_d = p.get('stop_d')
            if stop_d is not None and p['d'] < stop_d <= p['d'] + p['vd'] * dt and 'frozen' not in p:
                p['frozen'] = t                      # 차를 보고 얼어붙는다 (도로 한가운데 멈춤)
            if 'frozen' in p and t - p['frozen'] < p.get('freeze', 3.0):
                pass
            else:
                p['d'] += p['vd'] * dt
            p['x'], p['y'] = rd.point(p['s'], p['d'])
        self.peds = [p for p in self.peds if p['d'] < 1.0]
        if self.spoof_on is not None:
            e = self.spoof_on
            mag = min(e.get('rate', 0.5) * (t - e['t0']), e.get('max', 60.0))
            self.spoof_vec = mag * np.array(e.get('dir', (0.6, 0.8)))
        # 보행자와 충돌 판정 (차 앞부분 사각형 안)
        ego = sim.ego
        for p in self.peds:
            if p['hit']:
                continue
            c, s = np.cos(ego.th), np.sin(ego.th)
            q = np.array([c * (p['x'] - ego.x) + s * (p['y'] - ego.y), -s * (p['x'] - ego.x) + c * (p['y'] - ego.y)])
            if -2.35 < q[0] < 2.35 + p['r'] and abs(q[1]) < 0.95 + p['r']:
                p['hit'] = True
                self.collisions.append(dict(t=t, v=ego.v, kind='pedestrian'))
                self.note(t, 'collision', f'충돌! 속도 {ego.v * 3.6:.0f} km/h')
        for p in self.peds:
            if not p['hit'] and 'cleared' not in p:
                if rd.ds(p['s'], sim.s_true) < 50 and rd.ds(p['s'], sim.s_true) > 3:
                    p['cleared'] = True

    # ---------------------------------------------------------------
    def _on_ice(self, e, s):
        return e['type'] == 'ice' and self.road.ds(e['s0'], s) < e['s1'] - e['s0']

    def mu(self, s):
        for e in self.ev:
            if self._on_ice(e, s):
                return e.get('mu', 0.15)
        return MU_DRY

    def slip(self, s):
        for e in self.ev:
            if self._on_ice(e, s):
                return e.get('slip', 0.08)
        return 0.0

    def blind(self, t):
        return t < self.blind_until

    def gps_offset(self):
        return getattr(self, 'spoof_vec', None) if self.spoof_on is not None else None

    def circles(self):
        """LiDAR 가 보는 원: 보행자(종류 2), 라바콘(종류 3)."""
        out, kind = [], []
        for p in self.peds:
            out.append((p['x'], p['y'], p['r']))
            kind.append(2)
        for x, y in self.cones:
            out.append((x, y, 0.22))
            kind.append(3)
        return np.array(out).reshape(-1, 3), np.array(kind, int)

    def segments(self):
        return np.vstack(self.occluders) if self.occluders else np.zeros((0, 4))

    def ice_zones(self):
        return [(e['s0'], e['s1']) for e in self.ev if e['type'] == 'ice']


def stopping(v, mu, react, a_cap=None):
    """물리 모형: 반응 거리 v·τ + 제동 거리 v²/(2μg)."""
    a = mu * G if a_cap is None else min(mu * G, a_cap)
    return v * react + v * v / (2 * a)


def impact_speed(v, mu, react, D, a_cap=None):
    """거리 D 앞에 장애물이 나타났을 때 부딪히는 속도 (m/s). 0 이면 멈춤."""
    a = mu * G if a_cap is None else min(mu * G, a_cap)
    rem = D - v * react
    if rem <= 0:
        return v
    return float(np.sqrt(max(0.0, v * v - 2 * a * rem)))
