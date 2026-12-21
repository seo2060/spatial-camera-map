"""차량: 자기 차(자전거 모델), 다른 차(IDM 차로 추종), 제어기(순수 추종 조향 + IDM 속도)."""
import numpy as np
from world import LANES

KMH = 1 / 3.6


def idm(v, v0, gap, dv, a_max=1.6, b=2.5, T=1.4, s0=3.0):
    """지능형 운전자 모델(IDM): 원하는 속도 v0, 앞차와의 간격 gap, 접근 속도 dv(+면 가까워짐)."""
    a = a_max * (1 - (max(v, 0) / max(v0, 0.1)) ** 4)
    if gap is not None:
        s_star = s0 + max(0.0, v * T + v * dv / (2 * np.sqrt(a_max * b)))
        a -= a_max * (s_star / max(gap, 0.1)) ** 2
    return float(np.clip(a, -7.0, a_max))


class Ego:
    """운동학적 자전거 모델. 상태: x, y, θ(방향), v(속도), δ(조향각)."""
    WB, LEN, WID = 2.9, 4.7, 1.9

    def __init__(self, x, y, th, v=0.0):
        self.x, self.y, self.th, self.v, self.delta = x, y, th, v, 0.0
        self.omega = 0.0
        self.a = 0.0

    def step(self, a_cmd, delta_cmd, dt, mu=0.8):
        """mu: 노면 마찰 계수. 낼 수 있는 가속·감속은 μg 를 넘지 못한다 (ABS 가 있다고 본다)."""
        rate = np.radians(30) * dt                                 # 조향 속도 한계 30°/s
        self.delta += np.clip(delta_cmd - self.delta, -rate, rate)
        self.delta = float(np.clip(self.delta, -np.radians(35), np.radians(35)))
        a_max = mu * 9.81
        self.a = float(np.clip(a_cmd, -min(9.0, a_max), min(2.5, a_max)))
        self.v = max(0.0, self.v + self.a * dt)
        self.omega = self.v * np.tan(self.delta) / self.WB
        self.th += self.omega * dt
        self.x += self.v * np.cos(self.th) * dt
        self.y += self.v * np.sin(self.th) * dt


class Car:
    """다른 차: 자기 차로 중심을 따라 IDM 으로 달린다 (신호와 앞차를 지킴)."""
    LEN, WID = 4.6, 1.9

    def __init__(self, cid, lane, s, v0, road):
        self.id, self.lane, self.s, self.v0, self.road = cid, lane, s, v0, road
        self.v = v0 * 0.8
        self.fwd = lane in (0, 1)              # 우리와 같은 방향인가
        self.d = LANES[lane]                   # 옆 위치 (차로 변경 중에는 두 차로 사이)
        self.d_rate = 0.0

    def change_lane(self, lane, duration=2.5):
        self.d_rate = (LANES[lane] - self.d) / duration
        self.lane = lane

    def pose(self):
        rd = self.road
        x, y = rd.point(self.s, self.d)
        h = rd.pose(self.s)[2] + (0 if self.fwd else np.pi)
        return x, y, h

    def step(self, dt, leader_gap, leader_dv, stop_gap):
        gap, dv = leader_gap, leader_dv
        if stop_gap is not None and (gap is None or stop_gap < gap):
            gap, dv = stop_gap, self.v
        a = idm(self.v, self.v0, gap, dv)
        self.v = max(0.0, self.v + a * dt)
        self.s = (self.s + (self.v if self.fwd else -self.v) * dt) % self.road.L
        if self.d_rate:
            target = LANES[self.lane]
            self.d += self.d_rate * dt
            if (self.d - target) * np.sign(self.d_rate) >= 0:
                self.d, self.d_rate = target, 0.0


class Controller:
    """추정한 자기 위치(SLAM)로 지도 위 차로 중심선을 따라간다."""

    def __init__(self, road, lane=1, wb=Ego.WB):
        self.road, self.lane, self.wb = road, lane, wb
        self.s_hint = None
        self.d_cur = LANES[lane]               # 따라가는 옆 위치 (차로 변경 때 부드럽게 옮겨 감)

    def set_lane(self, lane):
        self.lane = lane

    def update(self, dt, rate=1.0):
        target = LANES[self.lane]
        self.d_cur += float(np.clip(target - self.d_cur, -rate * dt, rate * dt))

    def steer(self, x, y, th, v):
        rd = self.road
        s, d = rd.project(x, y, self.s_hint)
        self.s_hint = s
        Ld = max(6.0, 0.9 * v + 4.0)                               # 앞을 보는 거리
        tx, ty = rd.point(s + Ld, self.d_cur)
        # 목표점을 차 좌표로: 방향 벡터와의 각 α → 곡률 κ = 2 sin α / Ld  (순수 추종)
        alpha = np.arctan2(ty - y, tx - x) - th
        alpha = (alpha + np.pi) % (2 * np.pi) - np.pi
        L = np.hypot(tx - x, ty - y)
        return float(np.arctan(2 * self.wb * np.sin(alpha) / max(L, 1.0))), s, d - self.d_cur
