"""구성 요소 검사:  python3 tests.py"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from world import World, LANES
from sensors import to_vehicle, to_world
from estimators import EKF, NP, wrap
from sim import Simulation

ok_all = True


def check(name, cond, detail=''):
    global ok_all
    ok_all &= bool(cond)
    print(('통과 ' if cond else '실패 ') + name + (f'  ({detail})' if detail else ''))


w = World()
rd = w.road
# 1. 도로가 닫힌 고리이고 투영이 (s, d) 를 되돌려 준다
p0, p1 = rd.pose(0), rd.pose(rd.L - 1e-9)
check('순환 도로가 닫힌다', np.hypot(*(p0[:2] - p1[:2])) < 1e-6 and abs(wrap(p0[2] - p1[2])) < 1e-6)
errs = []
for s in np.linspace(0, rd.L, 50, endpoint=False):
    for d in (-5.25, -1.75, 3.0):
        x, y = rd.point(s, d)
        s2, d2 = rd.project(x, y)
        errs.append(max(abs(((s2 - s + rd.L / 2) % rd.L) - rd.L / 2), abs(d2 - d)))
check('(s, d) → (x, y) → (s, d) 왕복', max(errs) < 0.15, f'최대 {max(errs):.3f} m')

# 2. 좌표 변환 왕복
P = np.random.default_rng(0).uniform(-50, 50, (20, 2))
check('세계 ↔ 차 좌표 변환', np.allclose(to_world(to_vehicle(P, 3, -2, 0.7), 3, -2, 0.7), P))

# 3. EKF 랜드마크 관측 야코비안 = 수치 미분
e = EKF(0, 0, 0.3)
e.X[e.n:e.n + 2] = (12.0, 5.0)
e.n += 2
e.lm_cls.append(0)
zhat, H, idx = e._h(0)
Hn = np.zeros_like(H)
for c, i in enumerate(idx):
    X0 = e.X.copy()
    e.X[i] += 1e-6
    z1, _, _ = e._h(0)
    e.X[:] = X0
    d = z1 - zhat
    d[1] = wrap(d[1])
    Hn[:, c] = d / 1e-6
check('관측 야코비안 (거리, 방위각)', np.abs(H - Hn).max() < 1e-4, f'{np.abs(H - Hn).max():.1e}')

# 4. 잡음 없는 직진: 예측이 정확하다
e = EKF(0, 0, 0, use_lm=False)
for _ in range(100):
    e.predict(10.0, 0.0, 0.05)
check('오도메트리 적분 (10 m/s × 5 s = 50 m)', abs(e.X[0] - 50) < 1e-9 and abs(e.X[1]) < 1e-9)

# 5. 한 랜드마크를 여러 번 보면 위치 불확실성이 줄어든다
e = EKF(0, 0, 0)
for k in range(5):
    e.observe([(10.0, 0.5, 0)], t=k * 0.1)
n_lm = e.n_lm
s0 = np.sqrt(e.P[NP, NP]) if n_lm else None
for k in range(5, 30):
    e.observe([(10.0, 0.5, 0)], t=k * 0.1)
check('새 랜드마크는 3번 보인 뒤 등록, 다시 보면 불확실성 감소',
      n_lm == 1 and np.sqrt(e.P[NP, NP]) < s0, f'σ {s0:.3f} → {np.sqrt(e.P[NP, NP]):.3f} m')

# 6. 짧은 주행: SLAM 이 추측 항법보다 정확하고, 자이로 편향을 찾아낸다
sim = Simulation(seed=3, loc='truth', lane_fusion=False)
while sim.t < 60:
    sim.step()
er = sim.errors()
b = np.degrees(sim.est['slam'].X[3])
check('60 초 주행: SLAM 오차 < 추측 항법 오차', er['slam'] < er['odom'], f"SLAM {er['slam']:.2f} m, 추측 항법 {er['odom']:.2f} m")
check('SLAM 이 자이로 편향을 추정', abs(b - 0.15) < 0.03, f'{b:.3f}°/s (참 0.150)')
check('차로 유지 (참 위치로 운전)', abs(sim.lat_err) < 0.3, f'{sim.lat_err:+.2f} m')

# 7. 차선 측정: 곧은 길에서는 옆 오차만 고치고 앞뒤 오차는 남긴다 (가관측성)
s_str = 60.0                                  # 아래쪽 곧은 구간
x, y = rd.point(s_str, LANES[1])
h = rd.pose(s_str)[2]
t_, n_ = np.array([np.cos(h), np.sin(h)]), np.array([-np.sin(h), np.cos(h)])
e = EKF(*(np.array([x, y]) + 3.0 * t_ + 1.5 * n_), h, use_lm=False, use_lane=True)   # 앞 3 m, 왼쪽 1.5 m 틀림
e.P[:2, :2] = np.eye(2) * 4.0
for _ in range(10):
    e.lane(np.array([LANES[1], 0.0]), rd)
ev = e.X[:2] - [x, y]
check('차선 측정은 옆 오차만 고침 (곧은 길)', abs(ev @ n_) < 0.1 and abs(ev @ t_ - 3.0) < 0.05,
      f'옆 1.50 → {ev @ n_:.2f} m, 앞뒤 3.00 → {ev @ t_:.2f} m')

# 8. 차선 측정의 야코비안 (굽은 길의 곡률 항 포함) = 수치 미분
for s_test in np.linspace(0, rd.L, 400, endpoint=False):
    if rd.curvature(s_test) != 0:
        break
x, y = rd.point(s_test + 5, LANES[1])
h = rd.pose(s_test + 5)[2]
def hfun(X):
    s, d = rd.project(X[0], X[1], s_test + 5)
    return np.array([d, wrap(X[2] - rd.pose(s)[2])])
X0 = np.array([x, y, h + 0.02])
kap = rd.curvature(s_test + 5)
s0_, d0_ = rd.project(x, y, s_test + 5)
g = -kap / (1 - kap * d0_)
hh = rd.pose(s0_)[2]
Ha = np.array([[-np.sin(hh), np.cos(hh), 0], [g * np.cos(hh), g * np.sin(hh), 1]])
Hn = np.column_stack([(hfun(X0 + dx) - hfun(X0 - dx)) / 2e-3 for dx in np.eye(3) * 1e-3])
check('차선 측정 야코비안 (굽은 길)', np.abs(Ha - Hn).max() < 0.02, f'{np.abs(Ha - Hn).max():.1e}')

# 9. 뷰어로 보내는 장면에 필요한 값이 모두 있다
f = sim.frame()
need = {'t', 'est', 'true', 'v', 'set', 'limit', 'cars', 'lights', 'gps', 'err', 'nlm', 'map', 'lat', 'loc'}
check('장면(frame) 형식', need <= set(f), ', '.join(sorted(need - set(f))))

print('\n모두 통과' if ok_all else '\n실패가 있음')
sys.exit(0 if ok_all else 1)
