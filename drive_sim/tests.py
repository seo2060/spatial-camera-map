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

# 10. LiDAR 광선 추적: 앞 10 m 의 벽, 오른쪽 5 m 의 원기둥(반지름 0.5)
from lidar import Lidar, ScanMatcher
lid = Lidar(n=360, sigma=0.0, seg_acc=1.0)
segs = np.array([[10.0, -5.0, 10.0, 5.0]])
circ = np.array([[0.0, -5.0, 0.5]])
r_, kind_, _ = lid.scan(0.0, 0.0, 0.0, segs, np.array([0]), circ, np.array([3]), np.array([1]), np.array([2]))
i0 = int(np.argmin(np.abs(wrap(lid.ang - 0.0))))
i9 = int(np.argmin(np.abs(wrap(lid.ang + np.pi / 2))))
check('LiDAR 광선-선분·광선-원 교차 (벡터 외적)', abs(r_[i0] - 10) < 1e-6 and abs(r_[i9] - 4.5) < 1e-6,
      f'벽 {r_[i0]:.3f} m, 기둥 {r_[i9]:.3f} m')

# 11. 스캔 정합: 실제 주행으로 만든 점유 격자에서, 틀어 놓은 자세를 되찾는다
ls = Simulation(seed=1, loc='truth', lidar=('lidar',), lane_fusion=True)
while ls.t < 12:
    ls.step()
g = ls.grids['lidar']
g.refresh()
ego = ls.ego
Q, kq = ls.lidar_scan
Q = Q[(kq == 0) | (kq == 3)]
true = np.array([ego.x, ego.y, ego.th])
z = ScanMatcher().match(g, true + [0.5, -0.4, np.radians(1.0)], Q)
dpos = float(np.hypot(*(z['pose'][:2] - true[:2])))
check('스캔 정합이 틀어진 자세 (0.64 m, 1°) 를 되찾음', dpos < 0.2 and abs(wrap(z['pose'][2] - true[2])) < np.radians(0.4),
      f'남은 오차 {dpos:.2f} m, 점수 {z["score"]:.2f}')

# 12. 슈미트 갱신: 이상 상태에서는 바퀴 배율 k 를 바꾸지 않고, 공분산은 대칭·양의 정부호를 유지
e = EKF(0, 0, 0, est_scale=True, adaptive=True)
for _ in range(40):
    e.predict(10.0, 0.0, 0.05)
e.anom_until = e.t + 5
k0 = e.X[4]
e.pose_meas(np.array([e.X[0] + 1.0, e.X[1], 0.0]), np.diag([0.1, 0.1, 1e-3]))
Pn = e.P[:NP, :NP]
check('슈미트 갱신: 이상 상태에서 k 고정, P 대칭·양의 정부호', abs(e.X[4] - k0) < 1e-12 and np.allclose(Pn, Pn.T)
      and np.linalg.eigvalsh(Pn).min() > -1e-12, f'k {k0:.4f} → {e.X[4]:.4f}')

# 13. 제동 물리: 정지 거리 = v·τ + v²/(2μg), 그보다 멀면 충돌 속도 0
from events import stopping, impact_speed, G
v = 50 / 3.6
D = stopping(v, 0.8, 1.0)
check('정지 거리 공식과 충돌 속도', abs(D - (v + v * v / (2 * 0.8 * G))) < 1e-9 and impact_speed(v, 0.8, 1.0, D + 0.01) == 0
      and impact_speed(v, 0.3, 1.0, D) > 0, f'50 km/h, μ 0.8, 반응 1 s → {D:.1f} m')

# 14. 입자 필터: 위치 납치 뒤 다시 제자리를 찾는다 (Augmented MCL)
ks = Simulation(seed=2, loc='truth', pf=True, lane_fusion=True,
                events=[dict(type='kidnap', t=15.0, dx=40.0, dy=-25.0, targets=['pf'])])
errs = []
while ks.t < 45:
    ks.step()
    errs.append((ks.t, float(np.hypot(*(ks.est['pf'].pose[:2] - [ks.ego.x, ks.ego.y])))))
after = [e_ for t_, e_ in errs if 15.2 < t_ < 16]
late = [e_ for t_, e_ in errs if t_ > 40]
check('입자 필터 납치 복구', max(after) > 20 and max(late) < 2.0, f'납치 직후 {max(after):.0f} m → 40 초 뒤 {max(late):.2f} m')

print('\n모두 통과' if ok_all else '\n실패가 있음')
sys.exit(0 if ok_all else 1)
