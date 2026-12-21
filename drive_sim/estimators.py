"""자기 위치 추정과 지도 만들기.

EKF 하나로 네 가지 방법을 비교한다 (켜는 측정만 다름).
  - 추측 항법(dead reckoning): 바퀴 속도 + 자이로만 적분
  - GPS + 오도메트리 EKF: 지도 없이 GPS 로 보정
  - EKF-SLAM: 랜드마크(기둥) 거리·방위각으로 자기 위치와 지도를 함께 추정 (GPS 없음)
  - EKF-SLAM + GPS

상태 벡터 X = [x, y, θ, b, k, l1x, l1y, l2x, l2y, …]
  (b: 자이로 편향, k: 바퀴 속도계 배율, l: 랜드마크 위치 벡터) → SLAM 이 센서 오차도 스스로 보정한다
"""
import numpy as np

CHI2_GATE = 9.21     # 자유도 2, 99 %: 이 안이면 같은 랜드마크로 본다
CHI2_NEW = 25.0      # 이보다 멀면 새 랜드마크 후보
ADAPT = (15, 3.5, 4.0)  # 이상 감지: NIS 창 길이, 평균 한계 (정상 평균 2), 이상 상태 유지 시간 (s)
SLIP_K = 0.08           # 이상 상태에서 속도 잡음에 더하는 몫 (속도의 8 %, 빙판 헛돎 크기)
NP = 5               # 자세 부분 상태 수 (x, y, θ, b, k)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class EKF:
    def __init__(self, x0, y0, th0, use_lm=True, use_gps=False, filter_dynamic=True, name='slam', use_lane=False,
                 sig_v=(0.10, 0.02), sig_w=np.radians(0.4), sig_gps=2.5, est_scale=True,
                 gps_monitor=False, adaptive=False, use_lidar=False):
        self.name = name
        self.est_scale = est_scale   # False: 바퀴 속도계 배율을 1 로 고정 (비교 실험용)
        self.use_lm, self.use_gps, self.filter_dynamic = use_lm, use_gps, filter_dynamic
        self.use_lane = use_lane     # 카메라 차선 측정을 쓸지
        self.use_lidar = use_lidar   # LiDAR 스캔 정합 자세를 쓸지
        self.gps_monitor = gps_monitor   # GPS 혁신(innovation)을 창 단위 χ² 로 검사해 속임 신호를 찾을지
        self.adaptive = adaptive     # 랜드마크 혁신이 계속 크면 바퀴 배율의 불확실성을 키울지 (빙판 대응)
        self.gps_nis, self.lm_nis = [], []
        self.gps_block_until = -1.0
        self.anom_until = -1.0       # 이 시각까지 '모형이 틀렸다' 상태 (빙판 등)
        self.spoof_t = None
        self.t = 0.0
        self.s_hint = None
        self.sig_v, self.sig_w, self.sig_gps = sig_v, sig_w, sig_gps
        cap = NP + 2 * 64
        self.X = np.zeros(cap)
        self.P = np.zeros((cap, cap))
        self.n = NP
        self.X[:3] = (x0, y0, th0)
        self.X[4] = 1.0
        self.P[:NP, :NP] = np.diag([0.01, 0.01, 1e-4, np.radians(0.5) ** 2, 0.03 ** 2 if est_scale else 0.0])
        self.lm_cls = []
        self.tentative = []
        self.stats = dict(updates=0, new=0, rejected=0, gps=0, gps_rej=0, lidar=0, lidar_rej=0, adapt=0)

    # ---------- 공통 ----------
    @property
    def pose(self):
        return self.X[:3].copy()

    @property
    def n_lm(self):
        return (self.n - NP) // 2

    def landmarks(self):
        return self.X[NP:self.n].reshape(-1, 2).copy()

    def pos_sigma(self):
        return float(np.sqrt(max(self.P[0, 0] + self.P[1, 1], 0)))

    def _grow(self):
        cap = len(self.X)
        if self.n + 2 <= cap:
            return
        X = np.zeros(cap * 2)
        P = np.zeros((cap * 2, cap * 2))
        X[:cap], P[:cap, :cap] = self.X, self.P
        self.X, self.P = X, P

    # ---------- 예측: 오도메트리로 움직임 적분 ----------
    def predict(self, v, w, dt):
        self.t += dt
        x, y, th, b, k = self.X[:NP]
        n = self.n
        thm = th + 0.5 * (w - b) * dt
        vk = k * v
        self.X[0] += vk * np.cos(thm) * dt
        self.X[1] += vk * np.sin(thm) * dt
        self.X[2] = wrap(th + (w - b) * dt)
        F = np.eye(NP)
        F[0, 2] = -vk * np.sin(thm) * dt
        F[1, 2] = vk * np.cos(thm) * dt
        F[2, 3] = -dt
        F[0, 4] = v * np.cos(thm) * dt
        F[1, 4] = v * np.sin(thm) * dt
        P = self.P
        P[:NP, :n] = F @ P[:NP, :n]
        P[:n, :NP] = P[:n, :NP] @ F.T
        G = np.array([[np.cos(thm) * dt, 0], [np.sin(thm) * dt, 0], [0, dt], [0, 0], [0, 0]])
        sv = self.sig_v[0] + self.sig_v[1] * abs(v)
        if self.anomaly:                       # 바퀴가 헛도는 동안: 속도계를 덜 믿는다 (일시적 오차)
            sv = sv + SLIP_K * abs(v)
        P[:NP, :NP] += G @ np.diag([sv ** 2, self.sig_w ** 2]) @ G.T
        P[3, 3] += (np.radians(0.002) ** 2) * dt
        if self.est_scale:
            P[4, 4] += 1e-7 * dt

    # ---------- 칼만 갱신 (H 가 몇 개의 열에만 0 이 아닌 것을 이용) ----------
    def _update(self, idx, H, nu, R):
        n = self.n
        P = self.P
        PHt = P[:n, idx] @ H.T
        S = H @ PHt[idx] + R
        K = PHt @ np.linalg.inv(S)
        if self.anomaly:
            # 슈미트(Schmidt) 갱신: 바퀴 배율 k 는 '타이어 반지름' 같은 영구 값이므로,
            # 일시적인 헛돎 동안에는 측정으로 바꾸지 않는다 (K 의 k 행을 0 으로).
            K[4] = 0.0
            KHP = K @ PHt.T
            P[:n, :n] -= KHP + KHP.T - K @ S @ K.T   # 최적이 아닌 K 에도 맞는 공분산 갱신
        else:
            P[:n, :n] -= K @ S @ K.T
        self.X[:n] += K @ nu
        self.X[2] = wrap(self.X[2])
        P[:n, :n] = 0.5 * (P[:n, :n] + P[:n, :n].T)

    def gps(self, z):
        if not self.use_gps or z is None or self.t < self.gps_block_until:
            return
        nu = z - self.X[:2]
        S = self.P[:2, :2] + np.eye(2) * self.sig_gps ** 2
        nis = float(nu @ np.linalg.solve(S, nu))
        if self.gps_monitor:
            # 창 검사: 최근 10번의 NIS 합은 정상이면 χ²(20) 를 따른다. 99.9 % 한계 45.3 을 넘으면 속임 신호
            self.gps_nis = (self.gps_nis + [min(nis, 30.0)])[-10:]
            if len(self.gps_nis) == 10 and sum(self.gps_nis) > 45.3:
                self.gps_block_until = self.t + 60.0
                self.spoof_t = self.spoof_t or self.t
                self.stats['spoof_alarm'] = self.stats.get('spoof_alarm', 0) + 1
                self.gps_nis = []
                return
        if nis > 13.8:       # 한 번의 튀는 값 거르기 (χ²(2) 99.9 %)
            self.stats['gps_rej'] += 1
            return
        self._update(np.array([0, 1]), np.eye(2), nu, np.eye(2) * self.sig_gps ** 2)
        self.stats['gps'] += 1

    # ---------- LiDAR 스캔 정합으로 얻은 자세 (x, y, θ) ----------
    def pose_meas(self, z, R):
        if not self.use_lidar or z is None:
            return
        nu = np.array([z[0] - self.X[0], z[1] - self.X[1], wrap(z[2] - self.X[2])])
        S = self.P[:3, :3] + R
        if nu @ np.linalg.solve(S, nu) > 16.3:       # χ²(3) 99.9 %
            self.stats['lidar_rej'] += 1
            return
        self._update(np.arange(3), np.eye(3), nu, R)
        self.stats['lidar'] += 1

    # ---------- 일관성 검사용: 참 위치에 대한 NEES ----------
    def nees(self, x, y):
        e = self.X[:2] - [x, y]
        return float(e @ np.linalg.solve(self.P[:2, :2] + np.eye(2) * 1e-9, e))

    def cov2(self):
        return self.P[:2, :2].copy()

    def kidnap(self, dx, dy, dth=0.0):
        """위치 납치: 추정만 엉뚱한 곳으로 옮긴다 (재부팅 뒤 잘못 초기화된 경우). 필터는 여전히 자신만만하다."""
        self.X[0] += dx
        self.X[1] += dy
        self.X[2] = wrap(self.X[2] + dth)

    # ---------- 차선 측정: 지도(차로 중심선)에 대한 옆 위치와 각도 ----------
    def lane(self, z, road):
        """z = [d, ψ]. 예상값은 추정 위치 p 를 지도 기준선에 투영해서 얻는다:
        d̂ = (p - c(s))·n,  ψ̂ = θ - h(s)   (c: 기준선 위 점, n: 왼쪽 법선 벡터, h: 도로 방향).
        야코비안: ∂d̂/∂p = nᵀ,  ∂ψ̂/∂p = -κ tᵀ/(1-κd)  (κ: 도로 곡률, t: 도로 방향 단위벡터).
        곧은 길(κ=0)에서는 앞뒤(t 방향) 오차를 전혀 고치지 못하고, 굽은 길에서만 앞뒤 위치가 드러난다."""
        if not self.use_lane or z is None:
            return
        x, y, th = self.X[:3]
        s, d = road.project(x, y, self.s_hint)
        self.s_hint = s
        h = road.pose(s)[2]
        nu = np.array([z[0] - d, wrap(z[1] - wrap(th - h))])
        kap = road.curvature(s)
        g = -kap / max(1 - kap * d, 0.2)
        H = np.array([[-np.sin(h), np.cos(h), 0, 0, 0], [g * np.cos(h), g * np.sin(h), 1, 0, 0]])
        R = np.diag([0.15 ** 2, np.radians(0.6) ** 2])
        idx = np.arange(NP)
        S = H @ self.P[np.ix_(idx, idx)] @ H.T + R
        if nu @ np.linalg.solve(S, nu) > 13.8:
            self.stats['lane_rej'] = self.stats.get('lane_rej', 0) + 1
            return
        self._update(idx, H, nu, R)
        self.stats['lane'] = self.stats.get('lane', 0) + 1

    # ---------- 랜드마크 관측 (SLAM) ----------
    @staticmethod
    def _R(r):
        return np.diag([(0.12 + 0.012 * r) ** 2, np.radians(0.6) ** 2])

    def _h(self, j):
        """랜드마크 j 의 예상 관측(거리, 방위각)과 야코비안. 공간 벡터 d = l - p 로 계산."""
        x, y, th = self.X[:3]
        lx, ly = self.X[NP + 2 * j:NP + 2 + 2 * j]
        dx, dy = lx - x, ly - y
        q = dx * dx + dy * dy
        r = np.sqrt(q)
        zhat = np.array([r, wrap(np.arctan2(dy, dx) - th)])
        Hp = np.array([[-dx / r, -dy / r, 0, 0, 0], [dy / q, -dx / q, -1, 0, 0]])
        Hl = np.array([[dx / r, dy / r], [-dy / q, dx / q]])
        return zhat, np.hstack([Hp, Hl]), np.r_[0:NP, NP + 2 * j, NP + 1 + 2 * j]

    def observe(self, obs, t):
        if not self.use_lm:
            return
        x, y, th = self.X[:3]
        L = self.landmarks()
        used = set()
        for r, b, c in obs:
            if c == 3:                                   # 차량 (움직이는 물체)
                if self.filter_dynamic:
                    continue
                c = 0                                    # 걸러내지 않으면 기둥과 구별하지 못함
            z = np.array([r, b])
            best, bestd, second = None, np.inf, np.inf
            if len(L):
                near = np.flatnonzero(np.hypot(L[:, 0] - x, L[:, 1] - y) < r + 8)
                for j in near:
                    if j in used or self.lm_cls[j] != c:
                        continue
                    zhat, H, idx = self._h(j)
                    nu = z - zhat
                    nu[1] = wrap(nu[1])
                    S = H @ self.P[np.ix_(idx, idx)] @ H.T + self._R(r)
                    d2 = nu @ np.linalg.solve(S, nu)
                    if d2 < bestd:
                        second = bestd
                        best, bestd, bn, bH, bidx = j, d2, nu, H, idx
                    elif d2 < second:
                        second = d2
            if best is not None and bestd < CHI2_NEW:
                self._adapt(bestd)                       # 받아들였든 버렸든 '같은 랜드마크일 법한' 짝의 NIS 로 모형 점검
            if best is not None and bestd < CHI2_GATE and second < CHI2_GATE:
                self.stats['rejected'] += 1              # 두 랜드마크가 모두 그럴듯함 → 애매하면 쓰지 않는다
            elif best is not None and bestd < CHI2_GATE:
                self._update(bidx, bH, bn, self._R(r))
                used.add(best)
                self.stats['updates'] += 1
                x, y, th = self.X[:3]
            elif bestd > CHI2_NEW and not self.anomaly:   # 모형이 틀린 동안에는 새 랜드마크를 만들지 않는다
                self._tentative(z, c, t)
            else:
                self.stats['rejected'] += 1
        self.tentative = [e for e in self.tentative if t - e['t'] < 2.0]

    @property
    def anomaly(self):
        return self.adaptive and self.t < self.anom_until

    def _adapt(self, nis):
        """혁신 기반 이상 감지: 최근 15개 관측의 NIS 평균은 정상이면 약 2 (χ²(2) 의 평균).
        3.5 를 넘으면 오도메트리 모형이 틀렸다고 보고 4 초 동안
          (1) 속도 과정 잡음을 키우고 (일시적 오차는 잡음으로),
          (2) 바퀴 배율 k 는 얼려 두고 (영구 값은 건드리지 않음),
          (3) 새 랜드마크를 만들지 않는다 (틀린 자세로 지도를 더럽히지 않음)."""
        W, TH, HOLD = ADAPT
        self.lm_nis = (self.lm_nis + [nis])[-W:]   # 넣는 값은 같은 랜드마크일 법한 짝뿐 (NIS < 25)
        if not self.adaptive or len(self.lm_nis) < W:
            return
        if np.mean(self.lm_nis) > TH:
            if not self.anomaly:
                self.stats['adapt'] += 1
            self.anom_until = self.t + HOLD

    def _tentative(self, z, c, t):
        """새 랜드마크는 서로 다른 시각에 3번 보여야 지도에 넣는다 (잘못된 검출 거르기)."""
        x, y, th = self.X[:3]
        r, b = z
        p = np.array([x + r * np.cos(th + b), y + r * np.sin(th + b)])
        for i, e in enumerate(self.tentative):
            if e['c'] == c and np.hypot(*(e['p'] - p)) < 2.0 and t > e['t']:
                e['k'] += 1
                e['p'] = 0.5 * (e['p'] + p)
                e['t'] = t
                if e['k'] >= 3:
                    self._add(z, c)
                    del self.tentative[i]
                return
        self.tentative.append(dict(p=p, c=c, k=1, t=t))

    def _add(self, z, c):
        self._grow()
        x, y, th = self.X[:3]
        r, b = z
        a = th + b
        n = self.n
        self.X[n:n + 2] = (x + r * np.cos(a), y + r * np.sin(a))
        Gp = np.array([[1, 0, -r * np.sin(a), 0, 0], [0, 1, r * np.cos(a), 0, 0]])
        Gz = np.array([[np.cos(a), -r * np.sin(a)], [np.sin(a), r * np.cos(a)]])
        P = self.P
        P[n:n + 2, :n] = Gp @ P[:NP, :n]
        P[:n, n:n + 2] = P[n:n + 2, :n].T
        P[n:n + 2, n:n + 2] = Gp @ P[:NP, :NP] @ Gp.T + Gz @ self._R(r) @ Gz.T
        self.n += 2
        self.lm_cls.append(c)
        self.stats['new'] += 1


class LaneMapper:
    """인지한 차선 점을 추정 위치로 세계 좌표에 옮겨 0.5 m 격자에 쌓는다 → 차선 지도."""

    def __init__(self, cell=0.5):
        self.cell = cell
        self.cells = {}
        self.order = []

    def add(self, Pw, cls, t):
        keys = np.floor(Pw / self.cell).astype(np.int64)
        new = []
        for (i, j), p, c in zip(keys, Pw, cls):
            k = (int(i), int(j), int(c))
            e = self.cells.get(k)
            if e is None:
                e = [p[0], p[1], 1, int(c), t]
                self.cells[k] = e
                self.order.append(k)
                new.append(e)
            else:
                e[0] += p[0]
                e[1] += p[1]
                e[2] += 1
        return new

    def points(self):
        E = [self.cells[k] for k in self.order]
        return np.array([[e[0] / e[2], e[1] / e[2], e[3], e[4]] for e in E]) if E else np.zeros((0, 4))


class Tracker:
    """차량 추적: 세계 좌표의 등속 칼만 필터 (상태 x, y, vx, vy)."""

    def __init__(self):
        self.tracks = {}

    def update(self, dets, pose, t, dt):
        x, y, th = pose
        c, s = np.cos(th), np.sin(th)
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        Q = np.diag([0.05, 0.05, 0.5, 0.5]) * dt
        for tr in self.tracks.values():
            tr['X'] = F @ tr['X']
            tr['P'] = F @ tr['P'] @ F.T + Q
        H = np.array([[1.0, 0, 0, 0], [0, 1, 0, 0]])
        for d in dets:
            zw = np.array([x + c * d['x'] - s * d['y'], y + s * d['x'] + c * d['y']])
            tr = self.tracks.get(d['id'])
            if tr is None:
                self.tracks[d['id']] = dict(X=np.r_[zw, 0, 0], P=np.diag([0.5, 0.5, 25, 25]), t=t,
                                            yaw=th + d['yaw'], fwd=d['fwd'])
                continue
            R = np.eye(2) * 0.3 ** 2
            S = H @ tr['P'] @ H.T + R
            K = tr['P'] @ H.T @ np.linalg.inv(S)
            tr['X'] = tr['X'] + K @ (zw - H @ tr['X'])
            tr['P'] = (np.eye(4) - K @ H) @ tr['P']
            tr['t'] = t
            tr['yaw'] = th + d['yaw']
        for k in [k for k, tr in self.tracks.items() if t - tr['t'] > 1.0]:
            del self.tracks[k]
