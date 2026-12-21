"""센서: 바퀴 속도계, 자이로, GPS, 카메라 인지(차선 점, 기둥·신호등·표지판, 차량, 신호 색).

모든 인지 결과는 차 좌표계(x 앞, y 왼쪽)로 나온다. 차 좌표 = Rᵀ (세계 좌표 - 차 위치).
"""
import numpy as np


def to_vehicle(P, x, y, th):
    c, s = np.cos(th), np.sin(th)
    dx, dy = P[:, 0] - x, P[:, 1] - y
    return np.column_stack([c * dx + s * dy, -s * dx + c * dy])


def to_world(Q, x, y, th):
    c, s = np.cos(th), np.sin(th)
    return np.column_stack([x + c * Q[:, 0] - s * Q[:, 1], y + s * Q[:, 0] + c * Q[:, 1]])


def _blocked(p, q, segs):
    """선분 p→q 가 선분들 중 하나와 만나는가 (2차원 외적의 부호로 판정)."""
    A, B = segs[:, :2], segs[:, 2:]
    def cr(o, a, b):
        return (a[..., 0] - o[..., 0]) * (b[..., 1] - o[..., 1]) - (a[..., 1] - o[..., 1]) * (b[..., 0] - o[..., 0])
    d1, d2 = cr(A, B, p[None]), cr(A, B, q[None])
    d3, d4 = cr(p[None], q[None], A), cr(p[None], q[None], B)
    return bool(np.any((d1 * d2 < 0) & (d3 * d4 < 0)))


class Sensors:
    def __init__(self, world, seed=0, gps_sigma=2.0, gyro_bias_deg=0.15, odo_scale=0.012,
                 lm_range=40.0, clutter=0.3, miss=0.1):
        self.w = world
        self.rng = np.random.default_rng(seed)
        self.gps_sigma = gps_sigma
        self.gyro_bias = np.radians(gyro_bias_deg)
        self.odo_scale = odo_scale
        self.gps_bias = np.zeros(2)
        self.lm_range, self.clutter, self.miss = lm_range, clutter, miss
        self.gps_enabled = True

    # ---------- 고유 감각 (오도메트리) ----------
    def odometry(self, v, omega, slip=0.0):
        """slip: 빙판에서 바퀴가 헛도는 비율 (바퀴 속도계가 실제보다 크게 읽는다)."""
        r = self.rng
        return (v * (1 + self.odo_scale) * (1 + slip) + r.normal(0, 0.05 + 0.3 * slip),
                omega + self.gyro_bias + r.normal(0, np.radians(0.3)))

    # ---------- GPS (1 Hz, 터널에서 끊김) ----------
    def gps(self, x, y, s, offset=None):
        """offset: GPS 속임 신호가 더한 가짜 이동 (m)."""
        self.gps_bias += self.rng.normal(0, 0.15, 2)          # 천천히 변하는 오차 (다중 경로)
        self.gps_bias *= 0.98
        if not self.gps_enabled or self.w.road.in_tunnel(s):
            return None
        z = np.array([x, y]) + self.gps_bias + self.rng.normal(0, self.gps_sigma, 2)
        return z if offset is None else z + offset

    # ---------- 차선 인지의 요약: 차로 안 옆 위치와 차선에 대한 각도 (10 Hz) ----------
    def lane_offset(self, x, y, th, s_hint):
        """카메라가 본 차선으로 잰 [기준선에서 왼쪽 거리 d, 차선 방향에 대한 차의 각 ψ].
        교차로 안에서는 차선이 없어 None. 지도의 차로 번호는 안다고 가정한다."""
        rd = self.w.road
        s, d = rd.project(x, y, s_hint)
        if rd.near_junction(s, 9.0):
            return None
        psi = (th - rd.pose(s)[2] + np.pi) % (2 * np.pi) - np.pi
        return np.array([d + self.rng.normal(0, 0.08), psi + self.rng.normal(0, np.radians(0.4))])

    # ---------- 랜드마크 (기둥, 신호등 기둥, 표지판): 거리-방위각 ----------
    def landmarks(self, x, y, th, extra=None):
        """반환: [(거리, 방위각, 종류)] — 번호는 주지 않는다 (SLAM 이 스스로 짝을 찾아야 함).
        extra: 함께 점으로 검출되는 물체(차량)의 세계 좌표. 실험 3 에서만 넣는다."""
        r = self.rng
        P = self.w.landmarks
        cls = self.w.lm_cls
        if extra is not None and len(extra):
            P = np.vstack([P, extra])
            cls = np.r_[cls, np.full(len(extra), 3)]
        d = P - [x, y]
        rng_ = np.hypot(d[:, 0], d[:, 1])
        ok = (rng_ < self.lm_range) & (rng_ > 1.0) & (r.random(len(P)) > self.miss)
        b = np.arctan2(d[ok, 1], d[ok, 0]) - th
        rr = rng_[ok]
        rr = rr + r.normal(0, 0.1 + 0.01 * rr)
        b = b + r.normal(0, np.radians(0.5), len(b))
        out = [(a, (bb + np.pi) % (2 * np.pi) - np.pi, int(c)) for a, bb, c in zip(rr, b, cls[ok])]
        for _ in range(r.poisson(self.clutter)):                # 잘못된 검출 (그림자, 보행자 등)
            out.append((r.uniform(3, self.lm_range), r.uniform(-np.pi, np.pi), 0))
        return out

    # ---------- 차선 인지: 앞 60 m, 옆 15 m 안의 표시 점 ----------
    def lane_points(self, x, y, th, step=2):
        M = self.w.marks
        Q = to_vehicle(M[:, :2], x, y, th)
        ok = (Q[:, 0] > -8) & (Q[:, 0] < 60) & (np.abs(Q[:, 1]) < 16)
        idx = np.flatnonzero(ok)[::step]
        Q = Q[idx]
        rng = np.hypot(Q[:, 0], Q[:, 1])
        Q = Q + self.rng.normal(0, 1, Q.shape) * (0.04 + 0.003 * rng)[:, None]
        return Q, M[idx, 2].astype(int)

    # ---------- 차량 인지 ----------
    def vehicles(self, x, y, th, cars):
        out = []
        for c in cars:
            cx, cy, ch = c.pose()
            q = to_vehicle(np.array([[cx, cy]]), x, y, th)[0]
            dist = np.hypot(*q)
            if dist < 70 and q[0] > -25:
                q = q + self.rng.normal(0, 0.15 + 0.004 * dist, 2)
                out.append(dict(id=c.id, x=q[0], y=q[1], yaw=ch - th + self.rng.normal(0, 0.03),
                                fwd=c.fwd))
        return out

    # ---------- 보행자·라바콘 인지 (카메라): 가리개 뒤는 못 본다 ----------
    def objects(self, x, y, th, items, occluders):
        """items: [(종류, 번호, wx, wy)]. 시야 ±60°, 60 m. 차에서 물체까지 선분이 가리개와 만나면 안 보임."""
        out = []
        p = np.array([x, y])
        for kind, oid, wx, wy in items:
            q = to_vehicle(np.array([[wx, wy]]), x, y, th)[0]
            dist = np.hypot(*q)
            if dist > 60 or q[0] < 1 or abs(np.arctan2(q[1], q[0])) > np.radians(60):
                continue
            if len(occluders) and _blocked(p, np.array([wx, wy]), occluders):
                continue
            if self.rng.random() < 0.08:                      # 놓침
                continue
            q = q + self.rng.normal(0, 0.1 + 0.005 * dist, 2)
            out.append(dict(kind=kind, id=oid, x=q[0], y=q[1]))
        return out

    # ---------- 신호 색, 속도 표지판 ----------
    def traffic_light(self, s, t):
        rd = self.w.road
        best = None
        for k, L in enumerate(self.w.lights):
            ahead = rd.ds(s, L['stop_s'])
            if ahead < 90 and (best is None or ahead < best[1]):
                best = (k, ahead)
        if best is None:
            return None
        return dict(k=best[0], state=self.w.light_state(best[0], t))

    def speed_sign(self, s):
        rd = self.w.road
        for sg in self.w.signs:
            if rd.ds(s, sg['s']) < 30:
                return sg['limit']
        return None
