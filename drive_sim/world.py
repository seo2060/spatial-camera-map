"""도로 세계: 4차로 순환 도로, 교차로와 신호등, 속도 제한 구역, 터널, 가로등 기둥(SLAM 랜드마크).

좌표계: x 동쪽, y 북쪽 (m). 도로는 기준선(중앙선)의 호 길이 s 와 왼쪽 거리 d 로 나타낸다.
점 = 기준선 위치 p(s) + d · n(s),  n(s) = (-sin h, cos h) 는 진행 방향의 왼쪽 단위 법선 벡터.
우리 방향(반시계 방향)은 d < 0 쪽 두 차로, 반대 방향은 d > 0 쪽 두 차로다.
"""
import numpy as np

LANE_W = 3.5
LANES = {0: -1.75, 1: -5.25, 2: 1.75, 3: 5.25}   # 차로 중심의 d. 0, 1: 우리 방향, 2, 3: 반대 방향
EDGE_D = 7.0
TUNNEL_D = 10.5      # 터널 벽의 |d|
DASH, GAP = 3.0, 5.0


class Road:
    def __init__(self, W=360.0, H=240.0, r=30.0):
        self.W, self.H, self.r = W, H, r
        segs = []
        x, y, h = -W / 2 + r, -H / 2, 0.0
        for straight in (W - 2 * r, H - 2 * r, W - 2 * r, H - 2 * r):
            segs.append((x, y, h, straight, 0.0))
            x, y = x + straight * np.cos(h), y + straight * np.sin(h)
            arc = np.pi / 2 * r
            segs.append((x, y, h, arc, 1.0 / r))
            x, y, h = self._arc_end(x, y, h, arc, 1.0 / r)
        self.segs = segs
        self.starts = np.cumsum([0] + [s[3] for s in segs])[:-1]
        self.L = float(sum(s[3] for s in segs))
        # 촘촘한 표본 (투영용)
        self.ss = np.arange(0, self.L, 0.25)
        P = np.array([self.pose(s) for s in self.ss])
        self.sx, self.sy, self.sh = P[:, 0], P[:, 1], P[:, 2]
        # 교차로: 터널이 있는 위쪽을 뺀 세 직선 구간의 가운데 (바깥쪽 = 우리 방향 오른쪽으로 옆길)
        self.junctions = [float(self.starts[i] + segs[i][3] / 2) for i in (0, 2, 6)]
        # 속도 제한: 오른쪽 직선 전체가 어린이 보호구역(30 km/h), 나머지 50 km/h
        self.zone30 = (float(self.starts[2]), float(self.starts[2] + segs[2][3]))
        # 터널(GPS 끊김): 위쪽 직선의 가운데 200 m
        self.tunnel = (float(self.starts[4] + 50), float(self.starts[4] + 250))

    @staticmethod
    def _arc_end(x, y, h, u, k):
        h2 = h + k * u
        return x + (np.sin(h2) - np.sin(h)) / k, y - (np.cos(h2) - np.cos(h)) / k, h2

    def pose(self, s):
        s = s % self.L
        i = int(np.searchsorted(self.starts, s, side='right') - 1)
        x, y, h, length, k = self.segs[i]
        u = s - self.starts[i]
        if k == 0:
            return np.array([x + u * np.cos(h), y + u * np.sin(h), h])
        return np.array(self._arc_end(x, y, h, u, k))

    def curvature(self, s):
        s = s % self.L
        i = int(np.searchsorted(self.starts, s, side='right') - 1)
        return self.segs[i][4]

    def point(self, s, d):
        x, y, h = self.pose(s)
        return np.array([x - d * np.sin(h), y + d * np.cos(h)])

    def points(self, S, d):
        P = np.array([self.pose(s) for s in np.atleast_1d(S)])
        d = np.broadcast_to(d, len(P))
        return np.column_stack([P[:, 0] - d * np.sin(P[:, 2]), P[:, 1] + d * np.cos(P[:, 2])])

    def project(self, x, y, s_hint=None, window=30.0):
        """점 (x, y) → 가장 가까운 기준선 위치 s 와 왼쪽 거리 d (벡터의 내적으로 계산)."""
        if s_hint is None:
            idx = np.arange(len(self.ss))
        else:
            n = int(window / 0.25)
            c = int((s_hint % self.L) / 0.25)
            idx = np.arange(c - n, c + n) % len(self.ss)
        dx, dy = x - self.sx[idx], y - self.sy[idx]
        j = idx[np.argmin(dx * dx + dy * dy)]
        h = self.sh[j]
        t = (x - self.sx[j]) * np.cos(h) + (y - self.sy[j]) * np.sin(h)        # 진행 방향 성분
        d = -(x - self.sx[j]) * np.sin(h) + (y - self.sy[j]) * np.cos(h)       # 왼쪽 법선 성분
        return (self.ss[j] + t) % self.L, d

    def ds(self, a, b):
        """a 에서 b 까지 앞쪽 방향 거리 (순환)."""
        return (b - a) % self.L

    def speed_limit(self, s):
        return 30.0 if self.zone30[0] <= s % self.L < self.zone30[1] else 50.0

    def in_tunnel(self, s):
        return bool(self.tunnel[0] <= s % self.L < self.tunnel[1])

    def near_junction(self, s, margin):
        return any(abs(((s - j + self.L / 2) % self.L) - self.L / 2) < margin for j in self.junctions)


class World:
    """정적인 지도 요소(차선 표시, 도로 경계, 기둥, 신호등, 표지판)와 신호 주기."""

    def __init__(self, road=None, pole_spacing=22.0, seed=0):
        self.road = road or Road()
        rd = self.road
        rng = np.random.default_rng(seed)
        jw, rc = 7.0, 8.0                       # 옆길 반폭, 연석 모서리 반지름
        mouth = jw + rc
        # ---- 차선 표시 점 (인지와 렌더링용, 1 m 간격) ----
        S = np.arange(0, rd.L, 0.5)
        mk = []   # (x, y, cls) cls: 0 흰 차선, 1 도로 경계(주황), 2 반대 방향 차선(보라), 3 중앙선(흰 실선), 4 정지선
        def add(P, c):
            mk.append(np.column_stack([P, np.full(len(P), c)]))
        dash = (S % (DASH + GAP)) < DASH
        add(rd.points(S[dash], -LANE_W), 0)
        add(rd.points(S[dash], +LANE_W), 2)
        add(rd.points(S, -0.12), 3)
        add(rd.points(S, +0.12), 3)
        add(rd.points(S, +EDGE_D), 1)
        open_ = np.array([rd.near_junction(s, mouth) for s in S])
        add(rd.points(S[~open_], -EDGE_D), 1)
        self.junction_geo = []
        for sj in rd.junctions:
            x, y, h = rd.pose(sj)
            c, sn = np.cos(h), np.sin(h)
            to_w = lambda u, v: np.column_stack([x + u * c - v * sn, y + u * sn + v * c])
            a = np.linspace(np.pi / 2, 0, 20)          # 연석 모서리 (오른쪽으로 꺾이는 주황 곡선)
            add(to_w(-mouth + rc * np.cos(a), -mouth + rc * np.sin(a)), 1)
            a = np.linspace(np.pi, np.pi / 2, 20)
            add(to_w(mouth + rc * np.cos(a), -mouth + rc * np.sin(a)), 1)
            v = np.arange(-mouth, -70, -0.5)
            add(to_w(np.full(len(v), -jw), v), 1)
            add(to_w(np.full(len(v), jw), v), 1)
            vd = v[(np.abs(v) % (DASH + GAP)) < DASH]
            add(to_w(np.zeros(len(vd)), vd), 2)
            u = np.arange(-EDGE_D, 0, 0.35)             # 정지선 (우리 방향, 교차로 앞 10 m)
            add(rd.points(np.full(len(u), sj - 10), u), 4)
            add(rd.points(np.full(len(u), sj + 10), -u), 4)
            self.junction_geo.append(dict(s=sj, stop_s=sj - 10, stop_s_back=sj + 10))
        self.marks = np.vstack(mk)
        # ---- 랜드마크 (가로등 기둥, 신호등 기둥, 표지판) ----
        lm, cls = [], []
        t0, t1 = rd.tunnel
        for side in (-1, 1):
            s = rng.uniform(0, pole_spacing)
            while s < rd.L:
                if t0 - 5 < s % rd.L < t1 + 5:               # 터널 안에는 기둥이 없다
                    s += pole_spacing
                    continue
                if not (side < 0 and rd.near_junction(s, mouth + 2)):
                    lm.append(rd.point(s, side * rng.uniform(8.5, 10.0)))
                    cls.append(0)
                s += pole_spacing * rng.uniform(0.8, 1.2)
        self.lights = []
        for k, sj in enumerate(rd.junctions):
            lm.append(rd.point(sj + mouth + 3, -9.0))   # 신호등 기둥
            cls.append(1)
            heads = [rd.point(sj + 12, d) for d in (-1.75, -3.5, -5.25)]
            self.lights.append(dict(s=sj, stop_s=sj - 10, pole=len(lm) - 1, heads=[h.tolist() for h in heads],
                                    offset=float(rng.uniform(0, sum(self.CYCLE)))))
        for s in np.arange(t0 + 25, t1 - 10, 50.0):          # 터널 비상 대피 표지 (오른쪽 벽, 50 m 마다)
            lm.append(rd.point(s, -TUNNEL_D + 0.3))
            cls.append(0)
        self.signs = []
        z0, z1 = rd.zone30
        for s, lim in ((z0 - 25, 30), (z1 - 5, 50)):
            lm.append(rd.point(s, -8.6))
            cls.append(2)
            self.signs.append(dict(s=s, limit=lim, lm=len(lm) - 1))
        self.landmarks = np.array(lm)
        self.lm_cls = np.array(cls)
        self.n_static_lm = len(lm)
        # ---- LiDAR 가 보는 벽: 터널 벽, 길가 건물 (선분 x1 y1 x2 y2) ----
        self.walls = self._walls(rng, mouth)

    def _walls(self, rng, mouth):
        rd = self.road
        W = []
        t0, t1 = rd.tunnel
        for side in (-1, 1):                                    # 터널 벽: 매끈한 평행 벽 (복도)
            S = np.arange(t0, t1 + 0.1, 4.0)
            P = rd.points(S, side * TUNNEL_D)
            W += [np.r_[P[i], P[i + 1]] for i in range(len(P) - 1)]
        for i in (0, 2, 4, 6):                                  # 곧은 길 양쪽 건물 (터널, 옆길 입구 제외)
            a, length = rd.starts[i], rd.segs[i][3]
            for side in (-1, 1):
                s = a + rng.uniform(5, 20)
                while s < a + length - 15:
                    ln = rng.uniform(12, 35)
                    e = min(s + ln, a + length - 5)
                    bad = (t0 - 10 < e and s < t1 + 10) or (side < 0 and any(
                        s - mouth - 5 < j < e + mouth + 5 for j in rd.junctions))
                    if not bad:
                        d0 = side * rng.uniform(14, 24)
                        depth = side * rng.uniform(8, 15)
                        c = rd.points(np.array([s, e, e, s]), np.array([d0, d0, d0 + depth, d0 + depth]))
                        W += [np.r_[c[k], c[(k + 1) % 4]] for k in range(4)]
                    s = e + rng.uniform(6, 25)
        return np.array(W)

    # 신호 주기: 초록 18 s, 노랑 3 s, 빨강 22 s
    CYCLE = (18.0, 3.0, 22.0)

    def light_state(self, k, t):
        g, y, r = self.CYCLE
        u = (t + self.lights[k]['offset']) % (g + y + r)
        return 'green' if u < g else ('yellow' if u < g + y else 'red')
