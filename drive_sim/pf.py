"""입자 필터 위치 인식 (Monte Carlo Localization, AMCL 과 같은 방식).

미리 측량한 지도(기둥·신호등·표지판 위치, 측량 오차 0.1 m)가 있을 때, 차가 있을 법한 자세 N 개(입자)를
동시에 굴리고, 카메라가 본 랜드마크가 지도와 잘 맞는 입자에 큰 가중치를 준다.

  예측:  입자마다 오도메트리에 잡음을 섞어 움직인다 (가능성의 구름이 퍼진다)
  갱신:  w_i ∝ w_i · Π_j p(z_j | 입자 i)   — 관측점을 입자의 자세로 세계에 옮겨 가장 가까운 지도 점까지 거리로 우도 계산
  재표본: 유효 입자 수 neff = 1 / Σ w_i²  가 N/2 보다 작아지면 가중치에 비례해 다시 뽑는다
  납치 복구 (Augmented MCL): 우도의 단기 평균 w_fast 가 장기 평균 w_slow 보다 확 떨어지면
         '지금 믿는 곳이 틀렸다'는 신호 → 도로 위 아무 곳에나 새 입자를 뿌린다.

EKF 는 가우스 분포 하나(봉우리 하나)만 표현하지만 입자 필터는 여러 가설을 동시에 품을 수 있다.
"""
import numpy as np
from scipy.spatial import cKDTree

from world import LANES


INJECT_AFTER = 15       # 관측 15번 (약 1.5 초)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class MCL:
    def __init__(self, world, x0, y0, th0, n=400, seed=0, map_noise=0.1, inject=True, sigma=0.6):
        self.w = world
        self.rng = np.random.default_rng(seed + 101)
        self.n = n
        M = world.landmarks + self.rng.normal(0, map_noise, world.landmarks.shape)
        self.map_cls = world.lm_cls
        self.trees = {c: (cKDTree(M[self.map_cls == c]), M[self.map_cls == c]) for c in np.unique(self.map_cls)}
        self.Pt = np.column_stack([x0 + self.rng.normal(0, 0.2, n), y0 + self.rng.normal(0, 0.2, n),
                                   th0 + self.rng.normal(0, 0.01, n)])
        self.K = 1.0 + self.rng.normal(0, 0.02, n)   # 입자마다 바퀴 배율 가설 (EKF 의 k 와 같은 역할)
        self.W = np.full(n, 1.0 / n)
        self.inject = inject
        self.sigma = sigma
        self.w_slow = self.w_fast = None
        self.a_slow, self.a_fast = 0.02, 0.3
        self.neff = float(n)
        self.n_resample = 0
        self.n_injected = 0
        self.last_inject = 0
        self.low = 0            # 우도가 낮은 상태가 연달아 몇 번째인가
        self.boost = 1.0        # 국소 확산 배율 (1 이면 평소)
        self.stats = {}
        self.name = 'pf'

    # ---------- 예측 ----------
    def predict(self, v, w, dt):
        r = self.rng
        n = self.n
        b = self.boost       # 우도가 떨어지면 먼저 '가까운 곳'을 넓게 찾는다 (바퀴 헛돎 등)
        # 바퀴 배율 가설이 천천히 걷는다. 우도가 떨어지면 크게 걸어 '헛도는 비율'까지 찾아낸다.
        self.K = np.clip(self.K + r.normal(0, 0.0015 * b * b, n) + 0.002 * (1.0 - self.K), 0.7, 1.3)
        vv = v * self.K * (1 + r.normal(0, 0.01, n)) + r.normal(0, 0.08 * b, n)
        ww = w + r.normal(0, np.radians(0.6), n)
        th = self.Pt[:, 2] + 0.5 * ww * dt
        self.Pt[:, 0] += vv * np.cos(th) * dt
        self.Pt[:, 1] += vv * np.sin(th) * dt
        self.Pt[:, 2] = wrap(self.Pt[:, 2] + ww * dt)

    # ---------- 갱신 ----------
    def observe(self, obs):
        obs = [o for o in obs if o[2] in self.trees]
        if not obs:
            return
        Z = np.array([(r * np.cos(b), r * np.sin(b)) for r, b, _ in obs])
        C = np.array([c for _, _, c in obs])
        rr = np.hypot(Z[:, 0], Z[:, 1])
        c, s = np.cos(self.Pt[:, 2]), np.sin(self.Pt[:, 2])
        GX = self.Pt[:, 0:1] + c[:, None] * Z[None, :, 0] - s[:, None] * Z[None, :, 1]   # (n, m)
        GY = self.Pt[:, 1:2] + s[:, None] * Z[None, :, 0] + c[:, None] * Z[None, :, 1]
        ll = np.zeros(self.n)
        for cls in np.unique(C):
            k = C == cls
            tree = self.trees[cls][0]
            d, _ = tree.query(np.column_stack([GX[:, k].ravel(), GY[:, k].ravel()]))
            d = d.reshape(self.n, -1)
            sig = self.sigma + 0.015 * rr[k][None, :]
            ll += np.log(0.02 + np.exp(-0.5 * (d / sig) ** 2)).sum(1)          # 잘못된 검출도 견딤 (혼합 모형)
        self._weigh(ll, len(Z))

    def lane(self, z, road, s_hint):
        """차선 측정 (옆 위치 d, 차선에 대한 각 ψ) 의 우도. 입자마다 도로에 투영."""
        if z is None:
            return
        S = road.ss
        # 입자들이 모여 있는 근처만 본다 (가장 무거운 입자의 s 주변)
        j = int(np.argmax(self.W))
        s0, _ = road.project(self.Pt[j, 0], self.Pt[j, 1], s_hint)
        idx = (np.arange(-200, 200) + int(s0 / 0.25)) % len(S)
        dx = self.Pt[:, 0:1] - road.sx[idx][None]
        dy = self.Pt[:, 1:2] - road.sy[idx][None]
        k = np.argmin(dx * dx + dy * dy, 1)
        h = road.sh[idx][k]
        d = -dx[np.arange(self.n), k] * np.sin(h) + dy[np.arange(self.n), k] * np.cos(h)
        psi = wrap(self.Pt[:, 2] - h)
        ll = np.log(0.02 + np.exp(-0.5 * ((d - z[0]) / 0.25) ** 2 - 0.5 * (wrap(psi - z[1]) / np.radians(1.5)) ** 2))
        self._weigh(ll, 1, track=False)

    def gps(self, z, sigma=3.0):
        if z is None:
            return
        d2 = ((self.Pt[:, :2] - z) ** 2).sum(1)
        self._weigh(np.log(0.01 + np.exp(-0.5 * d2 / sigma ** 2)), 1, track=False)

    def _weigh(self, ll, m, track=True):
        if track:
            # 납치 감지용: 관측 하나당 평균 우도 (가중 평균)
            lik = float(self.W @ np.exp(ll / max(m, 1)))
            if self.w_slow is None:
                self.w_slow = self.w_fast = lik
            self.w_slow += self.a_slow * (lik - self.w_slow)
            self.w_fast += self.a_fast * (lik - self.w_fast)
            ratio = self.w_fast / max(self.w_slow, 1e-300)
            self.low = self.low + 1 if ratio < 0.5 else 0
            self.boost = 3.0 if ratio < 0.7 else 1.0
        lw = np.log(self.W + 1e-300) + ll
        lw -= lw.max()
        W = np.exp(lw)
        self.W = W / W.sum()
        self.neff = float(1.0 / (self.W ** 2).sum())
        if self.neff < self.n / 2 or (track and self._inject_ratio() > 0):
            self._resample(track)

    def _inject_ratio(self):
        if not self.inject or self.w_slow is None or self.w_slow <= 0:
            return 0.0
        if self.low < INJECT_AFTER:
            # 2 단계 복구: 국소 확산으로도 1.5 초 넘게 우도가 회복되지 않을 때만 지도 전체에 뿌린다.
            # (터널처럼 같은 표지판이 50 m 마다 반복되는 곳에서 일찍 뿌리면 '닮은 곳'으로 잘못 뛴다)
            return 0.0
        return max(0.0, 1.0 - self.w_fast / self.w_slow - 0.5)     # 0.5: 작은 흔들림에는 뿌리지 않는다

    def _resample(self, track):
        n, r = self.n, self.rng
        u = (r.random() + np.arange(n)) / n                          # 계통 재표본 (systematic)
        idx = np.minimum(np.searchsorted(np.cumsum(self.W), u), n - 1)
        self.Pt = self.Pt[idx]
        self.K = self.K[idx]
        k = int(round(self._inject_ratio() * n)) if track else 0
        if k:
            rd = self.w.road
            s = r.uniform(0, rd.L, k)
            lane = r.choice([LANES[0], LANES[1]], k) + r.normal(0, 0.5, k)
            P = rd.points(s, lane)
            h = np.array([rd.pose(u_)[2] for u_ in s]) + r.normal(0, 0.03, k)
            j = r.choice(n, k, replace=False)
            self.Pt[j] = np.column_stack([P, h])
            self.K[j] = 1.0 + r.normal(0, 0.02, k)
            self.n_injected += k
            self.last_inject = k
        else:
            self.last_inject = 0
        self.W = np.full(n, 1.0 / n)
        if k:
            # 사전 확률: '납치'는 드문 일이다. 새로 뿌린 입자는 가중치 1/10 로 시작해
            # 여러 번의 관측에서 꾸준히 더 잘 맞아야만 주도권을 잡는다 (닮은 곳으로 튀는 것을 막음).
            self.W[j] *= 0.1
            self.W /= self.W.sum()
        self.n_resample += 1

    # ---------- 결과 ----------
    @property
    def pose(self):
        x, y = self.W @ self.Pt[:, :2]
        th = np.arctan2(self.W @ np.sin(self.Pt[:, 2]), self.W @ np.cos(self.Pt[:, 2]))
        return np.array([x, y, th])

    @property
    def X(self):
        return self.pose

    def pos_sigma(self):
        m = self.W @ self.Pt[:, :2]
        D = self.Pt[:, :2] - m
        return float(np.sqrt(self.W @ (D ** 2).sum(1)))

    def cov2(self):
        m = self.W @ self.Pt[:, :2]
        D = self.Pt[:, :2] - m
        return (D * self.W[:, None]).T @ D

    def kidnap(self, dx, dy, dth=0.0):
        self.Pt[:, 0] += dx
        self.Pt[:, 1] += dy
        self.Pt[:, 2] = wrap(self.Pt[:, 2] + dth)

    def sample(self, k=80):
        idx = np.linspace(0, self.n - 1, k).astype(int)
        return self.Pt[idx]
