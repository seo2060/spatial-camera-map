"""2D LiDAR, 점유 격자 지도(log-odds), 스캔 정합(상관 탐색) — 레이저 SLAM.

LiDAR 한 빔:  점 p + t·u  (u = 빔 방향 단위벡터) 가 처음 부딪히는 곳까지의 거리 t.
  - 선분 A→B:  p + t·u = A + λ(B-A)  →  t = (A-p)×(B-A) / (u×(B-A)),  λ = (A-p)×u / (u×(B-A))   (2차원 외적)
  - 원(기둥, 사람):  t = (c-p)·u - √(r² - h²),  h = 빔과 중심의 수직 거리

점유 격자: 칸마다 '물체가 있을 로그 오즈' l = log(p/(1-p)) 를 더해 간다 (베이즈 갱신이 덧셈이 된다).
  빔이 지나간 칸 l += L_FREE (비었다는 증거),  빔 끝 칸 l += L_OCC (물체가 있다는 증거).
  움직이는 물체가 떠나면 빔이 그 칸을 다시 지나가며 l 이 줄어든다 → 지도에서 저절로 지워진다.

스캔 정합(Olson 의 상관 스캔 정합): 예상 자세 주변의 (Δx, Δy, Δθ) 격자를 모두 시험해
  각 후보에서 스캔 점들이 지도의 벽과 얼마나 겹치는지(우도) 계산하고, 우도를 확률로 바꿔
  평균(정합 자세)과 공분산(얼마나 확실한가)을 구한다. 공분산의 고유벡터가 '잘 안 정해지는 방향'이다.
"""
import numpy as np
from scipy.ndimage import distance_transform_edt

L_FREE, L_OCC, L_MIN, L_MAX = -0.4, 0.9, -4.0, 4.0


def cross2(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def box_segments(x, y, h, length, width):
    """중심 (x, y), 방향 h 인 직사각형의 네 변 (선분 4개)."""
    c, s = np.cos(h), np.sin(h)
    hl, hw = length / 2, width / 2
    P = np.array([[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]])
    W = np.column_stack([x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]])
    return np.array([np.r_[W[k], W[(k + 1) % 4]] for k in range(4)])


class Lidar:
    """수평 2D LiDAR (지붕 위, 360°). 반환 거리와 각 빔이 맞힌 물체 종류(0 정적, 1 차량, 2 보행자, 3 콘)."""

    def __init__(self, n=360, rmax=60.0, sigma=0.03, seed=0, seg_acc=0.95):
        self.n, self.rmax, self.sigma = n, rmax, sigma
        self.ang = np.linspace(-np.pi, np.pi, n, endpoint=False)
        self.rng = np.random.default_rng(seed)
        self.seg_acc = seg_acc          # 점 구름 분할(차량/보행자 판별)이 맞을 확률

    def scan(self, x, y, th, segs, seg_kind, circles, circ_kind, seg_oid=None, circ_oid=None):
        """segs (M,4), circles (K,3)=(cx, cy, r). 반환 r (n,), kind (n,), oid (n,) — 안 맞으면 r = rmax, kind = oid = -1.
        oid: 맞힌 물체의 번호 (호출한 쪽이 정한 번호, 분석용)."""
        seg_oid = np.full(len(segs), -1) if seg_oid is None else seg_oid
        circ_oid = np.full(len(circles), -1) if circ_oid is None else circ_oid
        oid = np.full(self.n, -1)
        p = np.array([x, y])
        U = np.column_stack([np.cos(th + self.ang), np.sin(th + self.ang)])        # (n, 2)
        r = np.full(self.n, self.rmax)
        kind = np.full(self.n, -1)
        if len(segs):
            A, B = segs[:, :2], segs[:, 2:]
            near = np.minimum(np.hypot(*(A - p).T), np.hypot(*(B - p).T)) < self.rmax + 40
            A, B, sk, so = A[near], B[near], seg_kind[near], seg_oid[near]
            if len(A):
                E = B - A                                                           # (M, 2)
                den = cross2(U[:, None, :], E[None, :, :])                          # (n, M)
                AP = (A - p)[None, :, :]
                with np.errstate(divide='ignore', invalid='ignore'):
                    t = cross2(AP, E[None]) / den
                    lam = cross2(AP, U[:, None, :]) / den
                ok = (np.abs(den) > 1e-9) & (t > 0.05) & (lam >= 0) & (lam <= 1)
                t = np.where(ok, t, np.inf)
                j = t.argmin(1)
                tm = t[np.arange(self.n), j]
                hit = tm < r
                r[hit], kind[hit], oid[hit] = tm[hit], sk[j[hit]], so[j[hit]]
        if len(circles):
            C, rad = circles[:, :2], circles[:, 2]
            near = np.hypot(*(C - p).T) < self.rmax + 1
            C, rad, ck, co = C[near], rad[near], circ_kind[near], circ_oid[near]
            if len(C):
                D = (C - p)[None, :, :]                                             # (1, K, 2)
                tc = (D * U[:, None, :]).sum(-1)                                    # (n, K)
                h2 = (D ** 2).sum(-1) - tc ** 2
                with np.errstate(invalid='ignore'):
                    t = tc - np.sqrt(rad[None] ** 2 - h2)
                t = np.where((h2 < rad[None] ** 2) & (t > 0.05), t, np.inf)
                j = t.argmin(1)
                tm = t[np.arange(self.n), j]
                hit = tm < r
                r[hit], kind[hit], oid[hit] = tm[hit], ck[j[hit]], co[j[hit]]
        got = r < self.rmax
        r[got] += self.rng.normal(0, self.sigma, got.sum())
        # 분할 오류: 일부 점은 종류를 잘못 판별한다
        flip = got & (self.rng.random(self.n) > self.seg_acc)
        seen = kind.copy()
        seen[flip & (kind > 0)] = 0
        return r, seen, oid


class OccupancyGrid:
    def __init__(self, x0=-250.0, y0=-180.0, w=500.0, h=360.0, res=0.5):
        self.x0, self.y0, self.res = x0, y0, res
        self.nx, self.ny = int(w / res), int(h / res)
        self.L = np.zeros((self.ny, self.nx), np.float32)
        self.dist = None                 # 가장 가까운 '물체 칸'까지 거리 (m), 우도장
        self.n_updates = 0

    def _idx(self, P):
        i = np.floor((P[:, 1] - self.y0) / self.res).astype(int)
        j = np.floor((P[:, 0] - self.x0) / self.res).astype(int)
        ok = (i >= 0) & (i < self.ny) & (j >= 0) & (j < self.nx)
        return i[ok] * self.nx + j[ok]

    def update(self, pose, r, ang, rmax, keep=None):
        """keep: 지도에 넣을 빔 (움직이는 물체로 분할된 빔은 빼고, 빈 공간 정보만 쓴다)."""
        x, y, th = pose
        a = th + ang
        U = np.column_stack([np.cos(a), np.sin(a)])
        step = self.res * 0.9
        ts = np.arange(step, rmax, step)
        rr = np.minimum(r, rmax)
        F = ts[None, :] < (rr[:, None] - self.res)                                 # (n, T) 빈 칸 표본
        bi, ti = np.nonzero(F)
        Pf = np.column_stack([x + U[bi, 0] * ts[ti], y + U[bi, 1] * ts[ti]])
        flat = self.L.reshape(-1)
        delta = np.zeros(flat.size, np.float32)
        delta[self._idx(Pf)] = L_FREE                   # 같은 칸을 여러 빔이 지나가도 한 번만
        hit = r < rmax
        if keep is not None:
            hit &= keep
        Ph = np.column_stack([x + U[hit, 0] * r[hit], y + U[hit, 1] * r[hit]])
        delta[self._idx(Ph)] = L_OCC
        nz = np.flatnonzero(delta)
        flat[nz] = np.clip(flat[nz] + delta[nz], L_MIN, L_MAX)
        self.n_updates += 1

    def refresh(self, thresh=0.6):
        occ = self.L > thresh
        if occ.any():
            self.dist = distance_transform_edt(~occ).astype(np.float32) * self.res
        else:
            self.dist = None

    def lookup(self, P):
        """우도장 값 (쌍선형 보간)."""
        D = self.dist
        u = (P[..., 0] - self.x0) / self.res - 0.5
        v = (P[..., 1] - self.y0) / self.res - 0.5
        j0 = np.clip(np.floor(u).astype(int), 0, self.nx - 2)
        i0 = np.clip(np.floor(v).astype(int), 0, self.ny - 2)
        fu = np.clip(u - j0, 0, 1)
        fv = np.clip(v - i0, 0, 1)
        return (D[i0, j0] * (1 - fu) * (1 - fv) + D[i0, j0 + 1] * fu * (1 - fv)
                + D[i0 + 1, j0] * (1 - fu) * fv + D[i0 + 1, j0 + 1] * fu * fv)

    def occupied(self, thresh=0.6):
        i, j = np.nonzero(self.L > thresh)
        return np.column_stack([self.x0 + (j + 0.5) * self.res, self.y0 + (i + 0.5) * self.res])


class ScanMatcher:
    """상관 스캔 정합. 결과: 자세, 공분산(3×3), 정합 점수(0~1), 쓰인 점 수."""

    def __init__(self, win=(0.9, 0.9, np.radians(1.8)), n=(9, 9, 7), sigma=0.35, temper=0.08):
        self.dx = np.linspace(-win[0], win[0], n[0])
        self.dy = np.linspace(-win[1], win[1], n[1])
        self.dth = np.linspace(-win[2], win[2], n[2])
        self.sigma, self.temper = sigma, temper

    def match(self, grid, pose, Q):
        """Q: 차 좌표계의 스캔 점 (N, 2). pose: 예상 자세 (x, y, θ)."""
        if grid.dist is None or len(Q) < 30:
            return None
        if len(Q) > 240:
            Q = Q[np.linspace(0, len(Q) - 1, 240).astype(int)]
        x, y, th = pose
        TH = th + self.dth                                                          # (A,)
        c, s = np.cos(TH), np.sin(TH)
        Rx = c[:, None] * Q[None, :, 0] - s[:, None] * Q[None, :, 1]                # (A, N)
        Ry = s[:, None] * Q[None, :, 0] + c[:, None] * Q[None, :, 1]
        GX = x + self.dx[:, None, None, None] + Rx[None, None]                      # (X, 1, A, N)
        GY = y + self.dy[None, :, None, None] + Ry[None, None]                      # (1, Y, A, N)
        GX, GY = np.broadcast_arrays(GX, GY)
        d = grid.lookup(np.stack([GX, GY], -1))                                     # (X, Y, A, N)
        lik = np.exp(-0.5 * (d / self.sigma) ** 2)
        score = lik.mean(-1)                                                        # (X, Y, A)
        ll = np.log(0.05 + lik).sum(-1)
        w = np.exp(self.temper * (ll - ll.max()))
        w /= w.sum()
        DX, DY, DA = np.meshgrid(self.dx, self.dy, self.dth, indexing='ij')
        V = np.stack([DX, DY, DA], -1).reshape(-1, 3)
        wf = w.reshape(-1)
        mu = wf @ V
        C = (V - mu).T @ ((V - mu) * wf[:, None])
        step = np.array([self.dx[1] - self.dx[0], self.dy[1] - self.dy[0], self.dth[1] - self.dth[0]])
        C += np.diag(step ** 2 / 12)                                                # 격자 간격만큼의 바닥값
        k = np.unravel_index(score.argmax(), score.shape)
        edge = (abs(mu[0]) > 0.85 * self.dx[-1]) or (abs(mu[1]) > 0.85 * self.dy[-1])
        return dict(pose=np.array([x + mu[0], y + mu[1], th + mu[2]]), cov=C, score=float(score[k]),
                    n=len(Q), edge=bool(edge))
