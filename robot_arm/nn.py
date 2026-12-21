"""NumPy 로 직접 만든 심층 신경망 (다층 퍼셉트론) — 역전파와 Adam 을 눈으로 확인할 수 있게.

PyTorch 로 옮기면: nn.Sequential(nn.Linear(12,64), nn.Tanh(), nn.Linear(64,64), nn.Tanh(),
                                 nn.Linear(64,64), nn.Tanh(), nn.Linear(64,3)) 와 같다.
"""
import numpy as np


def features(Q):
    """관절각 → 입력 특징 [sin q, cos q]. 각도가 ±π 에서 끊기지 않도록."""
    Q = np.atleast_2d(Q)
    return np.hstack([np.sin(Q), np.cos(Q)])


class MLP:
    def __init__(self, sizes, seed=0):
        rng = np.random.default_rng(seed)
        self.W = [rng.normal(0, np.sqrt(1.0 / a), (a, b)) for a, b in zip(sizes[:-1], sizes[1:])]
        self.b = [np.zeros(b) for b in sizes[1:]]
        self.W[-1] *= 0.1   # 처음엔 거의 0 을 출력 → 잔차 학습이 공칭 모델에서 출발
        self.mx = self.sx = self.my = self.sy = None

    def _forward(self, X):
        hs = [X]
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            z = hs[-1] @ W + b
            hs.append(np.tanh(z) if i < len(self.W) - 1 else z)
        return hs

    def predict(self, X):
        Xn = (X - self.mx) / self.sx
        return self._forward(Xn)[-1] * self.sy + self.my

    def fit(self, X, Y, Xv=None, Yv=None, epochs=3000, lr=3e-3, wd=1e-4, batch=None, seed=0, patience=400):
        """평균제곱오차 + L2 정칙화, Adam. 검증 오차가 가장 낮았던 가중치를 남긴다(조기 종료)."""
        rng = np.random.default_rng(seed)
        self.mx, self.sx = X.mean(0), X.std(0) + 1e-8
        self.my, self.sy = Y.mean(0), Y.std(0) + 1e-8
        Xn, Yn = (X - self.mx) / self.sx, (Y - self.my) / self.sy
        if Xv is not None:
            Xvn, Yvn = (Xv - self.mx) / self.sx, (Yv - self.my) / self.sy
        params = self.W + self.b
        m = [np.zeros_like(p) for p in params]
        v = [np.zeros_like(p) for p in params]
        b1, b2, eps = 0.9, 0.999, 1e-8
        best, best_params, since = np.inf, None, 0
        n = len(X)
        batch = batch or n
        hist = []
        step = 0
        for ep in range(epochs):
            order = rng.permutation(n)
            for s in range(0, n, batch):
                idx = order[s:s + batch]
                hs = self._forward(Xn[idx])
                # 역전파: 출력 오차를 층마다 거꾸로 전달 (연쇄 법칙)
                g = 2 * (hs[-1] - Yn[idx]) / len(idx) / Yn.shape[1]
                gW, gb = [None] * len(self.W), [None] * len(self.W)
                for i in reversed(range(len(self.W))):
                    gW[i] = hs[i].T @ g + wd * self.W[i]
                    gb[i] = g.sum(0)
                    if i > 0:
                        g = (g @ self.W[i].T) * (1 - hs[i] ** 2)   # tanh' = 1 - tanh²
                grads = gW + gb
                step += 1
                for j, (p, gr) in enumerate(zip(params, grads)):
                    m[j] = b1 * m[j] + (1 - b1) * gr
                    v[j] = b2 * v[j] + (1 - b2) * gr ** 2
                    p -= lr * (m[j] / (1 - b1 ** step)) / (np.sqrt(v[j] / (1 - b2 ** step)) + eps)
            if Xv is not None and (ep % 10 == 0 or ep == epochs - 1):
                lv = float(np.mean((self._forward(Xvn)[-1] - Yvn) ** 2))
                hist.append((ep, lv))
                if lv < best - 1e-6:
                    best, since = lv, 0
                    best_params = [p.copy() for p in params]
                else:
                    since += 10
                    if since > patience:
                        break
        if best_params is not None:
            for p, bp in zip(params, best_params):
                p[...] = bp
        return hist


class Ensemble:
    """서로 다른 초기값·부트스트랩 표본으로 학습한 신경망 여러 개.
    평균 = 예측, 표준편차 = '모르는 정도'(불확실성) → 다음에 어디를 측정할지 고르는 기준."""

    def __init__(self, n=5, hidden=(64, 64, 64), seed=0):
        self.n, self.hidden, self.seed = n, hidden, seed
        self.nets = []

    def fit(self, X, Y, epochs=3000, val_frac=0.2):
        self.nets = []
        rng = np.random.default_rng(self.seed)
        for k in range(self.n):
            idx = rng.permutation(len(X))
            nv = max(2, int(len(X) * val_frac))
            vi, ti = idx[:nv], idx[nv:]
            ti = rng.choice(ti, len(ti), replace=True)          # 부트스트랩
            net = MLP([X.shape[1], *self.hidden, Y.shape[1]], seed=self.seed * 100 + k)
            net.fit(X[ti], Y[ti], X[vi], Y[vi], epochs=epochs, seed=k)
            self.nets.append(net)
        return self

    def predict(self, X, return_std=False):
        P = np.stack([net.predict(X) for net in self.nets])
        return (P.mean(0), P.std(0)) if return_std else P.mean(0)
