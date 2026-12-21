"""손목 카메라 SLAM — 공간 벡터로 지도 만들기와 자기 위치 찾기.

1) 광선 벡터: 픽셀 (u, v) → 카메라 좌표 방향 K⁻¹[u, v, 1] → 세계 좌표 방향 d = R·K⁻¹[u, v, 1] / |…|
2) 삼각측량: 여러 카메라 중심 c_k 에서 나온 광선 c_k + t·d_k 에 가장 가까운 점 P
   각 광선까지의 거리² = |(I - d dᵀ)(P - c)|² 이므로 Σ(I - d_k d_kᵀ) P = Σ(I - d_k d_kᵀ) c_k 를 푼다.
3) 번들 조정(Bundle Adjustment): 모든 카메라 자세와 점 위치를 함께 움직여
   재투영 오차(픽셀) + 엔코더로 계산한 자세와의 차이(사전 정보)를 최소화한다. → SLAM 의 백엔드
4) 위치 찾기(PnP): 완성된 지도에 대해 한 장의 영상으로 카메라 자세를 구한다.
"""
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation


def project(R, c, P, K):
    Pc = (P - c) @ R
    return Pc[:, :2] / Pc[:, 2:3] * K[0, 0] + K[:2, 2], Pc[:, 2]


def ray_dirs(R, uv, K):
    x = np.column_stack([(uv - K[:2, 2]) / K[0, 0], np.ones(len(uv))])
    d = x @ R.T
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def triangulate(C, D):
    """광선들 (중심 C[k], 방향 D[k]) 에 가장 가까운 점. 반환: 점, 가장 큰 광선 사이각(rad)."""
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for c, d in zip(C, D):
        M = np.eye(3) - np.outer(d, d)   # d 에 수직인 성분만 남기는 사영 행렬
        A += M
        b += M @ c
    P = np.linalg.solve(A, b)
    cosmin = np.min(D @ D.T)
    return P, np.arccos(np.clip(cosmin, -1, 1))


def triangulate_all(poses, obs, K, known=None, min_angle=np.radians(3)):
    """poses: [(R, c)], obs: [(kf, id, u, v)] → {id: P}. 재투영이 큰 광선(오검출)은 한 번 걸러낸다."""
    by_id = {}
    for kf, i, u, v in obs:
        by_id.setdefault(i, []).append((kf, u, v))
    out = {}
    for i, lst in by_id.items():
        if known and i in known:
            continue
        if len(lst) < 2:
            continue
        C = np.array([poses[kf][1] for kf, _, _ in lst])
        D = np.vstack([ray_dirs(poses[kf][0], np.array([[u, v]]), K) for kf, u, v in lst])
        P, ang = triangulate(C, D)
        if len(lst) >= 3:   # 다른 광선과 멀리 떨어진 광선(오검출) 제거 후 다시 계산
            dist = np.linalg.norm(np.cross(P - C, D), axis=1)
            keep = dist < max(3 * np.median(dist), 0.004)
            if keep.sum() >= 2:
                P, ang = triangulate(C[keep], D[keep])
        if ang >= min_angle:
            out[i] = P
    return out


def _pose_mats(x6, R0):
    Rd = Rotation.from_rotvec(x6[:, :3]).as_matrix()
    return R0 @ Rd, x6[:, 3:]


def bundle_adjust(poses0, obs, K, known, init_map, sig_px=0.5, sig_t=0.02, sig_r=np.radians(1.5),
                  rounds=2, verbose=0):
    """SLAM 백엔드. poses0: 엔코더 자세 [(R, c)] (사전 정보이자 초기값), known: 기준 마커 {id: P}.
    반환: 최적화된 자세, 지도 {id: P}, 정보(dict)."""
    ids = sorted(init_map)
    col = {i: n for n, i in enumerate(ids)}
    nk, nl = len(poses0), len(ids)
    R0 = np.array([p[0] for p in poses0])
    c0 = np.array([p[1] for p in poses0])
    obs = [o for o in obs if o[1] in col or o[1] in known]
    keep = np.ones(len(obs), bool)
    x = np.concatenate([np.column_stack([np.zeros((nk, 3)), c0]).ravel(),
                        np.array([init_map[i] for i in ids]).ravel()])
    for rnd in range(rounds):
        ob = [o for o, k in zip(obs, keep) if k]
        kf = np.array([o[0] for o in ob])
        isk = np.array([o[1] in known for o in ob])
        li = np.array([col.get(o[1], 0) for o in ob])
        kp = np.array([known.get(o[1], np.zeros(3)) for o in ob])
        uv = np.array([[o[2], o[3]] for o in ob])
        m = len(ob)

        def fun(x):
            x6 = x[:6 * nk].reshape(nk, 6)
            L = x[6 * nk:].reshape(nl, 3)
            R, c = _pose_mats(x6, R0)
            P = np.where(isk[:, None], kp, L[li])
            Pc = np.einsum('mji,mj->mi', R[kf], P - c[kf])
            z = np.maximum(Pc[:, 2:3], 1e-4)
            pr = Pc[:, :2] / z * K[0, 0] + K[:2, 2]
            r1 = ((pr - uv) / sig_px).ravel()
            r2 = np.column_stack([x6[:, :3] / sig_r, (x6[:, 3:] - c0) / sig_t]).ravel()
            return np.concatenate([r1, r2])

        S = lil_matrix((2 * m + 6 * nk, 6 * nk + 3 * nl), dtype=int)
        for r in range(m):
            S[2 * r:2 * r + 2, 6 * kf[r]:6 * kf[r] + 6] = 1
            if not isk[r]:
                S[2 * r:2 * r + 2, 6 * nk + 3 * li[r]:6 * nk + 3 * li[r] + 3] = 1
        for k in range(nk):
            S[2 * m + 6 * k:2 * m + 6 * k + 6, 6 * k:6 * k + 6] = 1
        res = least_squares(fun, x, jac_sparsity=S, loss='soft_l1', f_scale=3.0, x_scale='jac',
                            method='trf', max_nfev=60, verbose=verbose)
        x = res.x
        r = res.fun[:2 * m].reshape(m, 2)
        err = np.linalg.norm(r, axis=1) * sig_px
        # 오검출 제거: 재투영 오차가 4 px 를 넘는 관측은 버리고 다시 최적화
        idx = np.flatnonzero(keep)
        keep[idx[err > 4.0]] = False
    x6 = x[:6 * nk].reshape(nk, 6)
    R, c = _pose_mats(x6, R0)
    L = x[6 * nk:].reshape(nl, 3)
    info = dict(n_obs=int(keep.sum()), n_rejected=int((~keep).sum()),
                rms_px=float(np.sqrt(np.mean(err[err <= 4.0] ** 2))), cost=float(res.cost))
    return [(R[k], c[k]) for k in range(nk)], {i: L[n] for n, i in enumerate(ids)}, info


def localize(world, ids, uv, K, R0, c0, sig_px=0.5, sig_t=0.05, sig_r=np.radians(5)):
    """지도(world: {id: P})에 대한 카메라 자세 추정 (PnP). R0, c0: 엔코더로 계산한 초기 추정."""
    sel = [n for n, i in enumerate(ids) if i in world]
    if len(sel) < 6:
        return None
    P = np.array([world[ids[n]] for n in sel])
    uvs = uv[sel]
    keep = np.ones(len(sel), bool)
    x = np.r_[np.zeros(3), c0]
    for rnd in range(2):
        def fun(x):
            R = R0 @ Rotation.from_rotvec(x[:3]).as_matrix()
            Pc = (P[keep] - x[3:]) @ R
            pr = Pc[:, :2] / np.maximum(Pc[:, 2:3], 1e-4) * K[0, 0] + K[:2, 2]
            return np.concatenate([((pr - uvs[keep]) / sig_px).ravel(), x[:3] / sig_r, (x[3:] - c0) / sig_t])
        res = least_squares(fun, x, loss='soft_l1', f_scale=3.0, method='trf', x_scale='jac')
        x = res.x
        R = R0 @ Rotation.from_rotvec(x[:3]).as_matrix()
        pr, _ = project(R, x[3:], P, K)
        err = np.linalg.norm(pr - uvs, axis=1)
        keep = err < 4.0
        if keep.sum() < 6:
            return None
    return R, x[3:], dict(n=int(keep.sum()), rms_px=float(np.sqrt(np.mean(err[keep] ** 2))))
