"""6자유도 로봇팔의 운동학 — 공간 벡터와 동차 변환.

좌표계: 로봇 받침이 책상 위 원점, z 축이 위쪽(로봇공학 관례). 길이 단위 m, 각도 rad.

핵심 공간 벡터 개념
- 각 관절 i 의 회전축은 단위 벡터 z_i, 관절 중심은 위치 벡터 o_i 이다.
- 끝점(TCP)의 위치 p 는 링크 벡터들의 합 p = o_0 + Σ (o_{i+1} - o_i) + (TCP 오프셋) 으로 쌓인다.
- 관절 i 를 dθ 만큼 돌리면 끝점은 v = z_i × (p - o_i) dθ 만큼 움직인다 (외적).
  이 열벡터 6개를 모은 것이 기하 야코비안 J 이다.
"""
import numpy as np
from scipy.spatial.transform import Rotation

DEG = np.pi / 180


def dh_matrix(theta, d, a, alpha):
    """표준 DH 변환 A = Rz(θ)·Tz(d)·Tx(a)·Rx(α)."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def dh_matrix_batch(theta, d, a, alpha):
    """여러 자세를 한꺼번에: theta (N,) → (N,4,4)."""
    n = theta.shape[0]
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    A = np.zeros((n, 4, 4))
    A[:, 0, 0], A[:, 0, 1], A[:, 0, 2], A[:, 0, 3] = ct, -st * ca, st * sa, a * ct
    A[:, 1, 0], A[:, 1, 1], A[:, 1, 2], A[:, 1, 3] = st, ct * ca, -ct * sa, a * st
    A[:, 2, 1], A[:, 2, 2], A[:, 2, 3] = sa, ca, d
    A[:, 3, 3] = 1.0
    return A


def translate(x, y, z):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


def rotvec(R):
    """회전 행렬 → 회전 벡터 (축 × 각도)."""
    return Rotation.from_matrix(R).as_rotvec()


def exp_rot(w):
    return Rotation.from_rotvec(w).as_matrix()


def look_at(eye, target, roll=0.0):
    """카메라가 eye 에서 target 을 보는 자세 R (열: 카메라 x 오른쪽, y 아래, z 앞 — OpenCV 관례)."""
    z = np.asarray(target, float) - np.asarray(eye, float)
    z /= np.linalg.norm(z)
    ref = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(ref, z)  # z 에 수직인 벡터를 외적으로 만든다
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.column_stack([x, y, z])
    return R @ exp_rot([0, 0, roll])


class Arm:
    """표준 DH 매개변수로 정의한 6R 로봇팔.

    d, a, alpha, offset: 길이 6 배열. 관절각 q 에 대해 i 번째 링크 각도는 θ_i = q_i + offset_i.
    tool: 플랜지(6번 좌표계) → 공구 끝점(TCP) 변환.
    """

    def __init__(self, d, a, alpha, offset=None, tool=None, limits=None, name='arm'):
        self.d = np.asarray(d, float)
        self.a = np.asarray(a, float)
        self.alpha = np.asarray(alpha, float)
        self.offset = np.zeros(6) if offset is None else np.asarray(offset, float)
        self.tool = np.eye(4) if tool is None else np.asarray(tool, float)
        self.limits = limits if limits is not None else NOMINAL_LIMITS.copy()
        self.name = name

    # ----- 매개변수 벡터 (보정용) -----
    def params(self):
        return np.concatenate([self.d, self.a, self.alpha, self.offset])

    def with_params(self, p, name=None):
        p = np.asarray(p, float)
        return Arm(p[0:6], p[6:12], p[12:18], p[18:24], self.tool, self.limits, name or self.name)

    def copy(self, name=None):
        return self.with_params(self.params(), name)

    # ----- 순기구학 -----
    def frames(self, q):
        """T_0 … T_6 (7개의 4×4). T_i 의 3열은 관절 i+1 의 회전축 z_i, 4열은 원점 o_i."""
        T = np.eye(4)
        out = [T]
        for i in range(6):
            T = T @ dh_matrix(q[i] + self.offset[i], self.d[i], self.a[i], self.alpha[i])
            out.append(T)
        return out

    def fk(self, q, tool=None):
        return self.frames(q)[6] @ (self.tool if tool is None else tool)

    def tcp(self, q):
        return self.fk(q)[:3, 3]

    def frames_batch(self, Q):
        n = Q.shape[0]
        T = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
        out = [T]
        for i in range(6):
            A = dh_matrix_batch(Q[:, i] + self.offset[i], np.full(n, self.d[i]),
                                np.full(n, self.a[i]), np.full(n, self.alpha[i]))
            T = T @ A
            out.append(T)
        return out

    def tcp_batch(self, Q, tool=None):
        T6 = self.frames_batch(Q)[6]
        tool = self.tool if tool is None else tool
        return (T6 @ tool)[:, :3, 3]

    # ----- 야코비안: 외적으로 만드는 속도 벡터 -----
    def jacobian(self, q, tool=None):
        """기하 야코비안 (6×6). 위 3행: 끝점 선속도, 아래 3행: 각속도.
        J_v,i = z_{i-1} × (p - o_{i-1}),  J_ω,i = z_{i-1}"""
        F = self.frames(q)
        p = (F[6] @ (self.tool if tool is None else tool))[:3, 3]
        J = np.zeros((6, 6))
        for i in range(6):
            z, o = F[i][:3, 2], F[i][:3, 3]
            J[:3, i] = np.cross(z, p - o)
            J[3:, i] = z
        return J

    def jacobian_batch(self, Q):
        F = self.frames_batch(Q)
        p = (F[6] @ self.tool)[:, :3, 3]
        J = np.zeros((Q.shape[0], 6, 6))
        for i in range(6):
            z, o = F[i][:, :3, 2], F[i][:, :3, 3]
            J[:, :3, i] = np.cross(z, p - o)
            J[:, 3:, i] = z
        return J

    # ----- 조작성 (특이점 지표) -----
    @staticmethod
    def manipulability_from_J(J, L=0.3):
        """Yoshikawa 조작성 w = |det(J_s)|. 각속도 행을 특성 길이 L 로 곱해 단위를 맞춘다."""
        Js = J.copy()
        Js[..., 3:, :] *= L
        return np.abs(np.linalg.det(Js))

    def manipulability(self, q, L=0.3):
        return self.manipulability_from_J(self.jacobian(q), L)

    def in_limits(self, q):
        return bool(np.all(q >= self.limits[:, 0]) and np.all(q <= self.limits[:, 1]))


# ---------------- 실험에 쓰는 로봇: 책상용 6R (PUMA 형, 구형 손목) ----------------
NOMINAL_LIMITS = np.array([[-170, 170], [-30, 200], [-160, 160],
                           [-170, 170], [-120, 120], [-350, 350]], float) * DEG
TOOL_LENGTH = 0.10        # 플랜지 → 그리퍼 끝점
CAMERA_MOUNT = translate(0.05, 0.0, 0.03)  # 플랜지 → 손목 카메라 (x 쪽으로 5 cm, 앞쪽 3 cm, 공구 방향을 봄)


def nominal_arm():
    """설계도(CAD)의 공칭 매개변수. 제어기는 이것만 안다."""
    return Arm(d=[0.12, 0.0, 0.0, 0.25, 0.0, 0.06],
               a=[0.0, 0.25, 0.0, 0.0, 0.0, 0.0],
               alpha=[np.pi / 2, 0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, 0.0],
               offset=[0.0, 0.0, -np.pi / 2, 0.0, 0.0, 0.0],
               tool=translate(0, 0, TOOL_LENGTH), name='nominal')


HOME = np.array([0.0, 83.0, -85.0, 0.0, -88.0, -180.0]) * DEG   # 공구가 책상을 내려다보는 준비 자세 (TCP ≈ (0.28, 0, 0.20))


# ---------------- 역기구학: 감쇠 최소제곱 (Levenberg–Marquardt) ----------------
def pose_error(T, p_t, R_t, w_rot):
    e = p_t - T[:3, 3]
    if R_t is None:
        return e
    return np.concatenate([e, w_rot * rotvec(R_t @ T[:3, :3].T)])


def ik(fk_fn, jac_fn, q0, p_t, R_t=None, limits=None, w_rot=0.3, iters=200, tol=1e-6,
       lam_max=0.05, eps_sv=0.04, method='dls', max_step=0.2):
    """끝점을 목표 위치 p_t (그리고 자세 R_t) 로 보내는 관절각을 찾는다.

    fk_fn(q) → 4×4, jac_fn(q) → 6×6 (외적 야코비안 또는 학습 모델의 수치 야코비안)
    method='dls': 특이점 근처에서 자동으로 감쇠를 키움 (Nakamura–Hanafusa)
    method='pinv': 감쇠 없는 의사역행렬 (비교용)
    반환: q, 수렴 여부, 반복 횟수, 최대 관절 속도 기록
    """
    q = np.array(q0, float)
    steps = []
    rows = slice(0, 3) if R_t is None else slice(0, 6)
    for k in range(iters):
        e = pose_error(fk_fn(q), p_t, R_t, w_rot)
        if np.linalg.norm(e[:3]) < tol and (R_t is None or np.linalg.norm(e[3:]) < tol * 10):
            return q, True, k, steps
        J = jac_fn(q)[rows].copy()
        if R_t is not None:
            J[3:] *= w_rot
        if method == 'pinv':
            dq = np.linalg.pinv(J, rcond=1e-12) @ e
        else:
            smin = np.linalg.svd(J, compute_uv=False)[-1]
            lam2 = 0.0 if smin >= eps_sv else (1 - (smin / eps_sv) ** 2) * lam_max ** 2
            lam2 += 1e-9
            dq = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(J.shape[0]), e)
        n = np.max(np.abs(dq))
        steps.append(n)
        if n > max_step:
            dq *= max_step / n
        q = q + dq
        if limits is not None:
            q = np.clip(q, limits[:, 0], limits[:, 1])
    e = pose_error(fk_fn(q), p_t, R_t, w_rot)
    ok = np.linalg.norm(e[:3]) < 1e-4 and (R_t is None or np.linalg.norm(e[3:]) < 1e-3)
    return q, ok, iters, steps


def arm_ik(arm, q0, p_t, R_t=None, tool=None, **kw):
    tool = arm.tool if tool is None else tool
    return ik(lambda q: arm.fk(q, tool), lambda q: arm.jacobian(q, tool), q0, p_t, R_t,
              limits=arm.limits, **kw)
