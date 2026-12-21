"""가상 하드웨어: 실제 로봇팔처럼 '설계도와 조금씩 다른' 로봇.

제어기(학생이 짠 프로그램)는 이 파일 안의 참값(true_*)을 볼 수 없고,
엔코더 값과 손목 카메라 영상(마커 픽셀 좌표)만 받는다. 참값은 평가할 때만 쓴다.

들어 있는 실제 하드웨어 현상
1. 조립 오차: 링크 길이 ±2 mm, 축 비틀림 ±0.3°, 관절 영점 ±0.6° (기하 오차)
2. 기어 탄성: 중력 토크 τ 에 비례해 관절이 처짐 Δθ = c·τ (엔코더는 모터 쪽이라 못 봄, 비기하 오차)
3. 백래시: 기어 틈 0.1°
4. 서보: 관성 J, PD 제어, 토크 한계, 점성 마찰 (관절별 독립 2차계)
5. 엔코더 분해능 4096 펄스/회전
6. 손목 카메라: 핀홀 640×480, 픽셀 잡음 0.5 px, 2% 오검출
"""
import numpy as np
from kinematics import Arm, nominal_arm, CAMERA_MOUNT, HOME, DEG

G_VEC = np.array([0.0, 0.0, -9.81])

# (링크 번호 k, 질량 kg, 'mid' = o_{k-1} 와 o_k 의 중점, 'tcp' = 공구 끝)
MASSES = [(2, 0.40, 'mid'), (3, 0.25, 'mid'), (4, 0.35, 'mid'),
          (5, 0.10, 'mid'), (6, 0.10, 'mid'), (6, 0.20, 'tcp')]


def gravity_torque(arm, q, masses=MASSES, frames=None):
    """중력이 각 관절축에 거는 토크: τ_j = z_j · ((c - o_j) × m g)  (공간 벡터의 외적과 내적)."""
    F = arm.frames(q) if frames is None else frames
    tcp = (F[6] @ arm.tool)[:3, 3]
    tau = np.zeros(6)
    for k, m, where in masses:
        c = tcp if where == 'tcp' else 0.5 * (F[k - 1][:3, 3] + F[k][:3, 3])
        f = m * G_VEC
        for j in range(k):
            z, o = F[j][:3, 2], F[j][:3, 3]
            tau[j] += z @ np.cross(c - o, f)
    return tau


class Servo:
    """관절 6개의 서보 매개변수 (모터 쪽에서 본 값)."""
    J = np.array([0.05, 0.08, 0.05, 0.01, 0.01, 0.005])        # 등가 관성 kg·m²
    wn = 40.0                                                    # 위치 루프 고유진동수 rad/s
    zeta = 0.9
    tau_max = np.array([6.0, 10.0, 6.0, 2.0, 2.0, 1.0])          # 토크 한계 N·m
    visc = np.array([0.05, 0.05, 0.05, 0.02, 0.02, 0.01])        # 점성 마찰
    v_max = 2.0                                                  # 궤적 계획에 쓰는 최대 속도 rad/s

    @property
    def Kp(self):
        return self.J * self.wn ** 2

    @property
    def Kd(self):
        return 2 * self.zeta * self.wn * self.J


def quintic(q0, q1, T, t):
    """5차 다항식 궤적: 시작·끝에서 속도와 가속도가 0. s(τ) = 10τ³ - 15τ⁴ + 6τ⁵."""
    u = np.clip(t / T, 0, 1)
    s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
    ds = (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4) / T
    dds = (60 * u - 180 * u ** 2 + 120 * u ** 3) / T ** 2
    dq = q1 - q0
    return q0 + s * dq, ds * dq, dds * dq


class Hardware:
    def __init__(self, seed=1, landmarks=None, cam_K=None, pix_noise=0.5, outlier=0.02,
                 compliance=(0.0, 0.010, 0.010, 0.02, 0.02, 0.0), backlash_deg=0.1):
        rng = np.random.default_rng(seed)
        self.rng = np.random.default_rng(seed + 1000)
        nom = nominal_arm()
        p = nom.params()
        dp = np.concatenate([rng.normal(0, 0.002, 6), rng.normal(0, 0.002, 6),
                             rng.normal(0, 0.3 * DEG, 6), rng.normal(0, 0.6 * DEG, 6)])
        self.true_arm = nom.with_params(p + dp, 'true')   # 숨겨진 참 기하
        self.true_dparams = dp
        self.compliance = np.asarray(compliance, float)   # rad/(N·m)
        self.backlash = backlash_deg * DEG
        self.servo = Servo()
        self.enc_res = 2 * np.pi / 4096
        # 제어기가 아는 질량은 실제와 10% 다르다 (중력 보상이 완벽하지 않음)
        self.model_masses = [(k, m * 1.1, w) for k, m, w in MASSES]
        self.landmarks = landmarks          # dict id → 3D 참 위치 (책상 위 무늬, 물체 꼭짓점)
        self.K = cam_K
        self.pix_noise = pix_noise
        self.outlier = outlier
        self.t = 0.0
        self.reset(HOME)

    # ---------- 상태 ----------
    def reset(self, q):
        self.theta_m = np.array(q, float)    # 모터 쪽 각도 (엔코더가 재는 값)
        self.omega = np.zeros(6)
        self.theta_o = self.theta_m.copy()   # 백래시 뒤 출력 각도
        self.q_ref = self.theta_m.copy()

    def _backlash(self):
        h = self.backlash / 2
        d = self.theta_m - self.theta_o
        self.theta_o = np.where(d > h, self.theta_m - h, np.where(d < -h, self.theta_m + h, self.theta_o))

    def q_true(self, iters=3):
        """링크의 실제 각도 = 백래시 뒤 각도 + 중력에 의한 기어 처짐 (참 기하로 계산, 고정점 반복)."""
        q = self.theta_o.copy()
        for _ in range(iters):
            q = self.theta_o + self.compliance * gravity_torque(self.true_arm, q)
        return q

    def read_encoders(self):
        return np.round(self.theta_m / self.enc_res) * self.enc_res

    # ---------- 평가용 참값 ----------
    def true_tcp(self):
        return self.true_arm.tcp(self.q_true())

    def true_flange(self):
        return self.true_arm.frames(self.q_true())[6]

    def true_camera(self):
        return self.true_flange() @ CAMERA_MOUNT

    # ---------- 서보 제어 시뮬레이션 ----------
    def move(self, q_goal, profile='quintic', ff=True, T=None, dt=1e-3, settle=0.25, log=False, every=5):
        """관절 목표로 이동. profile: 'quintic' 또는 'step'. ff: 중력 보상·가속도 앞먹임.
        every: 중력 토크를 몇 스텝마다 다시 계산할지 (빠른 실행용으로 dt=2 ms, every=10 사용)."""
        sv = self.servo
        q0 = self.q_ref.copy()
        q_goal = np.asarray(q_goal, float)
        if T is None:
            T = max(0.4, 1.875 * np.max(np.abs(q_goal - q0)) / sv.v_max)
        nominal = nominal_arm()
        steps = int(round((T + settle) / dt))
        rec = [] if log else None
        tg = None
        for k in range(steps):
            t = k * dt
            if profile == 'step':
                qr, dqr, ddqr = q_goal, np.zeros(6), np.zeros(6)
            else:
                qr, dqr, ddqr = quintic(q0, q_goal, T, t)
            if k % every == 0:   # 중력 토크(실제)와 보상 토크(모델) 갱신
                tg = gravity_torque(self.true_arm, self.q_true(1))
                tff = -gravity_torque(nominal, qr, self.model_masses) if ff else np.zeros(6)
            enc = self.read_encoders()
            u = sv.Kp * (qr - enc) + sv.Kd * (dqr - self.omega) + tff
            if ff:
                u = u + sv.J * ddqr
            u = np.clip(u, -sv.tau_max, sv.tau_max)
            acc = (u + tg - sv.visc * self.omega) / sv.J
            self.omega += acc * dt
            self.theta_m += self.omega * dt
            self._backlash()
            if log:
                rec.append((t, qr.copy(), self.theta_m.copy(), u.copy()))
        self.q_ref = q_goal.copy()
        self.t += steps * dt
        self.reached = True
        if log:
            t, qr, th, u = map(np.array, zip(*rec))
            return dict(t=t, q_ref=qr, theta=th, tau=u)
        return None

    # ---------- 손목 카메라 ----------
    def capture(self):
        """보이는 마커의 (id, u, v). 참 카메라 자세로 투영하고 잡음·오검출을 더한다."""
        Tc = self.true_camera()
        R, c = Tc[:3, :3], Tc[:3, 3]
        ids = np.array(list(self.landmarks.keys()))
        P = np.array([self.landmarks[i] for i in ids])
        Pc = (P - c) @ R               # 카메라 좌표 = Rᵀ (P - c)
        z = Pc[:, 2]
        ok = (z > 0.03) & (z < 0.9)
        uv = np.full((len(ids), 2), -1.0)
        uv[ok] = (Pc[ok, :2] / z[ok, None]) * self.K[0, 0] + self.K[:2, 2]
        ok &= (uv[:, 0] >= 0) & (uv[:, 0] < 2 * self.K[0, 2]) & (uv[:, 1] >= 0) & (uv[:, 1] < 2 * self.K[1, 2])
        ids, uv = ids[ok], uv[ok] + self.rng.normal(0, self.pix_noise, (ok.sum(), 2))
        bad = self.rng.random(len(ids)) < self.outlier
        uv[bad] = self.rng.uniform([0, 0], 2 * self.K[:2, 2], (bad.sum(), 2))
        return ids, uv
