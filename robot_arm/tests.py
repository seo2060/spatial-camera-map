"""구성 요소 검사:  python3 tests.py"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kinematics import DEG, HOME, CAMERA_MOUNT, nominal_arm, arm_ik, rotvec, look_at
from hardware import Hardware, gravity_torque
from scene import make_scene, CAM_K, ANCHORS
from slam import triangulate, ray_dirs, project, bundle_adjust, triangulate_all, localize
from nn import MLP, features

rng = np.random.default_rng(0)
A = nominal_arm()
ok_all = True


def check(name, cond, detail=''):
    global ok_all
    ok_all &= bool(cond)
    print(('통과 ' if cond else '실패 ') + name + (f'  ({detail})' if detail else ''))


# 1. 외적 야코비안 = 순기구학 수치 미분
q = rng.uniform(-2, 2, 6)
J = A.jacobian(q)
Jn = np.zeros((6, 6))
for i in range(6):
    dq = np.zeros(6)
    dq[i] = 1e-6
    T0, T1 = A.fk(q), A.fk(q + dq)
    Jn[:3, i] = (T1[:3, 3] - T0[:3, 3]) / 1e-6
    Jn[3:, i] = rotvec(T1[:3, :3] @ T0[:3, :3].T) / 1e-6
check('야코비안: z × (p - o) 가 수치 미분과 같다', np.abs(J - Jn).max() < 1e-5, f'{np.abs(J - Jn).max():.2e}')

# 2. 일괄 계산 = 하나씩 계산
Q = rng.uniform(-2, 2, (20, 6))
check('일괄 순기구학 = 개별 순기구학', np.allclose(A.tcp_batch(Q), [A.tcp(x) for x in Q]))

# 3. 역기구학이 위치·자세를 맞춘다
p = np.array([0.3, 0.1, 0.1])
R = np.diag([1.0, -1, -1])
qs, ok, k, _ = arm_ik(A, HOME, p, R)
check('역기구학 수렴 (위치·자세)', ok and np.linalg.norm(A.tcp(qs) - p) < 1e-5, f'{k}회 반복')

# 4. 중력 토크 = 위치 에너지의 음의 기울기
def U(q):
    F = A.frames(q)
    from hardware import MASSES
    tcp = (F[6] @ A.tool)[:3, 3]
    return sum(m * 9.81 * (tcp if w == 'tcp' else 0.5 * (F[k - 1][:3, 3] + F[k][:3, 3]))[2] for k, m, w in MASSES)
tg = gravity_torque(A, HOME)
gn = np.array([-(U(HOME + e * 1e-6) - U(HOME)) / 1e-6 for e in np.eye(6)])
check('중력 토크 τ = z·((c - o) × mg) 가 -∂U/∂q 와 같다', np.abs(tg - gn).max() < 1e-4, f'{np.abs(tg - gn).max():.1e}')

# 5. 삼각측량: 잡음 없는 광선은 정확히 한 점에서 만난다
P = np.array([0.3, -0.1, 0.05])
C = rng.uniform(-0.2, 0.2, (4, 3)) + [0.3, 0, 0.3]
D = (P - C) / np.linalg.norm(P - C, axis=1, keepdims=True)
check('광선 삼각측량', np.linalg.norm(triangulate(C, D)[0] - P) < 1e-12)

# 6. 투영 ↔ 광선 왕복
Rc = look_at([0.3, 0, 0.3], [0.32, 0.02, 0])
uv, z = project(Rc, np.array([0.3, 0, 0.3]), P[None], CAM_K)
d = ray_dirs(Rc, uv, CAM_K)[0]
check('픽셀 → 광선 방향이 점을 향한다', np.linalg.norm(np.cross(d, P - [0.3, 0, 0.3])) < 1e-12)

# 7. 번들 조정: 잡음 없는 관측과 틀린 초기 자세에서 참 지도를 되찾는다
lm, _ = make_scene()
hw = Hardware(seed=1, landmarks=lm, cam_K=CAM_K, pix_noise=0.0, outlier=0.0)
poses, obs, truth = [], [], []
for kf, (x, y) in enumerate([(a, b) for a in (0.2, 0.3, 0.4) for b in (-0.12, 0.0, 0.12)]):
    qc, ok, _, _ = arm_ik(A, HOME, np.array([x - 0.03, y, 0.25]), look_at([x - 0.03, y, 0.25], [x, y, 0]), tool=CAMERA_MOUNT)
    hw.reset(qc)
    Tc = A.fk(hw.read_encoders(), CAMERA_MOUNT)
    poses.append((Tc[:3, :3], Tc[:3, 3]))
    truth.append(hw.true_camera())
    ids, uv = hw.capture()
    obs += [(kf, int(i), u, v) for i, (u, v) in zip(ids, uv)]
init = triangulate_all(poses, obs, CAM_K, known=ANCHORS)
bp, bm, info = bundle_adjust(poses, obs, CAM_K, ANCHORS, init, sig_px=0.05, sig_t=1.0, sig_r=1.0)
e0 = np.mean([np.linalg.norm(init[i] - lm[i]) for i in init])
e1 = np.mean([np.linalg.norm(bm[i] - lm[i]) for i in bm])
check('번들 조정이 지도 오차를 줄인다 (잡음 없음)', e1 < 0.1 * e0 and e1 < 2e-4, f'{e0*1000:.2f} mm → {e1*1000:.3f} mm')

# 8. 위치 찾기(PnP): 참 지도에서 참 카메라 자세
world = dict(lm)
hw.reset(HOME)
Tc = A.fk(hw.read_encoders(), CAMERA_MOUNT)
ids, uv = hw.capture()
Rl, cl, _ = localize(world, ids, uv, CAM_K, Tc[:3, :3], Tc[:3, 3])
check('PnP 자기 위치 추정', np.linalg.norm(cl - hw.true_camera()[:3, 3]) < 1e-5)

# 9. 신경망: 역전파 기울기 = 수치 기울기, 간단한 함수 학습
net = MLP([12, 32, 32, 3], seed=1)
Qn = rng.uniform(-1, 1, (300, 6))
X = features(Qn)
Y = np.column_stack([np.sin(Qn[:, 0]) * np.cos(Qn[:, 1]), 0.5 * Qn[:, 2], np.cos(Qn[:, 3] + Qn[:, 4])])
net.fit(X[:240], Y[:240], X[240:], Y[240:], epochs=2000, lr=5e-3)
err = np.sqrt(np.mean((net.predict(X[240:]) - Y[240:]) ** 2))
check('신경망이 매끄러운 함수를 배운다', err < 0.03, f'검증 RMSE {err:.4f} (출력 표준편차 약 {Y.std():.2f})')

# 10. 서보: 중력 보상이 있으면 정상상태 오차가 작다
hw = Hardware(seed=1)
hw.reset(HOME)
hw.move(HOME + 20 * DEG, ff=True)
e_ff = np.abs(hw.read_encoders() - (HOME + 20 * DEG)).max() / DEG
hw.reset(HOME)
hw.move(HOME + 20 * DEG, ff=False)
e_pd = np.abs(hw.read_encoders() - (HOME + 20 * DEG)).max() / DEG
check('중력 보상 앞먹임이 정상상태 오차를 줄인다', e_ff < 0.3 * e_pd, f'PD {e_pd:.2f}° → PD+보상 {e_ff:.2f}°')

print('\n모두 통과' if ok_all else '\n실패가 있음')
sys.exit(0 if ok_all else 1)
