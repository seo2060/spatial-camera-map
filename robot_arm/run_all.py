"""6자유도 로봇팔 탐구 — 전체 실험 실행.

    python3 run_all.py            # 결과: results/ 폴더의 그림(fig*.png), results.json, scene.json
    python3 run_all.py --quick    # 반복 수와 데이터 수를 줄여 빠르게 확인

실험 1  운동학 분석: 외적 야코비안 검증, 작업 공간, 조작성과 특이점, 역기구학 (DLS vs 의사역행렬)
실험 2  하드웨어 제어: 계단 명령 vs 5차 궤적, 중력 보상 앞먹임 유무
실험 3  손목 카메라 SLAM: 엔코더 자세로 만든 지도 vs 번들 조정 지도
실험 4  딥러닝 자기 모델: 로봇이 스스로 움직이며 SLAM 으로 자기 위치를 재어 학습 데이터를 모음
         (무작위 수집 vs 불확실성 기반 능동 수집, 순수 신경망 vs 잔차 신경망 vs DH 보정)
실험 5  통합 과제: 지도에서 찾은 목표점에 공구 끝을 가져다 대기
"""
import json
import os
import sys
import time
from multiprocessing import Pool

for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')   # 작은 행렬이 많아서 스레드 1개가 더 빠르다 (여러 프로세스로 병렬 실행)
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
try:
    import koreanize_matplotlib  # noqa: F401  (Colab: !pip install koreanize-matplotlib)
except ImportError:
    pass
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kinematics import (DEG, HOME, CAMERA_MOUNT, nominal_arm, arm_ik, ik, look_at, rotvec,
                        pose_error, Arm)
from hardware import Hardware, gravity_torque, MASSES
from scene import make_scene, box_corners, CAM_K, ANCHORS, BOXES
from slam import triangulate_all, bundle_adjust, localize
from nn import Ensemble, features

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'results')
QUICK = '--quick' in sys.argv
HW_SEED = 1

# 그림 색 (검증된 범주형 팔레트, 고정 순서)
C = dict(blue='#257de0', orange='#f47230', aqua='#00b894', yellow='#f2a600', magenta='#ee7fac',
         green='#008a17', violet='#6a4ce2', red='#ec4647', ink='#191919', ink2='#666666', grid='#e6e6e6')
plt.rcParams.update({'axes.edgecolor': C['ink2'], 'axes.labelcolor': C['ink'], 'xtick.color': C['ink2'],
                     'ytick.color': C['ink2'], 'axes.grid': True, 'grid.color': C['grid'], 'grid.linewidth': 0.6,
                     'axes.spines.top': False, 'axes.spines.right': False, 'font.size': 10,
                     'axes.titlesize': 11, 'axes.titleweight': 'bold', 'lines.linewidth': 2,
                     'axes.unicode_minus': False, 'figure.dpi': 110, 'savefig.dpi': 150})


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), bbox_inches='tight', facecolor='white')
    plt.close(fig)


def mm(x):
    return float(np.round(1000 * x, 3))


# =====================================================================================
# 실험 1. 운동학 분석 (공간 벡터)
# =====================================================================================
def exp1_kinematics():
    A = nominal_arm()
    rng = np.random.default_rng(0)
    lim = A.limits
    res = {}

    # 1-1 외적으로 만든 야코비안 = 순기구학의 수치 미분인가?
    errs = []
    for _ in range(200):
        q = rng.uniform(lim[:, 0], lim[:, 1])
        J = A.jacobian(q)
        Jn = np.zeros((6, 6))
        T0 = A.fk(q)
        h = 1e-6
        for i in range(6):
            dq = np.zeros(6)
            dq[i] = h
            T1 = A.fk(q + dq)
            Jn[:3, i] = (T1[:3, 3] - T0[:3, 3]) / h
            Jn[3:, i] = rotvec(T1[:3, :3] @ T0[:3, :3].T) / h
        errs.append(np.abs(J - Jn).max())
    res['jacobian_max_abs_diff'] = float(np.max(errs))

    # 1-2 작업 공간 (몬테카를로)
    n = 6000 if QUICK else 40000
    Q = rng.uniform(lim[:, 0], lim[:, 1], (n, 6))
    P = A.tcp_batch(Q)
    F = A.frames_batch(Q)
    ok = (P[:, 2] > 0) & np.all(np.stack([f[:, 2, 3] for f in F[2:]], 1) > 0.0, axis=1)
    Q, P = Q[ok], P[ok]
    w = A.manipulability_from_J(A.jacobian_batch(Q))
    r = np.hypot(P[:, 0], P[:, 1])
    res['workspace'] = dict(samples=int(n), valid=int(ok.sum()), max_reach_m=float(r.max()),
                            max_height_m=float(P[:, 2].max()))

    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.3))
    idx = np.argsort(w)
    s = ax[0].scatter(P[idx, 0], P[idx, 1], c=w[idx], s=1.5, cmap='Blues', vmin=0, vmax=np.quantile(w, 0.98),
                      rasterized=True)
    ax[0].add_patch(plt.Rectangle((0.10, -0.24), 0.36, 0.48, fill=False, ec=C['orange'], lw=1.5))
    ax[0].text(0.10, 0.27, '작업 책상 영역', color=C['ink'], fontsize=9)
    ax[0].set_aspect('equal')
    ax[0].set_xlabel('x (m)')
    ax[0].set_ylabel('y (m)')
    ax[0].set_title('작업 공간 (위에서 본 모습)')
    ax[1].scatter(r[idx], P[idx, 2], c=w[idx], s=1.5, cmap='Blues', vmin=0, vmax=np.quantile(w, 0.98), rasterized=True)
    ax[1].set_aspect('equal')
    ax[1].set_xlabel('받침 축에서의 수평 거리 r (m)')
    ax[1].set_ylabel('높이 z (m)')
    ax[1].set_title('작업 공간 (옆에서 본 모습)')
    cb = fig.colorbar(s, ax=ax, shrink=0.85)
    cb.set_label('조작성 w (진할수록 모든 방향으로 잘 움직임)')
    save(fig, 'fig1_workspace.png')

    # 1-3 특이점: 조작성 vs 손목 θ5, 팔꿈치 θ3
    t = np.linspace(-120, 120, 481) * DEG
    w5 = [A.manipulability(np.r_[HOME[:4], v, HOME[5]]) for v in t]
    t3 = np.linspace(-160, 160, 641) * DEG
    w3 = [A.manipulability(np.r_[HOME[:2], v, HOME[3:]]) for v in t3]
    res['singularity'] = dict(w_at_theta5_0=float(A.manipulability(np.r_[HOME[:4], 0, HOME[5]])),
                              w_home=float(A.manipulability(HOME)),
                              theta3_min_w_deg=float(t3[np.argmin(w3)] / DEG))

    # 1-4 특이점을 지나는 직선 경로: 의사역행렬 vs 감쇠 최소제곱(DLS) 분해 속도 제어
    q_s = np.r_[HOME[:4], 0.5 * DEG, HOME[5]]          # 손목 특이점 바로 옆 자세
    T_s = A.fk(q_s)
    dirn = np.array([0.0, 1.0, 0.0])
    path_t = np.linspace(0, 1, 201)
    line = [T_s[:3, 3] + (u - 0.5) * 0.10 * dirn for u in path_t]
    q_start, _, _, _ = arm_ik(A, q_s + np.r_[0, 0, 0, 0, 10 * DEG, 0], line[0], T_s[:3, :3])
    track = {}
    for meth in ('pinv', 'dls'):
        q = q_start.copy()
        qd, err = [], []
        for p in line[1:]:
            q_new, _, _, _ = ik(lambda x: A.fk(x), lambda x: A.jacobian(x), q, p, T_s[:3, :3], iters=1,
                                method=meth, max_step=10.0)
            qd.append(np.abs(q_new - q).max() / (1.0 / 200))   # 경로를 1 초에 지날 때 관절 속도
            q = q_new
            err.append(np.linalg.norm(A.tcp(q) - p))
        track[meth] = dict(qd=np.array(qd), err=np.array(err))
    res['singular_line'] = {m: dict(peak_joint_speed_rad_s=float(v['qd'].max()), max_path_err_mm=mm(v['err'].max()))
                            for m, v in track.items()}

    fig, ax = plt.subplots(1, 3, figsize=(13, 3.8))
    ax[0].plot(t / DEG, w5, color=C['blue'], label='손목 θ5 변화')
    ax[0].plot(t3 / DEG, w3, color=C['orange'], label='팔꿈치 θ3 변화')
    ax[0].set_xlabel('관절각 (°)')
    ax[0].set_ylabel('조작성 w')
    ax[0].set_title('특이점: 조작성이 0 이 되는 자세')
    ax[0].legend(frameon=False)
    ax[0].annotate('손목 특이점\n(z4 ∥ z6)', (0, 0), (40, max(w5) * 0.55), arrowprops=dict(arrowstyle='->', color=C['ink2']),
                   fontsize=9, color=C['ink'])
    u = path_t[1:] * 100 - 50
    ax[1].plot(u, track['pinv']['qd'], color=C['red'], label='의사역행렬')
    ax[1].plot(u, track['dls']['qd'], color=C['blue'], label='감쇠 최소제곱 (DLS)')
    ax[1].set_yscale('log')
    ax[1].set_xlabel('직선 경로 위치 (mm, 0 = 특이점 옆)')
    ax[1].set_ylabel('최대 관절 속도 (rad/s)')
    ax[1].set_title('특이점 통과 시 관절 속도')
    ax[1].legend(frameon=False)
    ax[2].plot(u, 1000 * track['pinv']['err'], color=C['red'], label='의사역행렬')
    ax[2].plot(u, 1000 * track['dls']['err'], color=C['blue'], label='감쇠 최소제곱 (DLS)')
    ax[2].set_xlabel('직선 경로 위치 (mm)')
    ax[2].set_ylabel('경로 오차 (mm)')
    ax[2].set_title('대가: 특이점 근처 경로 오차')
    ax[2].legend(frameon=False)
    save(fig, 'fig2_singularity.png')

    # 1-5 역기구학 성공률 (책상 위 내려다보는 자세)
    stats = {'dls': [], 'pinv': []}
    for _ in range(100 if QUICK else 300):
        p = np.array([rng.uniform(0.15, 0.42), rng.uniform(-0.2, 0.2), rng.uniform(0.03, 0.25)])
        a = rng.uniform(-1, 1)   # 공구가 아래를 향하고, 손목 회전(yaw)은 무작위
        Rt = np.diag([1.0, -1, -1]) @ np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
        for m in stats:
            q, ok, k, _ = arm_ik(A, HOME, p, Rt, method=m)
            stats[m].append((ok, k))
    res['ik'] = {m: dict(success_rate=float(np.mean([s[0] for s in v])),
                         median_iters=float(np.median([s[1] for s in v if s[0]] or [0]))) for m, v in stats.items()}

    # 1-6 공간 벡터 그림: 관절축 z_i 와 야코비안 열 z_i × (p - o_i)
    q = HOME + np.array([25, -10, 15, 20, 25, 0]) * DEG
    Fr = A.frames(q)
    p = A.tcp(q)
    fig = plt.figure(figsize=(7.5, 6.5))
    ax = fig.add_subplot(projection='3d')
    O = np.array([f[:3, 3] for f in Fr] + [p])
    ax.plot(O[:, 0], O[:, 1], O[:, 2], '-o', color=C['ink'], lw=3, ms=5, label='링크 벡터 o_i → o_i+1')
    pal = [C['blue'], C['orange'], C['aqua'], C['yellow'], C['magenta'], C['violet']]
    for i in range(6):
        z, o = Fr[i][:3, 2], Fr[i][:3, 3]
        ax.quiver(*o, *(0.08 * z), color=pal[i], lw=2, arrow_length_ratio=0.25)
        ax.text(*(o + 0.09 * z), f'z{i}', color=C['ink'], fontsize=9)
        v = np.cross(z, p - o)
        ax.quiver(*p, *(0.4 * v), color=pal[i], lw=1.2, linestyle='--', arrow_length_ratio=0.2)
    ax.text(*(p + [0.01, 0, -0.03]), 'TCP', color=C['ink'])
    ax.plot([], [], color=C['ink2'], lw=2, label='관절축 z_i (실선 화살표)')
    ax.plot([], [], color=C['ink2'], lw=1.2, ls='--', label='끝점 속도 z_i × (p - o_i) (점선)')
    ax.set_xlabel('x')
    ax.set_ylabel('y')
    ax.set_zlabel('z')
    ax.set_box_aspect((1, 1, 0.9))
    ax.set_xlim(-0.05, 0.45)
    ax.set_ylim(-0.25, 0.25)
    ax.set_zlim(0, 0.45)
    ax.view_init(22, -60)
    ax.legend(loc='upper left', frameon=False, fontsize=8)
    ax.set_title('공간 벡터로 본 6자유도 로봇팔: 관절축과 야코비안 열')
    save(fig, 'fig0_vectors.png')
    return res


# =====================================================================================
# 실험 2. 하드웨어 제어 (서보 동역학)
# =====================================================================================
def exp2_control():
    A = nominal_arm()
    q1 = HOME + np.array([35, -25, 30, 20, 30, 45]) * DEG
    out, logs = {}, {}
    for prof in ('step', 'quintic'):
        for ff in (False, True):
            hw = Hardware(seed=HW_SEED)
            hw.reset(HOME)
            L = hw.move(q1, profile=prof, ff=ff, log=True, settle=0.5)
            th = L['theta']
            e_fin = (hw.read_encoders() - q1) / DEG
            over = np.max((th - HOME) / np.where(np.abs(q1 - HOME) > 1e-6, q1 - HOME, 1), axis=0) - 1
            band = np.abs(th - q1) < 0.5 * DEG
            settle = []
            for j in range(6):
                bad = np.flatnonzero(~band[:, j])
                settle.append(L['t'][bad[-1] + 1] if len(bad) and bad[-1] + 1 < len(L['t']) else (L['t'][0] if not len(bad) else np.nan))
            sat = np.mean(np.abs(L['tau']) >= hw.servo.tau_max * 0.999)
            key = f'{prof}_{"ff" if ff else "pd"}'
            out[key] = dict(final_joint_err_deg_max=float(np.abs(e_fin).max()),
                            overshoot_pct_max=float(100 * np.max(over)),
                            settle_s_max=float(np.nanmax(settle)),
                            torque_saturation_pct=float(100 * sat),
                            peak_torque_j2=float(np.abs(L['tau'][:, 1]).max()),
                            tcp_err_vs_commanded_mm=mm(np.linalg.norm(hw.true_tcp() - A.tcp(q1))))
            logs[key] = L
    fig, ax = plt.subplots(1, 3, figsize=(13.5, 3.8))
    sty = {'step_pd': (C['red'], '-', '계단 명령 + PD'), 'step_ff': (C['yellow'], '-', '계단 명령 + PD + 중력보상'),
           'quintic_pd': (C['aqua'], '-', '5차 궤적 + PD'), 'quintic_ff': (C['blue'], '-', '5차 궤적 + PD + 중력보상')}
    for k, L in logs.items():
        col, ls, lab = sty[k]
        ax[0].plot(L['t'], L['theta'][:, 1] / DEG, color=col, ls=ls, label=lab, lw=1.6)
        ax[1].plot(L['t'], L['tau'][:, 1], color=col, ls=ls, label=lab, lw=1.4)
        ax[2].plot(L['t'], (L['theta'][:, 1] - q1[1]) / DEG, color=col, ls=ls, label=lab, lw=1.4)
    ax[0].plot(logs['quintic_ff']['t'], logs['quintic_ff']['q_ref'][:, 1] / DEG, color=C['ink2'], ls=':', lw=1.2, label='5차 궤적 기준')
    ax[0].set_title('어깨 관절(θ2) 응답')
    ax[0].set_xlabel('시간 (s)')
    ax[0].set_ylabel('각도 (°)')
    ax[0].legend(frameon=False, fontsize=8)
    ax[1].set_title('어깨 모터 토크 (한계 ±10 N·m)')
    ax[1].set_xlabel('시간 (s)')
    ax[1].set_ylabel('토크 (N·m)')
    ax[2].set_title('목표와의 차이 (확대)')
    ax[2].set_xlabel('시간 (s)')
    ax[2].set_ylabel('θ2 - 목표 (°)')
    ax[2].set_ylim(-2.5, 2.5)
    ax[2].axhline(0, color=C['ink2'], lw=0.8)
    save(fig, 'fig3_control.png')
    return out


# =====================================================================================
# 실험 3. 손목 카메라 SLAM
# =====================================================================================
def plan_exploration(A, seed=0):
    """책상 전체를 여러 방향에서 보도록 카메라 자세를 정하고 역기구학으로 관절각을 구한다."""
    rng = np.random.default_rng(seed)
    looks = [(x, y) for x in (0.18, 0.26, 0.34, 0.42) for y in (-0.16, -0.05, 0.05, 0.16)]
    plan, q = [], HOME.copy()
    for x, y in looks:
        for k in range(3):
            ang, r, h = rng.uniform(0, 2 * np.pi), rng.uniform(0.04, 0.10), rng.uniform(0.20, 0.30)
            eye = np.array([x + 0.6 * r * np.cos(ang), y + r * np.sin(ang), h])
            Rc = look_at(eye, [x, y, 0], roll=rng.uniform(-0.5, 0.5))
            qs, ok, _, _ = arm_ik(A, q, eye, Rc, tool=CAMERA_MOUNT)
            if ok:
                plan.append(qs)
                q = qs
    return plan


def exp3_slam(hw, A):
    plan = plan_exploration(A)
    poses, obs, truecam = [], [], []
    hw.reset(HOME)
    for kf, qc in enumerate(plan):
        hw.move(qc, dt=2e-3, every=10)
        qe = hw.read_encoders()
        Tc = A.fk(qe, CAMERA_MOUNT)
        poses.append((Tc[:3, :3], Tc[:3, 3]))
        truecam.append(hw.true_camera())
        ids, uv = hw.capture()
        obs += [(kf, int(i), u, v) for i, (u, v) in zip(ids, uv)]
    t0 = time.time()
    naive = triangulate_all(poses, obs, CAM_K, known=ANCHORS)
    t1 = time.time()
    bposes, bmap, info = bundle_adjust(poses, obs, CAM_K, ANCHORS, naive)
    t2 = time.time()
    lm = hw.landmarks
    en = np.array([np.linalg.norm(naive[i] - lm[i]) for i in naive])
    eb = np.array([np.linalg.norm(bmap[i] - lm[i]) for i in bmap])
    ce0 = np.array([np.linalg.norm(p[1] - T[:3, 3]) for p, T in zip(poses, truecam)])
    ce1 = np.array([np.linalg.norm(p[1] - T[:3, 3]) for p, T in zip(bposes, truecam)])
    re0 = np.array([np.linalg.norm(rotvec(p[0] @ T[:3, :3].T)) for p, T in zip(poses, truecam)]) / DEG
    re1 = np.array([np.linalg.norm(rotvec(p[0] @ T[:3, :3].T)) for p, T in zip(bposes, truecam)]) / DEG
    res = dict(keyframes=len(plan), observations=len(obs), landmarks_mapped=len(bmap),
               landmarks_total=len(lm) - len(ANCHORS), ba_info=info,
               map_err_naive_mm=dict(mean=mm(en.mean()), max=mm(en.max())),
               map_err_slam_mm=dict(mean=mm(eb.mean()), max=mm(eb.max())),
               cam_pos_err_encoder_mm=dict(mean=mm(ce0.mean()), max=mm(ce0.max())),
               cam_pos_err_slam_mm=dict(mean=mm(ce1.mean()), max=mm(ce1.max())),
               cam_rot_err_encoder_deg=float(re0.mean()), cam_rot_err_slam_deg=float(re1.mean()),
               time_triangulation_s=t1 - t0, time_ba_s=t2 - t1)

    fig = plt.figure(figsize=(13, 4.6))
    ax = fig.add_subplot(1, 3, (1, 2), projection='3d')
    Pt = np.array([lm[i] for i in bmap])
    Pn = np.array([naive[i] for i in bmap if i in naive])
    Pb = np.array([bmap[i] for i in bmap])
    ax.scatter(*Pt.T, s=26, facecolors='none', edgecolors=C['ink2'], lw=0.8, label='참 위치')
    ax.scatter(*Pn.T, s=8, color=C['orange'], label='엔코더 자세로 삼각측량 (보정 전)')
    ax.scatter(*Pb.T, s=8, color=C['blue'], label='SLAM (번들 조정)')
    A3 = np.array(list(ANCHORS.values()))
    ax.scatter(*A3.T, s=60, marker='^', color=C['green'], label='기준 마커 (위치 앎)')
    for b in BOXES:
        cs = box_corners(b)
        cs = np.vstack([cs, cs[:1]])
        ax.plot(cs[:, 0], cs[:, 1], cs[:, 2], color=C['ink2'], lw=0.8)
    Ct = np.array([T[:3, 3] for T in truecam])
    Ce = np.array([p[1] for p in poses])
    ax.plot(*Ct.T, color=C['ink2'], lw=0.8, ls=':')
    ax.scatter(*Ce.T, s=10, marker='s', color=C['orange'])
    ax.scatter(*np.array([p[1] for p in bposes]).T, s=10, marker='s', color=C['blue'])
    for p in bposes[::3]:
        ax.quiver(*p[1], *(0.05 * p[0][:, 2]), color=C['blue'], lw=0.8, arrow_length_ratio=0.2)
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_zlabel('z (m)')
    ax.set_box_aspect((1.0, 1.4, 0.8))
    ax.view_init(28, -125)
    ax.legend(loc='upper left', frameon=False, fontsize=8)
    ax.set_title(f'손목 카메라 SLAM 지도 (키프레임 {len(plan)}개, 관측 {len(obs)}개, 네모 = 카메라 위치)')
    ax2 = fig.add_subplot(1, 3, 3)
    bins = np.linspace(0, max(en.max(), 1e-3) * 1000, 30)
    ax2.hist(en * 1000, bins=bins, color=C['orange'], alpha=0.85, label=f'보정 전 (평균 {en.mean()*1000:.1f} mm)')
    ax2.hist(eb * 1000, bins=bins, color=C['blue'], alpha=0.85, label=f'SLAM (평균 {eb.mean()*1000:.2f} mm)')
    ax2.set_xlabel('지도점 위치 오차 (mm)')
    ax2.set_ylabel('점 개수')
    ax2.set_title('지도 정확도')
    ax2.legend(frameon=False, fontsize=9)
    save(fig, 'fig4_slam.png')

    scene = dict(landmarks_true={int(i): lm[i].tolist() for i in lm},
                 map_naive={int(i): naive[i].tolist() for i in naive},
                 map_slam={int(i): bmap[i].tolist() for i in bmap},
                 cams_encoder=[np.c_[p[0], p[1]].tolist() for p in poses],
                 cams_slam=[np.c_[p[0], p[1]].tolist() for p in bposes],
                 cams_true=[T[:3].tolist() for T in truecam],
                 keyframe_q=[q.tolist() for q in plan])
    return res, naive, bmap, scene


# =====================================================================================
# 실험 4. 딥러닝 자기 모델: 스스로 움직이고, 스스로 재고, 스스로 배운다
# =====================================================================================
def candidate_pose(A, rng, world):
    """카메라가 책상 위 지도점을 충분히 볼 수 있는 무작위 자세 (공칭 모델과 지도로만 판단)."""
    for _ in range(50):
        eye = np.array([rng.uniform(0.15, 0.42), rng.uniform(-0.2, 0.2), rng.uniform(0.10, 0.32)])
        tilt, az = rng.uniform(0, 25 * DEG), rng.uniform(0, 2 * np.pi)
        tgt = eye + np.array([np.tan(tilt) * np.cos(az), np.tan(tilt) * np.sin(az), -1.0]) * eye[2]
        Rc = look_at(eye, tgt, roll=rng.uniform(-1.2, 1.2))
        q, ok, _, _ = arm_ik(A, HOME, eye, Rc, tool=CAMERA_MOUNT, iters=60)
        if not ok:
            continue
        F = A.frames(q)
        if A.tcp(q)[2] < 0.015 or min(f[2, 3] for f in F[2:]) < 0.04:
            continue
        P = np.array(list(world.values()))
        Pc = (P - eye) @ Rc
        z = Pc[:, 2]
        uv = Pc[:, :2] / np.maximum(z[:, None], 1e-6) * CAM_K[0, 0] + CAM_K[:2, 2]
        vis = (z > 0.03) & (uv[:, 0] > 10) & (uv[:, 0] < 630) & (uv[:, 1] > 10) & (uv[:, 1] < 470)
        if vis.sum() >= 12:
            return q
    return None


def tcp_from_camera(R, c):
    Tc = np.eye(4)
    Tc[:3, :3], Tc[:3, 3] = R, c
    return (Tc @ np.linalg.inv(CAMERA_MOUNT) @ nominal_arm().tool)[:3, 3]


def execute_and_measure(hw, A, world, q_cmd):
    """명령 → 이동 → 엔코더 읽기 → 사진 → SLAM 지도에 대해 자기 위치 추정 → (q, 측정된 TCP)."""
    hw.move(q_cmd, dt=2e-3, every=10)
    qe = hw.read_encoders()
    Tc = A.fk(qe, CAMERA_MOUNT)
    ids, uv = hw.capture()
    loc = localize(world, ids, uv, CAM_K, Tc[:3, :3], Tc[:3, 3])
    if loc is None:
        return None
    R, c, info = loc
    return qe, tcp_from_camera(R, c), hw.true_tcp()


class ResidualModel:
    """p(q) = 기준 모델 FK(q) + 신경망 잔차(q). 기준 모델 = 공칭 또는 DH 보정 모델."""

    def __init__(self, base, ens):
        self.base, self.ens = base, ens

    def tcp(self, q):
        return self.base.tcp(q) + self.ens.predict(features(q))[0] / 1000

    def tcp_batch(self, Q):
        return self.base.tcp_batch(Q) + self.ens.predict(features(Q)) / 1000


class PureModel:
    def __init__(self, ens):
        self.ens = ens

    def tcp_batch(self, Q):
        return self.ens.predict(features(Q)) / 1000


def fit_residual(base, Q, Y, seed, n=5, epochs=2500):
    R = (Y - base.tcp_batch(Q)) * 1000   # mm 단위 잔차
    return ResidualModel(base, Ensemble(n=n, seed=seed).fit(features(Q), R, epochs=epochs))


def fit_pure(Q, Y, seed, n=3, epochs=2500):
    return PureModel(Ensemble(n=n, seed=seed).fit(features(Q), Y * 1000, epochs=epochs))


def calibrate_dh(A, Q, Y):
    """고전적 방법: DH 매개변수 24개를 최소제곱으로 다시 맞춘다 (비교군)."""
    p0 = A.params()
    sig = np.r_[np.full(12, 0.005), np.full(12, 1.0 * DEG)]

    def fun(dp):
        B = A.with_params(p0 + dp)
        return np.concatenate([((B.tcp_batch(Q) - Y) * 1000).ravel(), dp / sig * 0.3])
    r = least_squares(fun, np.zeros(24), method='lm', x_scale=sig)
    return A.with_params(p0 + r.x, 'dh_calibrated')


def eval_err(model, Q, P):
    return float(np.mean(np.linalg.norm(model.tcp_batch(Q) - P, axis=1)) * 1000)


def learning_run(args):
    """반복 1회: 같은 로봇으로 무작위 수집과 능동 수집을 각각 하며 학습 곡선을 만든다."""
    seed, world, test, stages = args
    lm, _ = make_scene()
    A = nominal_arm()
    out = {'random': {}, 'active': {}}
    data_all = {}
    for strat in ('random', 'active'):
        hw = Hardware(seed=HW_SEED, landmarks=lm, cam_K=CAM_K)
        hw.rng = np.random.default_rng(10_000 + seed * 7 + (strat == 'active'))
        rng = np.random.default_rng(seed * 31 + (strat == 'active'))
        Q, Y, Ptrue = [], [], []
        model = None
        for N in stages:
            while len(Q) < N:
                need = N - len(Q)
                if strat == 'random' or model is None:
                    picks = []
                    while len(picks) < need:
                        q = candidate_pose(A, rng, world)
                        if q is not None:
                            picks.append(q)
                else:
                    # 능동 수집: 후보 자세를 많이 만들고, 신경망들의 의견이 가장 엇갈리는(불확실한) 곳을 고른다
                    cands = []
                    while len(cands) < max(8 * need, 120):
                        q = candidate_pose(A, rng, world)
                        if q is not None:
                            cands.append(q)
                    cands = np.array(cands)
                    _, sd = model.ens.predict(features(cands), return_std=True)
                    score = np.linalg.norm(sd, axis=1)
                    P = A.tcp_batch(cands)
                    picks = []
                    for i in np.argsort(-score):
                        if all(np.linalg.norm(P[i] - A.tcp(p)) > 0.03 for p in picks):
                            picks.append(cands[i])
                        if len(picks) >= need:
                            break
                for q in picks:
                    r = execute_and_measure(hw, A, world, q)
                    if r is not None:
                        Q.append(r[0])
                        Y.append(r[1])
                        Ptrue.append(r[2])
            Qa, Ya = np.array(Q), np.array(Y)
            model = fit_residual(A, Qa, Ya, seed=seed * 100 + N)
            row = dict(nn_residual=eval_err(model, *test))
            if strat == 'random':
                row['nn_pure'] = eval_err(fit_pure(Qa, Ya, seed=seed * 100 + N), *test)
                dh = calibrate_dh(A, Qa, Ya)
                row['dh_calibration'] = eval_err(dh, *test)
                row['dh_plus_nn'] = eval_err(fit_residual(dh, Qa, Ya, seed=seed * 100 + N + 1), *test)
                row['label_noise_mm'] = float(np.mean(np.linalg.norm(Ya - np.array(Ptrue), axis=1)) * 1000)
            out[strat][N] = row
            print(f'  [seed {seed}] {strat:6s} N={N:3d} ' + ' '.join(f'{k}={v:.2f}' for k, v in row.items()), flush=True)
        data_all[strat] = (np.array(Q), np.array(Y))
    return out, data_all


def exp4_learning(hw, A, world):
    lm = hw.landmarks
    rng = np.random.default_rng(999)
    # 시험 자세: 학습에 쓰지 않은 자세에서 참 TCP 위치와 비교 (평가 전용)
    Qt, Pt, nom_err = [], [], []
    hw.reset(HOME)
    n_test = 60 if QUICK else 150
    while len(Qt) < n_test:
        q = candidate_pose(A, rng, world)
        if q is None:
            continue
        hw.move(q, dt=2e-3, every=10)
        Qt.append(hw.read_encoders())
        Pt.append(hw.true_tcp())
    test = (np.array(Qt), np.array(Pt))
    stages = [10, 20, 40, 80, 160] if QUICK else [10, 20, 40, 80, 160, 320]
    reps = 2 if QUICK else 3
    t0 = time.time()
    with Pool(min(reps, os.cpu_count() or 1)) as pool:
        runs = pool.map(learning_run, [(s, world, test, stages) for s in range(reps)])
    elapsed = time.time() - t0
    nominal = eval_err(A, *test)
    # 오차 원인 나누기 (참값을 아는 시뮬레이션이라서 가능): 조립(기하) 오차만 / 기어 처짐만
    Qa = test[0]
    geo = np.linalg.norm(hw.true_arm.tcp_batch(Qa) - A.tcp_batch(Qa), axis=1)
    sag = np.array([np.linalg.norm(A.tcp(q + hw.compliance * gravity_torque(A, q)) - A.tcp(q)) for q in Qa])
    budget = dict(total_mm=nominal, geometric_only_mm=float(geo.mean() * 1000), gear_sag_only_mm=float(sag.mean() * 1000))
    curves = {}
    for strat, key in [('random', 'nn_residual'), ('active', 'nn_residual'), ('random', 'nn_pure'),
                       ('random', 'dh_calibration'), ('random', 'dh_plus_nn'), ('random', 'label_noise_mm')]:
        M = np.array([[r[0][strat][N][key] for N in stages] for r in runs])
        curves[f'{strat}:{key}'] = dict(mean=M.mean(0).tolist(), std=M.std(0).tolist())
    res = dict(test_poses=n_test, stages=stages, repeats=reps, nominal_err_mm=nominal, error_budget=budget,
               curves=curves, time_s=elapsed)

    fig, ax = plt.subplots(figsize=(8.2, 4.8))
    x = np.array(stages)
    ax.axhline(nominal, color=C['ink2'], ls='--', lw=1.2)
    ax.text(x[0], nominal * 1.05, f'공칭 모델 (학습 없음) {nominal:.1f} mm', color=C['ink'], fontsize=9)
    sty = [('random:nn_pure', C['red'], '순수 신경망 (물리 모델 없음)'),
           ('random:dh_calibration', C['yellow'], 'DH 매개변수 보정 (고전적 방법)'),
           ('random:nn_residual', C['aqua'], '잔차 신경망, 무작위 수집'),
           ('active:nn_residual', C['blue'], '잔차 신경망, 능동 수집'),
           ('random:dh_plus_nn', C['violet'], 'DH 보정 + 잔차 신경망')]
    for k, col, lab in sty:
        m, s = np.array(curves[k]['mean']), np.array(curves[k]['std'])
        ax.plot(x, m, '-o', color=col, ms=5, label=lab)
        ax.fill_between(x, np.maximum(m - s, 1e-3), m + s, color=col, alpha=0.12, lw=0)
    ln = np.array(curves['random:label_noise_mm']['mean'])
    ax.plot(x, ln, ':', color=C['ink2'], lw=1.2, label='SLAM 측정값 자체의 오차')
    ax.set_xscale('log', base=2)
    ax.set_yscale('log')
    ax.set_xticks(x)
    ax.set_xticklabels([str(v) for v in x])
    ax.set_xlabel('로봇이 스스로 모은 자세 수 N')
    ax.set_ylabel('끝점 위치 예측 오차 (mm, 시험 자세 평균)')
    ax.set_title(f'자기 모델 학습 곡선 ({reps}회 반복 평균 ± 표준편차)')
    ax.legend(frameon=False, fontsize=8.5, loc='upper right')
    save(fig, 'fig5_learning.png')
    best = runs[0][1]['active']
    return res, best


# =====================================================================================
# 실험 5. 통합 과제: 지도에서 찾은 점에 공구 끝 대기
# =====================================================================================
def reach(hw, A_ctrl, tcp_fn, target, q_seed):
    """tcp_fn: 제어기가 믿는 q → TCP 위치. 수치 야코비안으로 역기구학을 풀고, 엔코더로 한 번 다시 명령."""
    Rd = np.diag([1.0, -1.0, -1.0])
    A = nominal_arm()

    def fk_fn(q):
        T = A.fk(q)
        T[:3, 3] = tcp_fn(q)
        return T

    def jac_fn(q):
        J = A.jacobian(q)
        p0 = tcp_fn(q)
        for i in range(6):
            dq = np.zeros(6)
            dq[i] = 1e-5
            J[:3, i] = (tcp_fn(q + dq) - p0) / 1e-5
        return J

    q, ok, _, _ = ik(fk_fn, jac_fn, q_seed, target, Rd, limits=A.limits, iters=80)
    hw.reset(HOME)
    hw.move(q, dt=2e-3, every=10)
    hw.move(q + (q - hw.read_encoders()), dt=2e-3, every=10)   # 엔코더로 본 정상상태 오차 보정
    return hw.true_tcp(), ok, q


def exp5_reaching(hw, A, naive, smap, data):
    lm = hw.landmarks
    _, targets = make_scene()
    Qd, Yd = data
    dh = calibrate_dh(A, Qd, Yd)
    res_nom = fit_residual(A, Qd, Yd, seed=7)
    res_dh = fit_residual(dh, Qd, Yd, seed=8)
    goals = []
    for k, ids in targets.items():   # 상자 윗면 중심 (꼭짓점 4개의 평균 벡터)
        goals.append(('box', ids))
    rng = np.random.default_rng(5)
    mat_ids = [i for i in smap if 100 <= i < 200 and i in naive]
    for i in rng.choice(mat_ids, 20, replace=False):
        goals.append(('mat', [int(i)]))
    lift = np.array([0, 0, 0.01])     # 점 1 cm 위에 공구 끝을 멈춘다
    methods = [('공칭 모델 + 보정 전 지도', A.tcp, naive),
               ('공칭 모델 + SLAM 지도', A.tcp, smap),
               ('DH 보정 + SLAM 지도', dh.tcp, smap),
               ('잔차 신경망 + SLAM 지도', res_nom.tcp, smap),
               ('DH 보정 + 잔차 신경망 + SLAM 지도', res_dh.tcp, smap)]
    out = {}
    trials = []
    for name, fn, mp in methods:
        errs = []
        for kind, ids in goals:
            goal = np.mean([mp[i] for i in ids], axis=0) + lift
            truth = np.mean([lm[i] for i in ids], axis=0) + lift
            p, ok, qc = reach(hw, A, fn, goal, HOME)
            errs.append(np.linalg.norm(p - truth))
            trials.append(dict(method=name, kind=kind, ids=ids, goal=goal.tolist(), truth=truth.tolist(),
                               reached=p.tolist(), q=qc.tolist()))
        e = np.array(errs) * 1000
        out[name] = dict(mean=float(e.mean()), std=float(e.std()), max=float(e.max()),
                         within_2mm=float(np.mean(e < 2)), errors=e.round(3).tolist())
        print(f'  {name}: 평균 {e.mean():.2f} mm, 최대 {e.max():.2f} mm', flush=True)

    fig, ax = plt.subplots(figsize=(8.6, 4.2))
    names = list(out)
    cols = [C['orange'], C['yellow'], C['aqua'], C['blue'], C['violet']]
    for i, n in enumerate(names):
        e = np.array(out[n]['errors'])
        ax.barh(i, e.mean(), color=cols[i], height=0.6)
        ax.scatter(e, i + np.random.default_rng(i).uniform(-0.18, 0.18, len(e)), s=9, color=C['ink'], alpha=0.5, zorder=3)
        ax.text(e.max() + 0.3, i, f'평균 {e.mean():.1f} mm', va='center', fontsize=9, color=C['ink'])
    ax.set_yticks(range(len(names)))
    ax.set_yticklabels(names)
    ax.invert_yaxis()
    ax.set_xlabel('목표점과 실제 공구 끝 사이 거리 (mm)  — 막대: 평균, 점: 각 시도')
    ax.set_title(f'통합 과제: 지도에서 찾은 점 {len(goals)}곳에 공구 끝 대기')
    ax.grid(axis='y', visible=False)
    save(fig, 'fig6_reaching.png')
    return out, trials


# =====================================================================================
def main():
    os.makedirs(OUT, exist_ok=True)
    t0 = time.time()
    results = {'quick': QUICK}
    print('실험 1: 운동학 분석', flush=True)
    results['exp1_kinematics'] = exp1_kinematics()
    print('실험 2: 하드웨어 제어', flush=True)
    results['exp2_control'] = exp2_control()
    lm, targets = make_scene()
    A = nominal_arm()
    hw = Hardware(seed=HW_SEED, landmarks=lm, cam_K=CAM_K)
    results['hidden_hardware'] = dict(
        dparams_mm_deg=dict(d_mm=(hw.true_dparams[0:6] * 1000).round(2).tolist(),
                            a_mm=(hw.true_dparams[6:12] * 1000).round(2).tolist(),
                            alpha_deg=(hw.true_dparams[12:18] / DEG).round(3).tolist(),
                            offset_deg=(hw.true_dparams[18:24] / DEG).round(3).tolist()),
        compliance_rad_per_Nm=hw.compliance.tolist(), backlash_deg=hw.backlash / DEG)
    print('실험 3: SLAM', flush=True)
    results['exp3_slam'], naive, smap, scene = exp3_slam(hw, A)
    world = dict(smap)
    world.update(ANCHORS)
    print('실험 4: 딥러닝 자기 모델', flush=True)
    results['exp4_learning'], data = exp4_learning(hw, A, world)
    print('실험 5: 통합 과제', flush=True)
    results['exp5_reaching'], trials = exp5_reaching(hw, A, naive, smap, data)
    results['total_time_s'] = time.time() - t0
    with open(os.path.join(OUT, 'results.json'), 'w') as f:
        json.dump(results, f, ensure_ascii=False, indent=1)
    scene.update(dh=dict(d=A.d.tolist(), a=A.a.tolist(), alpha=A.alpha.tolist(), offset=A.offset.tolist(),
                         tool=A.tool.tolist(), camera=CAMERA_MOUNT.tolist()),
                 home=HOME.tolist(), boxes=BOXES, anchors={k: v.tolist() for k, v in ANCHORS.items()},
                 babble_q=data[0].tolist(), reach=trials)
    with open(os.path.join(OUT, 'scene.json'), 'w') as f:
        json.dump(scene, f)
    print(f'완료: {results["total_time_s"]:.0f} 초', flush=True)


if __name__ == '__main__':
    main()
